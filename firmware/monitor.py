#!/usr/bin/env python3
"""
Read/control STS3032 servos through the `dbg` struct in the STM32's RAM, over ST-Link.

  python3 monitor.py                          # live view of all servos (Ctrl+C to quit)
  python3 monitor.py scan                     # rescan the bus
  python3 monitor.py spin <id|all> <speed> [reverse_s] [acc]
                                              # wheel mode: spin at <speed> steps/s (4096 = 1 turn,
                                              # negative = reverse), flip direction every <reverse_s>
                                              # seconds (default 5, 0 = never)
  python3 monitor.py stop                     # stop spinning, back to position mode, torque off
  python3 monitor.py goto <id> <pos> [speed] [acc]   # position move to 0..4095
  python3 monitor.py off [id]                 # torque off (no id = all servos)
  python3 monitor.py setid <old_id> <new_id>  # change ID (ONLY one servo on the bus!)
  python3 monitor.py regs <id> [addr] [len]   # dump servo registers
  python3 monitor.py wr <id> <addr> <value>   # write one register byte

Needs pyocd:  pip install --user pyocd
"""
import sys
import time

from pyocd.core.helpers import ConnectHelper

DBG_ADDR = 0x20000000          # `dbg` is pinned here by link.ld
MAGIC = 0x53545335
HDR = ("magic sysclk baud nservo loops cmd_seq cmd_op cmd_id cmd_a cmd_b cmd_c "
       "cmd_done cmd_result scan_dups spin_dir spin_flips").split()
OFF = {k: i * 4 for i, k in enumerate(HDR)}
RAW_OFF = len(HDR) * 4         # uint8_t raw[64]
SERVO_OFF = RAW_OFF + 64
SFIELDS = "id ok timeouts bad err pos speed load volt_x10 temp moving".split()
SSIGNED = {"pos", "speed", "load"}
MAXS = 8

OP_OFF, OP_GOTO, OP_READ, OP_WRITE, OP_SETID, OP_SCAN, OP_SPIN = range(7)
ALL = 254

ERR_BITS = {0: "voltage", 1: "sensor", 2: "overheat", 3: "overcurrent", 5: "overload"}


def s32(v):
    return v - (1 << 32) if v & 0x80000000 else v


def read_hdr(t):
    w = t.read_memory_block32(DBG_ADDR, len(HDR))
    d = dict(zip(HDR, w))
    d["cmd_result"] = s32(d["cmd_result"])
    return d


def read_servos(t, n):
    n = min(n, MAXS)
    if n == 0:
        return []
    w = t.read_memory_block32(DBG_ADDR + SERVO_OFF, len(SFIELDS) * n)
    out = []
    for i in range(n):
        d = dict(zip(SFIELDS, w[i * len(SFIELDS):(i + 1) * len(SFIELDS)]))
        for k in SSIGNED:
            d[k] = s32(d[k])
        out.append(d)
    return out


def send_cmd(t, op, sid=0, a=0, b=0, c=0, timeout=10.0, quiet=False):
    h = read_hdr(t)
    for k, v in (("cmd_op", op), ("cmd_id", sid), ("cmd_a", a & 0xFFFFFFFF),
                 ("cmd_b", b), ("cmd_c", c)):
        t.write32(DBG_ADDR + OFF[k], v)
    seq = (h["cmd_seq"] + 1) & 0xFFFFFFFF
    t.write32(DBG_ADDR + OFF["cmd_seq"], seq)
    t0 = time.time()
    while time.time() - t0 < timeout:
        time.sleep(0.02)
        h = read_hdr(t)
        if h["cmd_done"] == seq:
            if not quiet:
                print("command OK" if h["cmd_result"] == 0 else f"command FAILED: {h['cmd_result']}")
            return h["cmd_result"]
    print("firmware did not handle the command (timeout)")
    return None


def fmt(d):
    errs = [n for b, n in ERR_BITS.items() if d["err"] >> b & 1]
    return (f"ID{d['id']:3d}  pos={d['pos']:4d} ({d['pos'] * 360 / 4096:5.1f} deg)  "
            f"spd={d['speed']:5d}  load={d['load'] / 10:5.1f}%  V={d['volt_x10'] / 10:4.1f}  "
            f"T={d['temp']:2d}C  ok={d['ok']} to={d['timeouts']} bad={d['bad']}"
            f"{'  ERROR: ' + ', '.join(errs) if errs else ''}")


def bus_line(h):
    spin = {0: "idle", 1: "spinning forward", 2: "spinning reversed"}.get(h["spin_dir"], "?")
    line = f"bus: {h['nservo']} servo(s) @ {h['baud']} baud  |  {spin}"
    if h["spin_dir"]:
        line += f", {h['spin_flips']} reversals"
    if h["scan_dups"]:
        line += f"  (!! {h['scan_dups']} ID(s) gave garbled replies - duplicate IDs?)"
    return line


def print_bus(t):
    h = read_hdr(t)
    print(bus_line(h))
    for d in read_servos(t, h["nservo"]):
        print("  " + fmt(d))


def watch(t):
    lines = 0
    try:
        while True:
            h = read_hdr(t)
            rows = [bus_line(h)] + ["  " + fmt(d) for d in read_servos(t, h["nservo"])]
            if lines:
                print(f"\033[{lines}F", end="")
            for r in rows:
                print("\033[2K" + r)
            lines = len(rows)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


def main():
    args = sys.argv[1:]
    cmd = args[0] if args else "watch"
    if cmd in ("-h", "--help", "help"):
        print(__doc__)
        return
    with ConnectHelper.session_with_chosen_probe(
            target_override="stm32f103rc", connect_mode="attach",
            options={"frequency": 1000000}) as session:
        t = session.board.target
        if read_hdr(t)["magic"] != MAGIC:
            sys.exit("servo firmware is not running (bad magic) - flash sts.elf (make flash)")

        if cmd == "watch":
            watch(t)
        elif cmd == "scan":
            send_cmd(t, OP_SCAN, quiet=True)
            print_bus(t)
        elif cmd == "spin":
            sid = ALL if args[1] == "all" else int(args[1])
            speed = int(args[2])
            rev_s = float(args[3]) if len(args) > 3 else 5.0
            acc = int(args[4]) if len(args) > 4 else 50
            if send_cmd(t, OP_SPIN, sid, speed, int(rev_s * 1000), acc) == 0:
                rev = f"reversing every {rev_s:g} s" if rev_s > 0 else "no reversal"
                print(f"servo {args[1]}: spinning at {speed} steps/s "
                      f"({abs(speed) * 60 / 4096:.1f} RPM), {rev}. stop: monitor.py stop")
        elif cmd == "stop":
            send_cmd(t, OP_OFF, ALL)
        elif cmd == "goto":
            sid, pos = int(args[1]), int(args[2])
            speed = int(args[3]) if len(args) > 3 else 1000
            acc = int(args[4]) if len(args) > 4 else 50
            send_cmd(t, OP_GOTO, sid, pos, speed, acc)
        elif cmd == "off":
            send_cmd(t, OP_OFF, int(args[1]) if len(args) > 1 else ALL)
        elif cmd == "setid":
            old, new = int(args[1]), int(args[2])
            n = read_hdr(t)["nservo"]
            if n != 1:
                print(f"WARNING: {n} servos on the bus. Connect only 1 servo when changing IDs.")
                if input("Continue anyway? [y/N] ").lower() != "y":
                    return
            if send_cmd(t, OP_SETID, old, new) == 0:
                print(f"ID {old} -> {new} done (saved to EEPROM)")
            print_bus(t)
        elif cmd == "regs":
            sid = int(args[1])
            addr = int(args[2]) if len(args) > 2 else 0
            n = int(args[3]) if len(args) > 3 else 70
            out = []
            for a in range(addr, addr + n, 32):
                k = min(32, addr + n - a)
                if send_cmd(t, OP_READ, sid, a, k, quiet=True) != 0:
                    sys.exit("register read failed")
                out += list(t.read_memory_block8(DBG_ADDR + RAW_OFF, k))
            for i in range(0, len(out), 8):
                print(f"{addr + i:3d}: " + " ".join(f"{v:3d}" for v in out[i:i + 8]))
        elif cmd == "wr":
            send_cmd(t, OP_WRITE, int(args[1]), int(args[2]), int(args[3]))
        else:
            print(__doc__)


if __name__ == "__main__":
    main()
