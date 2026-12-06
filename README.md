# uaav-servo

Drive several **Feetech STS3032** serial bus servos from an **STM32F103C8** board (`dev-lite`),
programmed and monitored through an **ST-Link V2.1**. No extra components: the servo bus runs on a
single MCU pin, and all monitoring goes over the SWD debug wires.

The main task is **wheel mode with periodic reversal**: every servo spins continuously, and all of
them reverse direction together every N seconds, forever.

```
PC ──USB── ST-Link ──SWD──► STM32F103C8 ──PA9 (1 wire, 1 Mbps)──► hub ──► servo ID 1..4
              └──5V──────────────────────────────────────────────► servo power
```

## Contents

| Path | What |
|---|---|
| `servo-cn.pdf` | STS3032 datasheet (Feetech, Chinese/English) |
| `dev-lite.pdf` | Schematic of the STM32F103C8 board |
| `firmware/main.c` | Bare-metal firmware (no HAL, no CubeMX) |
| `firmware/link.ld` | Linker script (pins the `dbg` struct at `0x20000000`) |
| `firmware/Makefile` | `make` builds, `make flash` programs the board |
| `firmware/monitor.py` | PC tool: live view, spin/stop, position moves, ID changes, register access |

## Hardware

### Servo (STS3032)

- 4–7.4 V supply (6 V nominal). **Below 4.0 V it raises a voltage error and will not move.**
- Half-duplex TTL serial on one wire, 8N1, default **1 Mbps**, default **ID 1**.
- 12-bit magnetic encoder: 0–4095 = 360°, no mechanical end stop.
- Connector 5264-3P. On our cables: **black (edge) = GND, black (middle) = Vcc, white = DATA**.
  The datasheet only gives the pin order (1 GND, 2 Vcc, 3 signal), not the colors; check pin 1
  on your connector.

### Board (dev-lite, STM32F103C8T6)

- **12 MHz** crystal (not the usual 8 MHz), so the firmware runs the PLL at ×6 to get 72 MHz.
- LEDs: PA3 white, PA4 yellow, PA5 green (the firmware uses green as a status LED).
- Headers used: **H4** SWD, **H5** GPIO (pin 1 = 3.3 V, pin 2 = +5 V, pin 7 = PA9, pin 17 = GND),
  **H2** servo power (pins 1–4 VSERVO, pin 5 +5 V), **H3** GND.
- The +5 V and VSERVO rails only have power from **USB-C or a battery on XT30**. When the board
  runs from the ST-Link's 3.3 V, those header pins are dead.

### Wiring

| From | To |
|---|---|
| ST-Link SWDIO (labelled `SDO` on our clone) | H4 pin 1 (SWDIO) |
| ST-Link SWCLK (`SCK`) | H4 pin 2 (SWCLK) |
| ST-Link GND | H4 pin 3, **and** servo GND (common ground) |
| ST-Link 3.3 V | H4 pin 4 (powers the MCU) |
| ST-Link **5 V** | servo Vcc (black, middle) |
| H5 pin 7 (**PA9**) | servo DATA (white) |

Leave ST-Link `RST`, `RX`, `TX` unconnected. The servos share one bus through the hub; every servo
on the bus needs a **unique ID** (see [Changing servo IDs](#changing-servo-ids)).

**No pull-up resistor is needed.** PA9 is switched between two modes: AF push-pull while the MCU
transmits, and input with the internal pull-up while it receives or the bus is idle. The STM32F1
cannot enable the internal pull-up in AF open-drain mode, which is why the pin mode is switched
instead.

### Power budget

The ST-Link's 5 V pin comes straight from the PC's USB port (about 500 mA). This is what we measured:

| Load | Lowest servo voltage |
|---|---|
| 1 servo moving | 4.9 V |
| 4 servos spinning together at 600 steps/s, no load | 4.4 V |

This is fine for bench tests without load. For real loads, higher speeds, or stalls (up to 1.2 A
per servo), power the servos from a battery on **XT30** and take VSERVO from **H2**.

## Setup (Linux)

```bash
# toolchain
sudo apt install gcc-arm-none-eabi
pip install --user pyocd

# allow non-root access to the ST-Link V2.1 (then unplug/replug it)
echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="374b", MODE="0666", GROUP="plugdev"' \
  | sudo tee /etc/udev/rules.d/49-stlink.rules
sudo udevadm control --reload-rules && sudo udevadm trigger

python3 -m pyocd list        # should show "STM32 STLink"
```

## Build and flash

```bash
cd firmware
make          # builds sts.elf and checks that `dbg` is at 0x20000000
make flash    # mass-erases the chip, programs it, resets it
```

pyocd has no built-in STM32F103C8 target. The Makefile uses `stm32f103rc` with a full chip erase,
which works for this chip.

After reset, the firmware scans the bus (all IDs, every baud rate from 1 Mbps down to 38400) and
**turns torque off** on every servo it finds. The green LED blinks slowly when every read
succeeds, and fast when there are bus errors.

## Usage

All commands run on the PC while the board is connected through the ST-Link:

```bash
cd firmware

python3 monitor.py                    # live view of every servo (Ctrl+C to quit)
python3 monitor.py spin all 600 5     # spin all at 600 steps/s, reverse every 5 s, forever
python3 monitor.py stop               # stop, back to position mode, torque off
```

### Spin with reversal (main task)

```
python3 monitor.py spin <id|all> <speed> [reverse_s] [acc]
```

| Argument | Meaning |
|---|---|
| `id` / `all` | One servo, or every servo on the bus. Calling `spin <id>` again adds or replaces one servo, so each servo can have its own speed. |
| `speed` | Steps/s, signed. 4096 steps = 1 turn, so 600 ≈ 8.8 RPM. Negative = start in reverse. The datasheet's no-load maximum is ~90 RPM at 4.8 V (≈ 6000 steps/s). |
| `reverse_s` | Seconds per direction, default 5. `0` = spin without reversing. |
| `acc` | Acceleration 0–254, default 50. It sets how soft each reversal is. |

The firmware uses the servo's wheel mode (register 33 = 1, closed-loop speed). At each reversal it
sends one **SYNC_WRITE** packet with the new speed for every spinning servo, so they all flip at the
same moment. `stop` sets speed 0, switches back to mode 0 and turns torque off. While the EEPROM is
locked, the mode change is not stored, so a power cycle also brings the servo back to position mode.

Measured: `spin all 600 3` gives 4 servos reversing together every 3 s at 600 ± 1 steps/s, with
0 bus errors.

### Other commands

```
python3 monitor.py scan                          # rescan the bus
python3 monitor.py goto <id> <pos> [speed] [acc] # position move, pos 0..4095 (2048 = 180°)
python3 monitor.py off [id]                      # torque off (no id = all)
python3 monitor.py setid <old_id> <new_id>       # change a servo's ID (one servo on the bus!)
python3 monitor.py regs <id> [addr] [len]        # dump servo registers
python3 monitor.py wr <id> <addr> <value>        # write one register byte
```

### Changing servo IDs

All servos ship as **ID 1**. With several of them on the bus, they all answer at once and the
replies collide. `monitor.py` then shows timeouts or bad packets, plus a "duplicate IDs?" warning.
Set the IDs **one servo at a time**:

1. Power off and leave **only one** servo on the hub, then power back on.
2. `python3 monitor.py scan` should show exactly one servo, ID 1, with no warning.
3. `python3 monitor.py setid 1 2`, then label the servo.
4. Repeat with the next servo (`setid 1 3`, `setid 1 4`). The last one keeps ID 1.
5. Connect them all and run `scan`. You should see IDs 1, 2, 3, 4.

IDs are stored in the servo's EEPROM and survive power-off (verified).

## How it works

- **Bus.** USART1 runs in single-wire half-duplex mode (HDSEL) on PA9 at 1 Mbps. 72 MHz / 1 Mbps
  divides exactly. Each transaction turns off the receiver, switches PA9 to push-pull, sends, waits
  for TC, switches PA9 to input with pull-up, then receives with a 3 ms timeout.
- **Protocol.** `FF FF ID LEN INSTR PARAMS… CHK`, where `CHK = ~(ID + LEN + INSTR + PARAMS)`.
  16-bit values are little-endian. In speed and position, bit 15 is the sign. Instructions used:
  PING `0x01`, READ `0x02`, WRITE `0x03`, SYNC_WRITE `0x83`.
- **Debug mailbox.** The board has no free UART, so there is no serial log. Instead, the firmware
  keeps everything in a `dbg` struct pinned at `0x20000000`. `monitor.py` reads and writes that
  struct over SWD (pyocd, attach mode, without halting the CPU):
  - **state:** for each servo, the firmware reads registers 56–66 every ~10 ms (position, speed,
    load, voltage, temperature, moving) into `dbg.s[]`, plus ok/timeout/bad counters.
  - **commands:** the PC writes `cmd_op`, `cmd_id`, `cmd_a/b/c`, then increments `cmd_seq`. The
    firmware runs the command and copies `cmd_seq` into `cmd_done`, with the result in
    `cmd_result`.

### Registers used

The datasheet does not include a memory table. These addresses come from Feetech's STS protocol.
Every register the firmware uses behaved as expected on this servo. Of the status bits, only
bit 0 (voltage) was actually seen; the others are from Feetech's documentation.

| Addr | Name | Notes |
|---|---|---|
| 5 | ID | EEPROM |
| 6 | Baud rate | 0 = 1 Mbps (EEPROM) |
| 9–12 | Min/max angle limit | 0 / 4095 on these servos |
| 15 | Min voltage | 40 = 4.0 V |
| 33 | Mode | 0 position, 1 wheel (speed) |
| 40 | Torque enable | 1 on, 0 off, 128 = set current position as center |
| 41 | Acceleration | |
| 42–43 | Goal position | |
| 46–47 | Goal speed | bit 15 = direction |
| 48–49 | Torque limit | 1000 = 100 % |
| 55 | EEPROM lock | 0 unlock, 1 lock |
| 56–57 | Present position | |
| 58–59 | Present speed | |
| 60–61 | Present load | 0.1 % per unit, bit 10 = direction |
| 62 | Present voltage | 0.1 V per unit |
| 63 | Present temperature | °C |
| 65 | Status/error | bit 0 voltage, 2 overheat, 3 overcurrent, 5 overload |
| 66 | Moving | |

## Quirks found on this servo

- **Enable torque before writing a goal.** Writing torque enable = 1 (even when torque is already
  on) resets the target to the current position. Goal-then-torque silently cancels the move: the
  servo holds still with 0 current. The firmware always writes torque first.
- **Changing the ID takes time.** After writing a new ID, the servo is busy writing its EEPROM
  and its next replies come late. The firmware waits 100 ms and retries the lock write.
- **3.3 V supply looks almost normal.** On 3.3 V the servo still answers and reports its position,
  but the status byte shows a voltage error (`err=1`) and it will not move. Check `V=` in
  `monitor.py`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `pyocd list` shows no probe | udev rule missing, or the ST-Link needs a replug after adding the rule |
| `bad magic` from monitor.py | firmware not flashed: run `make flash` |
| `bus: 0 servo(s)` and the green LED blinks irregularly | firmware still scanning: no servo is answering. Check the **5 V wire first**, then GND and DATA (PA9 = H5 pin 7). |
| `V= 3.3`, `ERROR: voltage` | servo Vcc on 3.3 V, or the 5 V wire not connected (the servo is fed through DATA) |
| Many `to`/`bad` counts, "duplicate IDs?" warning | two or more servos share an ID |
| Servo holds but won't move to a goal | torque was enabled after the goal (see quirks) |
| Servos stop or reset when all move fast | 5 V supply sagging below 4 V: lower the speed or use a battery |
