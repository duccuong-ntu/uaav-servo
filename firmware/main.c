/*
 * STS3032 servo bus firmware - STM32F103C8 (board dev-lite, HSE 12 MHz), bare-metal.
 *
 * Servo DATA -> PA9 (USART1 single-wire half-duplex), no external pull-up:
 *   TX phase: PA9 = AF push-pull; RX/idle phase: PA9 = input + internal pull-up.
 *
 * Main task: "spin" - continuous rotation (wheel mode), reversing direction
 * every N ms, forever. The reversal is sent to all spinning servos in one
 * SYNC_WRITE packet so they change direction at the same moment.
 *
 * Debug over SWD (no extra wires): read/write the global `dbg` struct in RAM
 * (pinned at 0x20000000). firmware/monitor.py is the PC-side tool.
 *   - servo state is refreshed every ~10 ms for every servo found on the bus
 *   - write cmd_* fields, then increment cmd_seq to send a command
 */
#include <stdint.h>

#define REG32(a) (*(volatile uint32_t *)(a))

/* RCC / FLASH */
#define RCC_CR      REG32(0x40021000)
#define RCC_CFGR    REG32(0x40021004)
#define RCC_APB2ENR REG32(0x40021018)
#define FLASH_ACR   REG32(0x40022000)
/* GPIOA */
#define GPIOA_CRL   REG32(0x40010800)
#define GPIOA_CRH   REG32(0x40010804)
#define GPIOA_ODR   REG32(0x4001080C)
/* USART1 */
#define U1_SR       REG32(0x40013800)
#define U1_DR       REG32(0x40013804)
#define U1_BRR      REG32(0x40013808)
#define U1_CR1      REG32(0x4001380C)
#define U1_CR3      REG32(0x40013814)
/* SysTick */
#define STK_CTRL    REG32(0xE000E010)
#define STK_LOAD    REG32(0xE000E014)
#define STK_VAL     REG32(0xE000E018)

#define SR_RXNE (1u << 5)
#define SR_TC   (1u << 6)
#define SR_TXE  (1u << 7)
#define CR1_RE  (1u << 2)
#define CR1_TE  (1u << 3)
#define CR1_UE  (1u << 13)

/* STS3032 registers used here */
#define REG_ID          5
#define REG_MODE        33   /* 0 = position, 1 = wheel (closed-loop speed) */
#define REG_TORQUE      40
#define REG_ACC         41   /* 41..47: acc, goal pos, goal time, goal speed */
#define REG_GOAL_SPEED  46
#define REG_LOCK        55   /* EEPROM lock: 0 = unlocked, 1 = locked */
#define REG_PRESENT_POS 56   /* 56..66: pos, speed, load, voltage, temp, ..., moving */

#define BROADCAST 0xFE
#define MAXS 8

/* command opcodes (dbg.cmd_op) */
enum {
    OP_OFF = 0,     /* torque off (cmd_id, 254 = all); also stops spin */
    OP_GOTO = 1,    /* position move: a = pos, b = speed, c = acc */
    OP_READ = 2,    /* read registers: a = addr, b = len -> dbg.raw */
    OP_WRITE = 3,   /* write one register byte: a = addr, b = value */
    OP_SETID = 4,   /* change ID: a = new ID (only one servo on the bus!) */
    OP_SCAN = 5,    /* rescan the bus */
    OP_SPIN = 6,    /* wheel mode: a = signed speed (steps/s), b = reverse period ms (0 = never),
                       c = acc; cmd_id 254 = all servos, else add/replace one servo */
};

static volatile uint32_t ms;
static uint32_t pclk2;

struct servo_t {           /* 11 words */
    uint32_t id, ok, timeouts, bad, err;
    int32_t  pos;          /* 0..4095 */
    int32_t  speed;        /* steps/s, signed */
    int32_t  load;         /* 0.1 % units, signed */
    uint32_t volt_x10;     /* 0.1 V */
    uint32_t temp;         /* deg C */
    uint32_t moving;
};

struct dbg_t {
    uint32_t magic;        /* 0x53545335 'STS5' = this firmware is running */
    uint32_t sysclk;       /* 72000000 = HSE ok, 64000000 = HSI fallback */
    uint32_t baud;         /* bus baud */
    uint32_t nservo;       /* number of servos found */
    uint32_t loops;
    /* command mailbox: fill cmd_op/cmd_id/cmd_a..c, then bump cmd_seq */
    uint32_t cmd_seq;
    uint32_t cmd_op;
    uint32_t cmd_id;       /* target servo ID (254 = broadcast / all) */
    uint32_t cmd_a, cmd_b, cmd_c;
    uint32_t cmd_done;     /* = cmd_seq after executed */
    int32_t  cmd_result;   /* 0 ok, <0 error */
    uint32_t scan_dups;    /* garbled replies seen while scanning (duplicate IDs?) */
    uint32_t spin_dir;     /* 0 = not spinning, 1 = forward, 2 = reversed */
    uint32_t spin_flips;   /* number of direction changes so far */
    uint8_t  raw[64];
    struct servo_t s[MAXS];
};
/* pinned at 0x20000000 (section .dbg in link.ld) so monitor.py always finds it */
__attribute__((section(".dbg"))) volatile struct dbg_t dbg;

/* ---------------- clock / timing ---------------- */
static void clock_init(void)
{
    FLASH_ACR = 0x12;                      /* prefetch on, 2 wait states */
    RCC_CR |= 1u << 16;                    /* HSEON */
    uint32_t t = 0;
    while (!(RCC_CR & (1u << 17)) && ++t < 200000) {}
    if (RCC_CR & (1u << 17)) {
        /* HSE 12 MHz x6 = 72 MHz, APB1 /2, USB /1.5 = 48 MHz */
        RCC_CFGR = (4u << 18) | (1u << 16) | (4u << 8);
        dbg.sysclk = 72000000;
    } else {
        /* fallback: HSI/2 x16 = 64 MHz */
        RCC_CR &= ~(1u << 16);
        RCC_CFGR = (14u << 18) | (4u << 8);
        dbg.sysclk = 64000000;
    }
    RCC_CR |= 1u << 24;                    /* PLLON */
    while (!(RCC_CR & (1u << 25))) {}
    RCC_CFGR |= 2u;                        /* SW = PLL */
    while ((RCC_CFGR & 0xC) != 0x8) {}
    pclk2 = dbg.sysclk;

    STK_LOAD = dbg.sysclk / 1000 - 1;      /* 1 ms tick */
    STK_VAL = 0;
    STK_CTRL = 7;
}

void SysTick_Handler(void) { ms++; }

static void delay_ms(uint32_t d) { uint32_t t0 = ms; while (ms - t0 < d) {} }

/* ---------------- GPIO / USART ---------------- */
static void pa9_tx(void)                   /* AF push-pull 50 MHz */
{
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 4)) | (0xBu << 4);
}

static void pa9_rx(void)                   /* input with pull-up */
{
    GPIOA_ODR |= 1u << 9;
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 4)) | (0x8u << 4);
}

static void led_toggle(void) { GPIOA_ODR ^= 1u << 5; }   /* green LED, PA5 */

static void uart_set_baud(uint32_t baud)
{
    U1_CR1 = 0;
    U1_BRR = (pclk2 + baud / 2) / baud;
    U1_CR3 = 1u << 3;                      /* HDSEL: single-wire half-duplex */
    U1_CR1 = CR1_UE | CR1_TE;
}

static void io_init(void)
{
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 14);      /* AFIO, GPIOA, USART1 */
    GPIOA_CRL = (GPIOA_CRL & ~(0xFu << 20)) | (0x2u << 20); /* PA5 out PP */
    pa9_rx();
    uart_set_baud(1000000);
}

/* send tx, then receive up to nrx bytes; returns bytes received */
static int xfer(const uint8_t *tx, int ntx, uint8_t *rx, int nrx, uint32_t tmo_ms)
{
    U1_CR1 &= ~CR1_RE;
    pa9_tx();
    for (int i = 0; i < ntx; i++) {
        while (!(U1_SR & SR_TXE)) {}
        U1_DR = tx[i];
    }
    while (!(U1_SR & SR_TC)) {}
    pa9_rx();
    (void)U1_SR; (void)U1_DR;              /* clear stale RXNE/ORE */
    U1_CR1 |= CR1_RE;

    uint32_t t0 = ms;
    int n = 0;
    while (n < nrx) {
        if (U1_SR & SR_RXNE) { rx[n++] = (uint8_t)U1_DR; t0 = ms; }
        else if (ms - t0 > tmo_ms) break;
    }
    U1_CR1 &= ~CR1_RE;
    return n;
}

/* ---------------- STS protocol ---------------- */
static uint8_t chk(const uint8_t *p, int n)    /* sum of p[2..n-1], inverted */
{
    uint8_t s = 0;
    for (int i = 2; i < n; i++) s += p[i];
    return (uint8_t)~s;
}

/* returns servo error byte (>=0) or <0 on failure; payload into out */
static int sts_txrx(uint8_t id, uint8_t ins, const uint8_t *par, int npar,
                    uint8_t *out, int nout)
{
    uint8_t tx[40], rx[80];
    tx[0] = 0xFF; tx[1] = 0xFF; tx[2] = id; tx[3] = (uint8_t)(npar + 2); tx[4] = ins;
    for (int i = 0; i < npar; i++) tx[5 + i] = par[i];
    tx[5 + npar] = chk(tx, 5 + npar);

    if (id == BROADCAST) { xfer(tx, 6 + npar, rx, 0, 0); return 0; }  /* no reply */
    int want = 6 + nout;
    int n = xfer(tx, 6 + npar, rx, want, 3);
    if (n == 0) return -1;                         /* no reply */
    if (n < want) return -2;                       /* short reply */
    if (rx[0] != 0xFF || rx[1] != 0xFF || rx[2] != id || rx[3] != nout + 2) return -3;
    if (chk(rx, 5 + nout) != rx[5 + nout]) return -4;
    for (int i = 0; i < nout; i++) out[i] = rx[5 + i];
    return rx[4];
}

static int sts_ping(uint8_t id) { return sts_txrx(id, 0x01, 0, 0, 0, 0); }

static int sts_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out)
{
    uint8_t p[2] = {addr, len};
    return sts_txrx(id, 0x02, p, 2, out, len);
}

static int sts_write(uint8_t id, uint8_t addr, const uint8_t *d, int n)
{
    uint8_t p[32];
    p[0] = addr;
    for (int i = 0; i < n; i++) p[1 + i] = d[i];
    return sts_txrx(id, 0x03, p, n + 1, 0, 0);
}

static int sts_write8(uint8_t id, uint8_t addr, uint8_t v) { return sts_write(id, addr, &v, 1); }

/* ---------------- bus scan / ID ---------------- */
static const uint32_t bauds[] = {1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400};

static int scan_at(uint32_t baud)
{
    uart_set_baud(baud);
    int n = 0;
    dbg.scan_dups = 0;
    for (int id = 0; id <= 253 && n < MAXS; id++) {
        int r = sts_ping((uint8_t)id);
        if (r != -1) {                        /* something answered */
            volatile struct servo_t *v = &dbg.s[n++];
            v->id = id; v->ok = v->timeouts = v->bad = v->err = 0;
            if (r < -1) dbg.scan_dups++;      /* garbled reply: likely several servos with this ID */
        }
        if ((id & 15) == 0) led_toggle();
    }
    return n;
}

/* blocks until at least one servo answers, trying every baud rate */
static void scan(void)
{
    dbg.nservo = 0;
    for (;;) {
        for (unsigned b = 0; b < sizeof bauds / sizeof bauds[0]; b++) {
            int n = scan_at(bauds[b]);
            if (n) { dbg.baud = bauds[b]; dbg.nservo = n; return; }
        }
        delay_ms(200);
    }
}

static int set_id(uint8_t id, uint8_t nid)
{
    if (sts_write8(id, REG_LOCK, 0) < 0) return -10;   /* unlock EEPROM */
    sts_write8(id, REG_ID, nid);                       /* new ID (reply may come from either ID) */
    delay_ms(100);                                     /* servo busy writing EEPROM */
    int r = -11;
    for (int i = 0; i < 5 && r < 0; i++) {             /* lock, now addressed by new ID */
        r = sts_write8(nid, REG_LOCK, 1);
        delay_ms(100);
    }
    if (r < 0) return -11;
    return sts_ping(nid) >= 0 ? 0 : -12;
}

/* ---------------- spin: wheel mode with periodic reversal ---------------- */
static uint8_t  sp_on[MAXS];               /* servo index is spinning */
static int16_t  sp_speed[MAXS];            /* forward speed, signed steps/s */
static uint32_t sp_period, sp_t;           /* reverse every sp_period ms (0 = never) */
static int      sp_sign;                   /* +1 forward, -1 reversed */

static uint16_t speed_raw(int32_t v)       /* STS sign-magnitude: bit 15 = direction */
{
    uint32_t mag = (uint32_t)(v < 0 ? -v : v);
    if (mag > 0x7FFF) mag = 0x7FFF;
    return (uint16_t)(mag | (v < 0 ? 0x8000u : 0));
}

/* SYNC_WRITE (0x83) goal speed (registers 46..47) to every spinning servo at once */
static void spin_sync_write(void)
{
    uint8_t tx[8 + 3 * MAXS], rx[1];
    uint32_t k = 7, n = 0;
    tx[0] = 0xFF; tx[1] = 0xFF; tx[2] = BROADCAST;
    tx[4] = 0x83; tx[5] = REG_GOAL_SPEED; tx[6] = 2;
    for (uint32_t i = 0; i < dbg.nservo; i++) {
        if (!sp_on[i]) continue;
        uint16_t raw = speed_raw(sp_sign * sp_speed[i]);
        tx[k++] = (uint8_t)dbg.s[i].id;
        tx[k++] = raw & 0xFF;
        tx[k++] = raw >> 8;
        n++;
    }
    if (!n) return;
    tx[3] = (uint8_t)(3 * n + 4);           /* LEN = (1 + data len) * N + 4 */
    tx[k] = chk(tx, k);
    xfer(tx, k + 1, rx, 0, 0);              /* broadcast: no reply */
}

static void spin_stop(void)
{
    if (!dbg.spin_dir) return;
    uint8_t zero[2] = {0, 0};
    sts_write(BROADCAST, REG_GOAL_SPEED, zero, 2);  /* speed 0 first */
    sts_write8(BROADCAST, REG_MODE, 0);             /* back to position mode (not persisted) */
    for (int i = 0; i < MAXS; i++) sp_on[i] = 0;
    dbg.spin_dir = 0;
}

static void spin_start(uint8_t id, int32_t speed, uint32_t period, uint8_t acc)
{
    if (!dbg.spin_dir) {                            /* fresh start */
        sp_sign = 1;
        dbg.spin_flips = 0;
    }
    for (uint32_t i = 0; i < dbg.nservo; i++) {
        if (id != BROADCAST && dbg.s[i].id != id) continue;
        uint8_t sid = (uint8_t)dbg.s[i].id;
        /* mode 33 sits in the EEPROM area; with the EEPROM locked the change
           is not persisted and the servo is back in position mode after power-off */
        sts_write8(sid, REG_MODE, 1);
        sts_write8(sid, REG_TORQUE, 1);
        sts_write8(sid, REG_ACC, acc);
        sp_speed[i] = (int16_t)speed;
        sp_on[i] = 1;
    }
    sp_period = period;
    sp_t = ms;
    dbg.spin_dir = sp_sign > 0 ? 1 : 2;
    spin_sync_write();
}

static void spin_tick(void)
{
    if (!dbg.spin_dir || !sp_period || ms - sp_t < sp_period) return;
    sp_t = ms;
    sp_sign = -sp_sign;                             /* reverse all spinning servos together */
    dbg.spin_dir = sp_sign > 0 ? 1 : 2;
    dbg.spin_flips++;
    spin_sync_write();
}

/* ---------------- commands ---------------- */
static void do_command(void)
{
    uint8_t id = (uint8_t)dbg.cmd_id;
    int r = 0;
    if (dbg.cmd_op != OP_READ && dbg.cmd_op != OP_SPIN) spin_stop();

    switch (dbg.cmd_op) {
    case OP_GOTO: {
        uint32_t pos = dbg.cmd_a & 0xFFF, spd = dbg.cmd_b & 0x7FFF;
        uint8_t d[7] = {(uint8_t)dbg.cmd_c, pos & 0xFF, pos >> 8, 0, 0, spd & 0xFF, spd >> 8};
        /* Enable torque FIRST, then write the goal: this servo sets target = current
           position whenever it receives torque=1, so writing torque afterwards would
           cancel the goal just sent. */
        r = sts_write8(id, REG_TORQUE, 1);
        if (r >= 0) r = sts_write(id, REG_ACC, d, 7);   /* acc, goal pos, time, speed */
        break;
    }
    case OP_READ: {
        uint8_t n = dbg.cmd_b > 64 ? 64 : (uint8_t)dbg.cmd_b;
        uint8_t tmp[64];
        r = sts_read(id, (uint8_t)dbg.cmd_a, n, tmp);
        for (int i = 0; i < n; i++) dbg.raw[i] = tmp[i];
        break;
    }
    case OP_WRITE: r = sts_write8(id, (uint8_t)dbg.cmd_a, (uint8_t)dbg.cmd_b); break;
    case OP_SETID: r = set_id(id, (uint8_t)dbg.cmd_a); scan(); break;
    case OP_SCAN:  scan(); break;
    case OP_SPIN:
        if (!dbg.nservo) { r = -20; break; }
        spin_start(id, (int32_t)dbg.cmd_a, dbg.cmd_b, (uint8_t)dbg.cmd_c);
        break;
    default:       r = sts_write8(id, REG_TORQUE, 0); break;   /* OP_OFF */
    }
    dbg.cmd_result = r < 0 ? r : 0;
    dbg.cmd_done = dbg.cmd_seq;
}

int main(void)
{
    clock_init();
    io_init();
    dbg.magic = 0x53545335;

    scan();
    sts_write8(BROADCAST, REG_TORQUE, 0);             /* torque off for all: turn by hand */
    dbg.cmd_done = dbg.cmd_seq;

    uint32_t last_led = 0;
    for (;;) {
        dbg.loops++;
        if (dbg.cmd_seq != dbg.cmd_done) do_command();
        spin_tick();

        int all_ok = 1;
        for (uint32_t i = 0; i < dbg.nservo; i++) {
            volatile struct servo_t *v = &dbg.s[i];
            uint8_t d[11];
            int e = sts_read((uint8_t)v->id, REG_PRESENT_POS, 11, d);  /* 56..66 */
            if (e >= 0) {
                v->ok++;
                v->err = e;
                v->pos = d[0] | d[1] << 8;
                int sp = d[2] | d[3] << 8;  v->speed = (sp & 0x8000) ? -(sp & 0x7FFF) : sp;
                int l = d[4] | d[5] << 8;   v->load = (l & 0x400) ? -(l & 0x3FF) : l;
                v->volt_x10 = d[6];
                v->temp = d[7];
                v->moving = d[10];
            } else {
                all_ok = 0;
                if (e == -1) v->timeouts++; else v->bad++;
            }
        }

        uint32_t period = all_ok ? 500 : 100;         /* slow blink = OK, fast = bus errors */
        if (ms - last_led >= period) { led_toggle(); last_led = ms; }
        delay_ms(10);
    }
}

/* ---------------- startup ---------------- */
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss, _sdbg, _edbg;

void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss;) *d++ = 0;
    for (d = &_sdbg; d < &_edbg;) *d++ = 0;
    main();
    for (;;) {}
}

void Default_Handler(void) { for (;;) {} }

__attribute__((section(".isr_vector"), used))
void (*const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    0, 0, 0, 0,
    Default_Handler, Default_Handler, 0, Default_Handler, SysTick_Handler,
};
