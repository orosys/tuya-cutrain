/* Shared RAM status block (0x0280) for curtain.c and ctl2.c.
 * STM8 stores u16 big-endian; the host tool byte-swaps. No padding on STM8. */
#ifndef STATUS_H
#define STATUS_H
#include <stdint.h>
#ifdef __SDCC
#define PACKED
#else
#define PACKED __attribute__((packed))
#endif

#define ST_BASE 0x0280
#define BACK_MAX 25u  /* steps of 8 ms and one Hall transition each */

enum { ST_IDLE, ST_SETTLE, ST_RUN, ST_COAST, ST_BACK };
enum { WHY_NONE, WHY_ARRIVED, WHY_END_OPEN, WHY_END_CLOSE, WHY_OBSTACLE,
       WHY_USER, WHY_TIMEOUT, WHY_OVERCURRENT, WHY_NOSTART, WHY_LIMIT,
       WHY_JOG_DONE, WHY_REVERSE, WHY_OVERLOAD, WHY_WRONG_WAY, WHY_SENSOR,
       WHY_COAST_TIMEOUT, WHY_BLOCKED, WHY_FAULT, WHY_TEACH };
/* host commands (write arg/arg2 first, then cmd) */
enum { C_NONE, C_OPEN, C_CLOSE, C_STOP, C_GOTO /*arg=pct*/, C_FORGET,
       C_FLIP, C_PAIR, C_JOG /*arg=dir(0 relay off,1 on) arg2=ms*/,
       C_SETCAL /*arg=travel arg2=pos*/, C_REPORT, C_CLEAR,
       C_MARK /*= both keys 2 s*/, C_TEACH /*= both keys 5 s*/, C_INIT /*= power-on init now*/ };
#define O_HANDPULL 0x01   /* cfg_opts: hand pull starts a move */
#define O_OBSTLOCK 0x02   /* cfg_opts: obstacle blocks remote commands */
#define O_HANDASSIST 0x04 /* cfg_opts: flip relay so the hand-moved direction is not diode-braked */
#define O_BOOTINIT 0x08   /* cfg_opts: power-on initialization run (re-zero at an end) */
#define O_SLOW 0x10       /* cfg_opts: slow approach before every destination (saved in EEPROM) */

#define F_CAL      0x01
#define F_POSVALID 0x02
#define F_OPENDIR  0x04   /* 1: relay on (CW) opens */
#define F_OPENING  0x08
#define F_SEEK     0x10
#define F_SEAT     0x20
#define F_HAVEOPEN 0x40
#define F_JOG      0x80

typedef struct {
    uint8_t  magic[2];   /* 'C' '2' */  /* version 2 = integrated */
    uint8_t  version;
    uint8_t  cmd;
    uint16_t arg;
    uint16_t arg2;
    uint8_t  state;
    uint8_t  why;
    uint8_t  flags;
    uint8_t  duty;
    int16_t  pos;        /* counts, 0 = closed end */
    int16_t  target;
    uint16_t travel;     /* counts closed -> open */
    uint8_t  pct;        /* 255 = unknown */
    uint8_t  coast_est;
    uint16_t tick;
    uint16_t adc_now;
    uint16_t adc_max;    /* last move */
    uint16_t edges;      /* last move */
    uint16_t bad;        /* invalid hall transitions, total */
    uint16_t rx_frames;
    uint16_t rx_err;
    uint16_t tx_frames;
    uint8_t  last_rx_cmd;
    uint8_t  net;        /* module network status, 255 unknown */
    uint8_t  last_dp;
    uint8_t  last_dp_val;
    uint16_t cfg_seek_ms;
    uint16_t cfg_stall_ms;
    uint16_t cfg_start_ms;
    uint16_t cfg_oc;
    uint8_t  hall;
    uint8_t  reset_src;
    uint16_t run_ms;     /* last move */
    uint16_t cfg_ramp_ms;
    uint16_t moves;
    uint8_t  cfg_end_pct;   /* stall within this % of an end = end */
    uint8_t  cfg_slow_pct;  /* calibrated end approach: slow zone, % of travel */
    uint16_t tx_drop;
    /* v2 */
    uint8_t  speed;      /* DP105 0..255, PWM cap = 30 + speed*70/255 */
    uint8_t  fault;      /* lock reason (why code), 0 = none */
    uint8_t  blocked;    /* obstacle: remote motion refused */
    uint8_t  teach;      /* 1 = closed reference set, waiting open mark */
    uint8_t  keys;       /* debounced: bit0 OPEN, bit1 CLOSE, bit2 PD1 */
    uint8_t  cfg_opts;
    uint16_t cfg_load;   /* sustained load ADC raw */
    uint8_t  cfg_hand;   /* hand pull counts */
    uint8_t  ee_gen;
    uint16_t dup;        /* duplicate Zigbee frames dropped */
    uint8_t  ee_err;
    uint8_t  opt_ok;
    /* v3 */
    uint8_t  cfg_slow_duty; /* PWM % in the end slow zone */
    uint8_t  assist;        /* hand assist holding the relay off its idle position */
    uint8_t  seat_coast;    /* learned coast after a slow soft-end stop (RAM) */
    uint8_t  init_stage;    /* power-on initialization: 0 done, 1 waiting, 2/3 learning */
    /* v8 */
    uint8_t  cfg_back_ms;   /* legacy name: 0..25 steps, NOT milliseconds. DP106 uses ms. */
    uint8_t  cfg_back_duty; /* reserved for layout compatibility, full duty only */
    /* status format 5: most recent obstacle lock, retained until reset */
    int16_t  block_pos;
    uint8_t  block_why;
} PACKED Status;

#endif
