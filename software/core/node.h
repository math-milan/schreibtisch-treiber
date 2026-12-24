/*
 * Behaviour of one board: protocol, leg state machine, leader/follower sync,
 * protections and position storage. No hardware access, so the host tests run
 * the very same code.
 */
#ifndef NODE_H
#define NODE_H

#include "control.h"
#include "flash_layout.h"
#include "params.h"
#include "poslog.h"
#include "proto.h"

#define FW_VERSION          0x00010000u     /* 1.0.0 */

#define NODE_TICK_HZ        1000
#define NODE_FAST_HZ        4000

#define SYNC_ACTIVE_MS      10
#define SYNC_IDLE_MS        100
#define PEER_TIMEOUT_MS     100
#define KEEPALIVE_MS        500
#define SETTLE_MS           200

enum node_state {
    ST_IDLE = 0,
    ST_MOVE = 1,        /* leader: following its own profile */
    ST_TRACK = 2,       /* follower: following the leader */
    ST_HOME_DOWN = 3,
    ST_HOME_BACK = 4,
    ST_HOME_WAIT = 5,   /* leader done, waiting for the follower */
    ST_REVERSE = 6,     /* backing off after a collision */
    ST_FAULT = 7,
};

enum node_fault {
    F_NONE = 0,
    F_ENCODER = 1,      /* I2C error or no magnet */
    F_UNDERVOLT = 2,
    F_OVERTEMP = 3,
    F_STALL = 4,
    F_COLLISION = 5,
    F_DIRECTION = 6,    /* motor or encoder sign wrong, or running away */
    F_SKEW = 7,
    F_PEER_LOST = 8,
    F_PEER_FAULT = 9,
    F_HOMING = 10,
};

enum sync_mode { SYNC_IDLE = 0, SYNC_TRACK = 1, SYNC_HOME = 2, SYNC_ABORT = 3 };

/* SYNC_RSP flags */
#define PEER_HOMED      0x01u
#define PEER_COLLIDED   0x02u

typedef struct {
    uint16_t enc_raw;
    bool enc_ok;        /* read succeeded and magnet detected */
    float vbus;
    float temp_c;
} node_inputs_t;

typedef struct {
    bool enable;        /* false: both half bridges off (coast) */
    float duty;         /* -1..1, positive = M+; 0 with enable = brake */
} motor_cmd_t;

typedef struct {
    void (*send)(void *ctx, const frame_t *f);
    void (*reboot_to_bootloader)(void *ctx);
    void *ctx;
} node_hal_t;

typedef struct {
    bool seen;
    uint32_t last_ms;
    uint8_t state, fault, flags, motion_id;
    int32_t pos;
} peer_t;

typedef struct {
    node_hal_t hal;
    const flash_ops_t *flash;
    uint8_t uid[8];
    params_t p;
    poslog_t log;

    uint32_t ms;
    node_inputs_t in;

    encoder_t enc;
    int32_t offset;             /* pos = enc.counts + offset */
    bool restored;              /* poslog evaluated */
    bool homed;

    volatile uint8_t state;
    uint8_t fault;
    uint8_t motion_id;

    traj_t traj;                /* leader and homing */
    float ref_pos_frac;         /* follower: extrapolation remainder */
    int32_t ref_pos;
    float ref_vel;              /* counts/s */
    float intent_vel;           /* unthrottled profile velocity */
    velctrl_t vel;
    curctrl_t cur;

    /* shared with the fast loop */
    volatile bool drive;
    volatile bool brake;
    volatile float i_ref;
    volatile float i_limit;
    volatile float omega;       /* rev/s */

    uint32_t state_since;
    uint32_t keepalive_ms;
    uint32_t enc_bad_ms, stall_ms, lag_ms, over_ms, dir_ms, settle_ms, done_ms;
    float i_filtered;
    bool collided;
    int8_t collided_dir;
    bool save_pending;
    uint32_t save_at;

    peer_t peer;
    uint32_t sync_at;
    uint32_t abort_until;
    uint32_t sync_rx_ms;        /* follower */
    uint8_t done_id;            /* follower: motion already finished */

    uint32_t discover_at;
    bool discover_pending;
    uint8_t discover_seq, discover_to;
    uint8_t telem_hz, telem_to;
    uint32_t telem_at;
    bool reboot_pending;
    uint32_t reboot_at;
} node_t;

void node_init(node_t *n, const node_hal_t *hal, const flash_ops_t *flash,
               const uint8_t uid[8]);
void node_tick(node_t *n, const node_inputs_t *in);            /* 1 kHz */
motor_cmd_t node_fast(node_t *n, float v_shunt, float vbus);   /* 4 kHz */
void node_on_frame(node_t *n, const frame_t *f);
int32_t node_pos(const node_t *n);                             /* counts */

#endif
