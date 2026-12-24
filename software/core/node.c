#include "node.h"

#include <math.h>
#include <string.h>

#define TICK_DT             (1.0f / NODE_TICK_HZ)
#define FAST_DT             (1.0f / NODE_FAST_HZ)
#define PEER_START_MS       150
#define ENC_BAD_LIMIT_MS    20
#define STARTUP_GRACE_MS    300
#define ARRIVE_TOL_MM       0.2f
#define ARRIVE_TIMEOUT_MS   1000

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static bool is_leader(const node_t *n) { return n->p.node_addr < 1.5f; }
static bool is_dual(const node_t *n) { return n->p.dual > 0.5f; }
static float mm(const node_t *n, float millimetres) { return millimetres * n->p.counts_per_mm; }
static int32_t max_counts(const node_t *n) { return (int32_t)mm(n, n->p.max_height_mm); }
static int32_t to_um(const node_t *n, int32_t counts)
{
    return (int32_t)((float)counts * 1000.0f / n->p.counts_per_mm);
}

int32_t node_pos(const node_t *n) { return n->enc.counts + n->offset; }

static bool is_active(const node_t *n)
{
    return n->state != ST_IDLE && n->state != ST_FAULT && n->state != ST_HOME_WAIT;
}

/* leader: a motion is in progress, the follower must take part */
static bool is_motion(const node_t *n) { return n->state != ST_IDLE && n->state != ST_FAULT; }

/* ---- position storage ------------------------------------------------- */

static void save_now(node_t *n, uint8_t flags)
{
    poslog_append(&n->log, flags, node_pos(n), n->enc.raw);
}

static void drive_off(node_t *n)
{
    n->drive = false;
    n->i_ref = 0.0f;
}

static void schedule_save(node_t *n)
{
    n->save_pending = true;
    n->save_at = n->ms + SETTLE_MS;
}

static void set_state(node_t *n, uint8_t state)
{
    n->state = state;
    n->state_since = n->ms;
    n->stall_ms = n->lag_ms = n->over_ms = n->dir_ms = n->done_ms = 0;
    n->settle_ms = 0;
}

static void stop_motion(node_t *n)
{
    bool was_active = is_motion(n);
    drive_off(n);
    set_state(n, n->fault ? ST_FAULT : ST_IDLE);
    n->ref_vel = n->intent_vel = 0.0f;
    if (was_active)
        schedule_save(n);
}

static void abort_motion(node_t *n)
{
    if (n->state == ST_HOME_DOWN || n->state == ST_HOME_BACK)
        n->homed = false;
    if (is_leader(n))
        n->abort_until = n->ms + 200;
    stop_motion(n);
}

static void raise_fault(node_t *n, uint8_t fault)
{
    if (n->state == ST_FAULT)
        return;
    drive_off(n);
    n->fault = fault;
    abort_motion(n);
    set_state(n, ST_FAULT);
}

/* Start of any movement: mark the stored position as unreliable. */
static void begin_drive(node_t *n)
{
    save_now(n, (uint8_t)((n->homed ? POSLOG_HOMED : 0) | POSLOG_MOVING));
    n->save_pending = false;
    n->vel.integ = 0.0f;
    n->collided = false;
    n->i_filtered = 0.0f;
    n->i_ref = 0.0f;
    n->i_limit = n->p.current_max_a;
    n->ref_pos = node_pos(n);
    n->ref_vel = n->intent_vel = 0.0f;
    n->drive = true;
}

/* ---- homing (both roles) ---------------------------------------------- */

static void start_homing(node_t *n)
{
    n->homed = false;
    n->i_ref = 0.0f;
    begin_drive(n);
    n->i_limit = n->p.home_current_a;
    traj_reset(&n->traj, node_pos(n));
    set_state(n, ST_HOME_DOWN);
}

static void homing_down(node_t *n)
{
    float speed = mm(n, n->p.home_mm_s);
    int32_t pos = node_pos(n);

    n->traj.pos -= speed * TICK_DT;
    double floor = (double)pos - mm(n, n->p.lead_max_mm);
    if (n->traj.pos < floor)
        n->traj.pos = floor;
    n->ref_pos = (int32_t)n->traj.pos;
    n->ref_vel = n->intent_vel = -speed;

    if (n->ms - n->state_since > STARTUP_GRACE_MS && fabsf(n->enc.vel) < 0.2f * speed)
        n->stall_ms++;
    else
        n->stall_ms = 0;

    if (n->stall_ms >= (uint32_t)n->p.stall_ms) {
        /* the zero point is home_backoff_mm above the mechanical stop */
        n->offset = -(int32_t)mm(n, n->p.home_backoff_mm) - n->enc.counts;
        traj_reset(&n->traj, node_pos(n));
        n->traj.target = 0.0;
        n->vel.integ = 0.0f;
        n->i_limit = n->p.current_max_a;
        set_state(n, ST_HOME_BACK);
    } else if ((float)(n->ms - n->state_since) * TICK_DT >
               1.5f * n->p.max_height_mm / n->p.home_mm_s) {
        raise_fault(n, F_HOMING);
    }
}

static void homing_back(node_t *n)
{
    traj_step(&n->traj, mm(n, n->p.home_mm_s), mm(n, n->p.accel_mm_s2), TICK_DT, 1.0f);
    n->ref_pos = (int32_t)n->traj.pos;
    n->ref_vel = n->intent_vel = n->traj.vel;

    if (fabs((double)node_pos(n) - n->traj.pos) > mm(n, n->p.lead_max_mm))
        n->lag_ms++;
    else
        n->lag_ms = 0;
    if (n->lag_ms > 1000) {
        raise_fault(n, F_HOMING);
        return;
    }

    if (!traj_done(&n->traj))
        return;
    n->done_ms++;
    if (fabsf((float)node_pos(n)) < mm(n, ARRIVE_TOL_MM) || n->done_ms > ARRIVE_TIMEOUT_MS) {
        n->homed = true;
        if (is_leader(n) && is_dual(n)) {
            drive_off(n);
            set_state(n, ST_HOME_WAIT);
            schedule_save(n);
        } else {
            if (!is_leader(n))
                n->done_id = n->motion_id;
            stop_motion(n);
        }
    }
}

/* ---- stall and collision detection ------------------------------------ */

static void detect_collision(node_t *n)
{
    if (!n->drive || n->ms - n->state_since < STARTUP_GRACE_MS)
        return;

    n->i_filtered += (fabsf(n->cur.i_meas) - n->i_filtered) * 0.05f;
    n->over_ms = n->i_filtered > n->p.collision_a ? n->over_ms + 1 : 0;

    float intent = fabsf(n->intent_vel);
    bool stalled = intent > 0.3f * mm(n, n->p.vmax_mm_s) && fabsf(n->enc.vel) < 0.2f * intent;
    n->stall_ms = stalled ? n->stall_ms + 1 : 0;

    float err = fabsf((float)(n->ref_pos - node_pos(n)));
    n->lag_ms = err > 0.9f * mm(n, n->p.lead_max_mm) ? n->lag_ms + 1 : 0;

    if (n->over_ms >= (uint32_t)n->p.collision_ms || n->stall_ms >= (uint32_t)n->p.stall_ms ||
        n->lag_ms >= 1000) {
        n->collided = true;
        n->collided_dir = n->intent_vel >= 0.0f ? 1 : -1;
        n->over_ms = n->stall_ms = n->lag_ms = 0;
    }
}

/* ---- leader ----------------------------------------------------------- */

static uint8_t can_start(node_t *n, bool need_homed)
{
    if (n->state == ST_FAULT)
        return ACK_FAULT;
    if (!n->in.enc_ok || n->in.vbus < n->p.vbus_min_v || n->in.temp_c > n->p.temp_max_c)
        return ACK_FAILED;
    if (need_homed && !n->homed)
        return ACK_NOT_HOMED;
    if (is_dual(n)) {
        if (!n->peer.seen || n->ms - n->peer.last_ms > 3 * SYNC_IDLE_MS)
            return ACK_NO_PEER;
        if (n->peer.fault)
            return ACK_FAULT;
        if (need_homed && !(n->peer.flags & PEER_HOMED))
            return ACK_NOT_HOMED;
        if (need_homed &&
            fabsf((float)(n->peer.pos - node_pos(n))) > mm(n, n->p.skew_max_mm))
            return ACK_NOT_HOMED;
    }
    return ACK_OK;
}

static uint8_t cmd_move(node_t *n, int32_t target)
{
    if (target < 0 || target > max_counts(n))
        return ACK_RANGE;
    if (n->state == ST_MOVE) {
        n->traj.target = target;
        n->done_ms = 0;
        return ACK_OK;
    }
    if (n->state != ST_IDLE && n->state != ST_FAULT)
        return ACK_BUSY;
    uint8_t code = can_start(n, true);
    if (code != ACK_OK)
        return code;
    n->motion_id++;
    n->peer.last_ms = n->ms; /* idle sync is slow: time out from now on */
    begin_drive(n);
    traj_reset(&n->traj, node_pos(n));
    n->traj.target = target;
    n->abort_until = 0;
    n->sync_at = n->ms;
    set_state(n, ST_MOVE);
    return ACK_OK;
}

static uint8_t cmd_home(node_t *n)
{
    if (n->state == ST_HOME_DOWN || n->state == ST_HOME_BACK || n->state == ST_HOME_WAIT)
        return ACK_OK;
    if (n->state != ST_IDLE && n->state != ST_FAULT)
        return ACK_BUSY;
    uint8_t code = can_start(n, false);
    if (code != ACK_OK)
        return code;
    n->motion_id++;
    n->peer.last_ms = n->ms;
    n->abort_until = 0;
    n->sync_at = n->ms;
    start_homing(n);
    return ACK_OK;
}

static void start_reverse(node_t *n)
{
    int32_t target = node_pos(n) - n->collided_dir * (int32_t)mm(n, n->p.reverse_mm);
    if (target < 0)
        target = 0;
    if (target > max_counts(n))
        target = max_counts(n);
    traj_reset(&n->traj, node_pos(n));
    n->traj.target = target;
    n->vel.integ = 0.0f;
    n->collided = false;
    n->i_filtered = 0.0f;
    set_state(n, ST_REVERSE);
}

static void leader_profile(node_t *n)
{
    int32_t pos = node_pos(n);
    bool dual = is_dual(n);

    if (n->state == ST_MOVE && n->ms - n->keepalive_ms > KEEPALIVE_MS) {
        traj_stop(&n->traj, mm(n, n->p.accel_mm_s2));
        n->keepalive_ms = n->ms; /* only once per timeout */
    }

    /* do not run away from the slower leg */
    float lead = fabsf((float)(n->traj.pos - pos));
    if (dual && n->peer.motion_id == n->motion_id) {
        float peer_lead = fabsf((float)(n->traj.pos - n->peer.pos));
        if (peer_lead > lead)
            lead = peer_lead;
    }
    float lead_max = mm(n, n->p.lead_max_mm);
    float scale = clampf(2.0f * (lead_max - lead) / lead_max, 0.0f, 1.0f);
    if (dual && n->peer.motion_id != n->motion_id)
        scale = 0.0f; /* wait until the follower has started */

    traj_step(&n->traj, mm(n, n->p.vmax_mm_s), mm(n, n->p.accel_mm_s2), TICK_DT, scale);
    n->ref_pos = (int32_t)n->traj.pos;
    n->ref_vel = n->traj.vel * scale;
    n->intent_vel = n->traj.vel;

    bool peer_collided = dual && n->peer.motion_id == n->motion_id &&
                         (n->peer.flags & PEER_COLLIDED);
    if (n->state == ST_MOVE) {
        if (n->collided || peer_collided) {
            if (!n->collided)
                n->collided_dir = n->intent_vel >= 0.0f ? 1 : -1;
            start_reverse(n);
            return;
        }
    } else if (n->collided) {
        raise_fault(n, F_COLLISION);
        return;
    }

    if (!traj_done(&n->traj)) {
        n->done_ms = 0;
        return;
    }
    float tol = mm(n, ARRIVE_TOL_MM);
    bool arrived = fabs((double)pos - n->traj.target) < tol &&
                   (!dual || fabs((double)n->peer.pos - n->traj.target) < tol);
    if (arrived || ++n->done_ms > ARRIVE_TIMEOUT_MS) {
        if (n->state == ST_REVERSE)
            raise_fault(n, F_COLLISION);
        else
            stop_motion(n);
    }
}

static void leader_supervise_peer(node_t *n)
{
    if (!is_dual(n) || !is_motion(n))
        return;
    if (n->ms - n->peer.last_ms > PEER_TIMEOUT_MS) {
        raise_fault(n, F_PEER_LOST);
        return;
    }
    if (n->peer.fault) {
        raise_fault(n, F_PEER_FAULT);
        return;
    }
    bool following = n->peer.motion_id == n->motion_id;
    if (!following) {
        if (n->ms - n->state_since > PEER_START_MS && n->state != ST_REVERSE)
            raise_fault(n, F_PEER_FAULT);
        return;
    }
    if (n->state == ST_HOME_WAIT) {
        if (n->peer.state == ST_IDLE) {
            if (n->peer.flags & PEER_HOMED)
                stop_motion(n);
            else
                raise_fault(n, F_PEER_FAULT);
        }
        return;
    }
    if ((n->state == ST_MOVE || n->state == ST_REVERSE) && n->ms - n->state_since > PEER_START_MS) {
        if (n->peer.state != ST_TRACK)
            raise_fault(n, F_PEER_FAULT);
        else if (fabsf((float)(n->peer.pos - node_pos(n))) > mm(n, n->p.skew_max_mm))
            raise_fault(n, F_SKEW);
    }
}

static void leader_send_sync(node_t *n)
{
    if (!is_dual(n) || (int32_t)(n->ms - n->sync_at) < 0)
        return;

    uint8_t mode = SYNC_IDLE;
    if (n->state == ST_MOVE || n->state == ST_REVERSE)
        mode = SYNC_TRACK;
    else if (n->state == ST_HOME_DOWN || n->state == ST_HOME_BACK || n->state == ST_HOME_WAIT)
        mode = SYNC_HOME;
    else if (n->state == ST_FAULT || (int32_t)(n->abort_until - n->ms) > 0)
        mode = SYNC_ABORT;
    n->sync_at = n->ms + (mode == SYNC_IDLE ? SYNC_IDLE_MS : SYNC_ACTIVE_MS);

    frame_t f = { .dst = ADDR_FOLLOWER, .src = ADDR_LEADER, .type = MSG_SYNC };
    pl_u8(&f, mode);
    pl_u8(&f, n->motion_id);
    pl_u32(&f, (uint32_t)n->ref_pos);
    pl_u32(&f, (uint32_t)(int32_t)n->ref_vel);
    pl_u32(&f, (uint32_t)(int32_t)n->intent_vel);
    n->hal.send(n->hal.ctx, &f);
}

/* ---- follower --------------------------------------------------------- */

static void follower_sync(node_t *n, const frame_t *f)
{
    if (f->len < 14)
        return;
    uint8_t mode = f->payload[0];
    uint8_t id = f->payload[1];
    n->sync_rx_ms = n->ms;

    if (mode == SYNC_ABORT) {
        if (is_active(n))
            abort_motion(n);
    } else if (mode == SYNC_HOME) {
        if (n->state == ST_IDLE && id != n->done_id) {
            n->motion_id = id;
            n->done_id = id; /* an aborted run is not restarted */
            if (n->in.enc_ok && n->in.vbus >= n->p.vbus_min_v)
                start_homing(n);
        }
    } else if (mode == SYNC_TRACK) {
        if (n->state == ST_IDLE && id != n->done_id) {
            n->motion_id = id;
            n->done_id = id;
            if (n->homed && n->in.enc_ok && n->in.vbus >= n->p.vbus_min_v) {
                begin_drive(n);
                set_state(n, ST_TRACK);
            }
        }
        if (n->state == ST_TRACK && id == n->motion_id) {
            int32_t intent = (int32_t)rd_u32(&f->payload[10]);
            if (n->collided && (intent * n->collided_dir) < 0)
                n->collided = false; /* the leader is reversing */
            n->ref_pos = (int32_t)rd_u32(&f->payload[2]);
            n->ref_pos_frac = 0.0f;
            n->ref_vel = (float)(int32_t)rd_u32(&f->payload[6]);
            n->intent_vel = (float)intent;
            n->settle_ms = 0;
        }
    } else if (n->state == ST_TRACK) { /* SYNC_IDLE: the leader is done */
        n->ref_vel = n->intent_vel = 0.0f;
        if (!n->settle_ms)
            n->settle_ms = n->ms;
    }

    frame_t r = { .dst = ADDR_LEADER, .src = ADDR_FOLLOWER, .type = MSG_SYNC_RSP, .seq = f->seq };
    pl_u8(&r, n->state);
    pl_u8(&r, n->fault);
    pl_u8(&r, (uint8_t)((n->homed ? PEER_HOMED : 0) | (n->collided ? PEER_COLLIDED : 0)));
    pl_u8(&r, n->motion_id);
    pl_u32(&r, (uint32_t)node_pos(n));
    n->hal.send(n->hal.ctx, &r);
}

static void follower_tick(node_t *n)
{
    if (is_active(n) && n->ms - n->sync_rx_ms > PEER_TIMEOUT_MS) {
        raise_fault(n, F_PEER_LOST);
        return;
    }
    if (n->state == ST_TRACK) {
        n->ref_pos_frac += n->ref_vel * TICK_DT;
        int32_t whole = (int32_t)n->ref_pos_frac;
        n->ref_pos += whole;
        n->ref_pos_frac -= (float)whole;
        if (n->settle_ms && n->ms - n->settle_ms > SETTLE_MS)
            stop_motion(n);
    }
}

/* ---- ticks ------------------------------------------------------------ */

static void restore_position(node_t *n)
{
    n->restored = true;
    if (!n->log.have_last)
        return;
    const poslog_rec_t *r = &n->log.last;
    if ((r->flags & POSLOG_MOVING) || !(r->flags & POSLOG_HOMED))
        return; /* power was lost while moving: home again */
    int32_t d = encoder_diff(n->enc.raw, r->angle);
    if (n->p.enc_invert > 0.5f)
        d = -d;
    n->offset = r->pos + d - n->enc.counts;
    n->homed = true;
}

static void protect(node_t *n)
{
    n->enc_bad_ms = n->in.enc_ok ? 0 : n->enc_bad_ms + 1;
    if (n->enc_bad_ms == ENC_BAD_LIMIT_MS) {
        if (is_motion(n))
            raise_fault(n, F_ENCODER);
        n->homed = false; /* turns may have been missed */
    }
    n->brake = n->in.vbus > n->p.vbus_max_v;

    if (!is_motion(n))
        return;
    if (n->in.vbus < n->p.vbus_min_v) {
        uint8_t flags = n->homed ? POSLOG_HOMED : 0;
        raise_fault(n, F_UNDERVOLT);
        /* store at once, the supply may be gone in a few milliseconds */
        save_now(n, flags);
        n->save_pending = false;
        return;
    }
    if (n->in.temp_c > n->p.temp_max_c) {
        raise_fault(n, F_OVERTEMP);
        return;
    }
    if (!n->drive)
        return;

    float duty = n->cur.duty;
    bool wrong = fabsf(duty) > 0.3f && duty * n->enc.vel < 0.0f && fabsf(n->enc.vel) > 2.0f * 4096.0f;
    bool runaway = fabsf((float)(n->ref_pos - node_pos(n))) > 4.0f * mm(n, n->p.lead_max_mm) &&
                   n->state != ST_TRACK;
    n->dir_ms = wrong || runaway ? n->dir_ms + 1 : 0;
    if (n->dir_ms > 200) {
        n->homed = false;
        raise_fault(n, F_DIRECTION);
    }
}

static void send_status_frames(node_t *n);

void node_tick(node_t *n, const node_inputs_t *in)
{
    n->ms++;
    n->in = *in;
    if (in->enc_ok) {
        encoder_update(&n->enc, in->enc_raw, n->p.enc_invert > 0.5f, TICK_DT);
        if (!n->restored)
            restore_position(n);
    }
    n->omega = n->enc.vel / 4096.0f;

    protect(n);

    switch (n->state) {
    case ST_HOME_DOWN:
        homing_down(n);
        break;
    case ST_HOME_BACK:
        homing_back(n);
        break;
    case ST_MOVE:
    case ST_REVERSE:
        detect_collision(n);
        leader_profile(n);
        break;
    case ST_TRACK:
        detect_collision(n);
        break;
    default:
        break;
    }

    if (is_leader(n)) {
        if ((n->state == ST_HOME_DOWN || n->state == ST_HOME_BACK || n->state == ST_HOME_WAIT) &&
            n->ms - n->keepalive_ms > KEEPALIVE_MS)
            abort_motion(n);
        leader_supervise_peer(n);
        leader_send_sync(n);
    } else {
        follower_tick(n);
    }

    if (n->drive) {
        float err = (float)(n->ref_pos - node_pos(n));
        n->i_ref = velctrl_step(&n->vel, &n->p, err, n->ref_vel, n->enc.vel, n->i_limit, TICK_DT);
    }

    if (n->save_pending && !is_active(n) && (int32_t)(n->ms - n->save_at) >= 0) {
        n->save_pending = false;
        save_now(n, n->homed ? POSLOG_HOMED : 0);
        if (!is_motion(n))
            poslog_maintain(&n->log);
    }

    send_status_frames(n);
    if (n->reboot_pending && (int32_t)(n->ms - n->reboot_at) >= 0) {
        n->reboot_pending = false;
        n->hal.reboot_to_bootloader(n->hal.ctx);
    }
}

motor_cmd_t node_fast(node_t *n, float v_shunt, float vbus)
{
    motor_cmd_t cmd = { false, 0.0f };
    if (vbus > n->p.vbus_max_v || n->brake) {
        curctrl_reset(&n->cur);
        cmd.enable = true; /* brake: the motor cannot pump the rail up further */
        return cmd;
    }
    if (!n->drive) {
        curctrl_reset(&n->cur);
        return cmd;
    }
    float duty = curctrl_step(&n->cur, &n->p, n->i_ref, n->i_limit, v_shunt, vbus,
                              n->omega, FAST_DT);
    cmd.enable = true;
    cmd.duty = n->p.motor_invert > 0.5f ? -duty : duty;
    return cmd;
}

/* ---- protocol --------------------------------------------------------- */

static void reply_init(const node_t *n, frame_t *r, uint8_t to, uint8_t type, uint8_t seq)
{
    r->dst = to;
    r->src = (uint8_t)n->p.node_addr;
    r->type = type;
    r->seq = seq;
    r->len = 0;
}

static void send_ack(node_t *n, const frame_t *f, uint8_t code)
{
    if (f->dst == ADDR_BROADCAST && f->type != MSG_SET_ADDR)
        return;
    frame_t r;
    reply_init(n, &r, f->src, MSG_ACK, f->seq);
    pl_u8(&r, f->type);
    pl_u8(&r, code);
    n->hal.send(n->hal.ctx, &r);
}

static void send_status(node_t *n, uint8_t to, uint8_t seq)
{
    frame_t r;
    bool peer_ok = n->peer.seen && n->ms - n->peer.last_ms <= 3 * SYNC_IDLE_MS;
    reply_init(n, &r, to, MSG_STATUS, seq);
    pl_u8(&r, n->state);
    pl_u8(&r, n->fault);
    pl_u8(&r, (uint8_t)((n->homed ? 1 : 0) | (peer_ok ? 2 : 0) |
                        ((n->peer.flags & PEER_HOMED) ? 4 : 0)));
    pl_u8(&r, n->peer.state);
    pl_u8(&r, n->peer.fault);
    pl_u32(&r, (uint32_t)to_um(n, node_pos(n)));
    pl_u32(&r, (uint32_t)to_um(n, n->peer.pos));
    pl_u16(&r, (uint16_t)(int16_t)(n->cur.i_meas * 1000.0f));
    pl_u16(&r, (uint16_t)(n->in.vbus * 1000.0f));
    pl_u16(&r, (uint16_t)(int16_t)(n->in.temp_c * 10.0f));
    pl_u32(&r, FW_VERSION);
    n->hal.send(n->hal.ctx, &r);
}

static void send_status_frames(node_t *n)
{
    frame_t r;
    if (n->discover_pending && (int32_t)(n->ms - n->discover_at) >= 0) {
        n->discover_pending = false;
        reply_init(n, &r, n->discover_to, MSG_DISCOVER_RSP, n->discover_seq);
        pl_bytes(&r, n->uid, 8);
        pl_u8(&r, (uint8_t)n->p.node_addr);
        pl_u8(&r, 0); /* application, not bootloader */
        pl_u32(&r, FW_VERSION);
        n->hal.send(n->hal.ctx, &r);
    }
    if (n->telem_hz && (int32_t)(n->ms - n->telem_at) >= 0) {
        n->telem_at = n->ms + NODE_TICK_HZ / n->telem_hz;
        reply_init(n, &r, n->telem_to, MSG_TELEMETRY, 0);
        pl_u32(&r, n->ms);
        pl_u32(&r, (uint32_t)to_um(n, node_pos(n)));
        pl_u32(&r, (uint32_t)to_um(n, n->drive ? n->ref_pos : node_pos(n)));
        pl_u32(&r, (uint32_t)to_um(n, (int32_t)n->enc.vel));
        pl_u16(&r, (uint16_t)(int16_t)(n->i_ref * 1000.0f));
        pl_u16(&r, (uint16_t)(int16_t)(n->cur.i_meas * 1000.0f));
        pl_u16(&r, (uint16_t)(int16_t)(n->cur.duty * 1000.0f));
        pl_u16(&r, (uint16_t)(n->in.vbus * 1000.0f));
        pl_u8(&r, n->state);
        pl_u8(&r, n->fault);
        n->hal.send(n->hal.ctx, &r);
    }
}

static uint8_t set_param(node_t *n, uint8_t idx, float value)
{
    if (is_motion(n))
        return ACK_BUSY;
    if (!params_set(&n->p, idx, value))
        return ACK_RANGE;
    return ACK_OK;
}

static void send_param(node_t *n, const frame_t *f, uint8_t idx)
{
    if (idx >= PARAM_COUNT) {
        send_ack(n, f, ACK_RANGE);
        return;
    }
    frame_t r;
    char name[16] = { 0 };
    strncpy(name, params_name(idx), sizeof name - 1);
    reply_init(n, &r, f->src, MSG_PARAM, f->seq);
    pl_u8(&r, idx);
    pl_u8(&r, (uint8_t)PARAM_COUNT);
    pl_f32(&r, params_get(&n->p, idx));
    pl_bytes(&r, name, sizeof name);
    n->hal.send(n->hal.ctx, &r);
}

void node_on_frame(node_t *n, const frame_t *f)
{
    uint8_t own = (uint8_t)n->p.node_addr;
    if (f->dst != own && f->dst != ADDR_BROADCAST)
        return;

    if (f->type == MSG_SYNC) {
        if (!is_leader(n) && f->src == ADDR_LEADER)
            follower_sync(n, f);
        return;
    }
    if (f->type == MSG_SYNC_RSP) {
        if (is_leader(n) && f->src == ADDR_FOLLOWER && f->len >= 8) {
            n->peer.seen = true;
            n->peer.last_ms = n->ms;
            n->peer.state = f->payload[0];
            n->peer.fault = f->payload[1];
            n->peer.flags = f->payload[2];
            n->peer.motion_id = f->payload[3];
            n->peer.pos = (int32_t)rd_u32(&f->payload[4]);
        }
        return;
    }
    if (f->src != ADDR_HOST && f->src != ADDR_HANDSET)
        return;

    switch (f->type) {
    case MSG_PING:
        send_ack(n, f, ACK_OK);
        break;
    case MSG_DISCOVER: {
        /* spread the answers out so that two boards rarely collide */
        uint32_t h = crc32_ieee(f->seq, n->uid, 8);
        n->discover_at = n->ms + (h % 32u) * 2u;
        n->discover_pending = true;
        n->discover_seq = f->seq;
        n->discover_to = f->src;
        break;
    }
    case MSG_SET_ADDR:
        if (f->len >= 9 && memcmp(f->payload, n->uid, 8) == 0) {
            uint8_t code = set_param(n, 0 /* node_addr */, (float)f->payload[8]);
            if (code == ACK_OK && !params_save(&n->p, n->flash))
                code = ACK_FAILED;
            send_ack(n, f, code);
        }
        break;
    case MSG_GET_STATUS:
        send_status(n, f->src, f->seq);
        break;
    case MSG_PARAM_GET:
        if (f->len >= 1)
            send_param(n, f, f->payload[0]);
        break;
    case MSG_PARAM_SET:
        if (f->len >= 5)
            send_ack(n, f, set_param(n, f->payload[0], rd_f32(&f->payload[1])));
        break;
    case MSG_PARAM_SAVE:
        if (is_motion(n))
            send_ack(n, f, ACK_BUSY);
        else
            send_ack(n, f, params_save(&n->p, n->flash) ? ACK_OK : ACK_FAILED);
        break;
    case MSG_HOME:
        n->keepalive_ms = n->ms;
        send_ack(n, f, is_leader(n) ? cmd_home(n) : ACK_NOT_LEADER);
        break;
    case MSG_MOVE:
        if (f->len >= 4) {
            n->keepalive_ms = n->ms;
            int32_t um = (int32_t)rd_u32(f->payload);
            int32_t target = (int32_t)((float)um * n->p.counts_per_mm / 1000.0f);
            send_ack(n, f, is_leader(n) ? cmd_move(n, target) : ACK_NOT_LEADER);
        }
        break;
    case MSG_JOG:
        if (f->len >= 1) {
            n->keepalive_ms = n->ms;
            int8_t dir = (int8_t)f->payload[0];
            send_ack(n, f, is_leader(n) ? cmd_move(n, dir > 0 ? max_counts(n) : 0)
                                        : ACK_NOT_LEADER);
        }
        break;
    case MSG_KEEPALIVE:
        n->keepalive_ms = n->ms; /* not acknowledged, sent continuously */
        break;
    case MSG_STOP:
        if (f->dst != ADDR_BROADCAST && n->state == ST_MOVE)
            traj_stop(&n->traj, mm(n, n->p.accel_mm_s2)); /* ramp down */
        else if (is_motion(n))
            abort_motion(n);
        send_ack(n, f, ACK_OK);
        break;
    case MSG_CLEAR_FAULT:
        if (n->state == ST_FAULT) {
            n->fault = F_NONE;
            n->peer.fault = F_NONE;
            set_state(n, ST_IDLE);
        }
        send_ack(n, f, ACK_OK);
        break;
    case MSG_TELEMETRY_CFG:
        if (f->len >= 1) {
            n->telem_hz = f->payload[0] > 50 ? 50 : f->payload[0];
            n->telem_to = f->src;
            n->telem_at = n->ms;
            send_ack(n, f, ACK_OK);
        }
        break;
    case MSG_ENTER_BOOTLOADER:
        if (is_motion(n)) {
            send_ack(n, f, ACK_BUSY);
        } else {
            send_ack(n, f, ACK_OK);
            n->reboot_pending = true;
            n->reboot_at = n->ms + 20; /* let the answer leave first */
        }
        break;
    default:
        send_ack(n, f, ACK_UNSUPPORTED);
        break;
    }
}

void node_init(node_t *n, const node_hal_t *hal, const flash_ops_t *flash,
               const uint8_t uid[8])
{
    memset(n, 0, sizeof *n);
    n->hal = *hal;
    n->flash = flash;
    memcpy(n->uid, uid, 8);
    params_load(&n->p, flash);
    poslog_init(&n->log, flash);
    n->i_limit = n->p.current_max_a;
}
