/*
 * Two legs with DC motor, worm gear and encoder, an RS485 bus and a host,
 * running the unmodified node code of the firmware.
 */
#include <math.h>
#include <stdio.h>
#include "fake_flash.h"
#include "node.h"

#define STEP_S          (1.0 / NODE_FAST_HZ)
#define CPM             8192.0              /* counts per mm */
#define KE              0.35                /* V per rev/s */
#define R_OHM           6.0
#define KT              (KE / 6.283185307)  /* Nm per A */
#define INERTIA         2.6e-5
#define FRICTION        0.08                /* Nm */
#define GRAVITY         0.04                /* Nm, acts downwards */
#define STOP_TOP_MM     600.0

typedef struct {
    node_t node;
    fake_flash_t flash;
    double omega;           /* rev/s */
    double height;          /* true height of the leg in mm */
    double obstacle_up;     /* cannot rise above this */
    double current;
    motor_cmd_t cmd;
    float vbus;
    int powered;
    int rebooted_to_bl;
    double enc_sign;
} leg_t;

/* ---- bus -------------------------------------------------------------- */
typedef struct { uint8_t wire[PROTO_MAX_WIRE]; size_t len; int from; } tx_t;
#define QUEUE 32
static struct {
    tx_t q[3][QUEUE];       /* per sender: leg 0, leg 1, host */
    int head[3], count[3];
    int active;             /* sender on the wire or -1 */
    double done_at;
    proto_rx_t rx[3];
    int cut;                /* bus wire broken */
} bus;

static leg_t legs[2];
static double now;
static int fails;
static double max_skew, max_current, max_home_current;
static frame_t host_inbox;
static int host_got;

#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d  %s  (t=%.2f h=%.2f/%.2f state %d/%d fault %d/%d)\n", \
    __FILE__, __LINE__, #c, now, legs[0].height, legs[1].height, legs[0].node.state, legs[1].node.state, \
    legs[0].node.fault, legs[1].node.fault); fails++; } } while (0)

static void queue_tx(int from, const frame_t *f)
{
    if (bus.count[from] == QUEUE)
        return;
    tx_t *t = &bus.q[from][(bus.head[from] + bus.count[from]++) % QUEUE];
    t->len = proto_encode(f, t->wire);
    t->from = from;
}

static void hal_send(void *ctx, const frame_t *f) { queue_tx((int)((leg_t *)ctx - legs), f); }
static void hal_reboot(void *ctx) { ((leg_t *)ctx)->rebooted_to_bl = 1; }

static void bus_step(void)
{
    if (bus.active >= 0 && now >= bus.done_at) {
        int from = bus.active;
        tx_t *t = &bus.q[from][bus.head[from]];
        for (int to = 0; to < 3; to++) {
            if (to == from || bus.cut || (to < 2 && !legs[to].powered))
                continue;
            frame_t f;
            for (size_t i = 0; i < t->len; i++) {
                if (!proto_rx_byte(&bus.rx[to], t->wire[i], &f))
                    continue;
                if (to < 2) {
                    node_on_frame(&legs[to].node, &f);
                } else if (f.dst == ADDR_HOST) {
                    host_inbox = f;
                    host_got = 1;
                }
            }
        }
        bus.head[from] = (bus.head[from] + 1) % QUEUE;
        bus.count[from]--;
        bus.active = -1;
        return; /* gap before the next sender */
    }
    if (bus.active < 0) {
        static int turn;
        for (int i = 0; i < 3; i++) {
            int s = (turn + i) % 3;
            if (bus.count[s] && (s == 2 || legs[s].powered)) {
                bus.active = s;
                bus.done_at = now + bus.q[s][bus.head[s]].len * 10.0 / PROTO_BAUD;
                turn = s + 1;
                break;
            }
        }
    }
}

/* ---- plant ------------------------------------------------------------ */
static void plant_step(leg_t *l)
{
    double duty = l->cmd.duty;
    if (!l->powered || !l->cmd.enable) {
        l->current = 0.0;
        l->omega = 0.0; /* self locking spindle */
        return;
    }
    l->current = (duty * l->vbus - KE * l->omega) / R_OHM;
    double torque = KT * l->current - GRAVITY;
    double next;
    if (fabs(l->omega) < 0.05 && fabs(torque) <= FRICTION) {
        next = 0.0;
    } else {
        double dir = fabs(l->omega) >= 0.05 ? (l->omega > 0 ? 1 : -1) : (torque > 0 ? 1 : -1);
        next = l->omega + (torque - dir * FRICTION) / INERTIA / 6.283185307 * STEP_S;
        if (l->omega != 0.0 && next * l->omega < 0.0)
            next = 0.0;
    }
    l->omega = next;
    l->height += l->omega * 4096.0 / CPM * STEP_S;
    double top = l->obstacle_up < STOP_TOP_MM ? l->obstacle_up : STOP_TOP_MM;
    if (l->height <= 0.0 && l->omega < 0.0) {
        l->height = 0.0;
        l->omega = 0.0;
    }
    if (l->height >= top && l->omega > 0.0) {
        l->height = top;
        l->omega = 0.0;
    }
}

static int keepalive_on;
static double keepalive_at;

static void step(void)
{
    static int sub;
    for (int i = 0; i < 2; i++) {
        leg_t *l = &legs[i];
        if (!l->powered)
            continue;
        float shunt = 0.0f;
        if (l->cmd.enable && l->current * l->cmd.duty > 0.0)
            shunt = (float)(fabs(l->current * l->cmd.duty)); /* RC average, 1 V/A */
        l->cmd = node_fast(&l->node, shunt, l->vbus);
        if (sub % (NODE_FAST_HZ / NODE_TICK_HZ) == 0) {
            node_inputs_t in = { 0, true, l->vbus, 30.0f };
            double counts = l->enc_sign * l->height * CPM + 1234 + 777 * i;
            in.enc_raw = (uint16_t)((int64_t)floor(counts) & 0xFFF);
            node_tick(&l->node, &in);
        }
        if (fabs(l->current) > max_current)
            max_current = fabs(l->current);
        if (l->node.state == ST_HOME_DOWN && fabs(l->current) > max_home_current)
            max_home_current = fabs(l->current);
        plant_step(l);
    }
    sub++;
    if (keepalive_on && now >= keepalive_at) {
        keepalive_at = now + 0.1;
        frame_t f = { .dst = ADDR_LEADER, .src = ADDR_HOST, .type = MSG_KEEPALIVE };
        queue_tx(2, &f);
    }
    bus_step();
    double skew = fabs(legs[0].height - legs[1].height);
    if (skew > max_skew)
        max_skew = skew;
    now += STEP_S;
}

static void run(double seconds)
{
    for (double end = now + seconds; now < end;)
        step();
}

/* Returns the ACK code, or -1 without an answer. */
static int command(uint8_t dst, uint8_t type, const void *payload, uint16_t len)
{
    static uint8_t seq;
    for (int attempt = 0; attempt < 5; attempt++) {
        frame_t f = { .dst = dst, .src = ADDR_HOST, .type = type, .seq = ++seq };
        pl_bytes(&f, payload, len);
        host_got = 0;
        queue_tx(2, &f);
        for (double end = now + 0.1; now < end;) {
            step();
            if (host_got && host_inbox.seq == seq && host_inbox.type == MSG_ACK)
                return host_inbox.payload[1];
        }
    }
    return -1;
}

static int move_to(double millimetres)
{
    int32_t um = (int32_t)(millimetres * 1000);
    return command(ADDR_LEADER, MSG_MOVE, &um, 4);
}

static void wait_idle(double limit)
{
    double end = now + limit;
    run(0.3);
    while (now < end && !((legs[0].node.state == ST_IDLE || legs[0].node.state == ST_FAULT) &&
                          (legs[1].node.state == ST_IDLE || legs[1].node.state == ST_FAULT)))
        step();
    run(0.5); /* let the position get stored */
}

static void power_on(int i)
{
    leg_t *l = &legs[i];
    uint8_t uid[8] = { (uint8_t)(i + 1), 9, 9, 9, 9, 9, 9, 9 };
    node_hal_t hal = { hal_send, hal_reboot, l };
    node_init(&l->node, &hal, &l->flash.ops, uid);
    l->powered = 1;
    l->cmd.enable = false;
    l->omega = 0;
}

static void power_cycle(void)
{
    legs[0].powered = legs[1].powered = 0;
    memset(bus.count, 0, sizeof bus.count);
    bus.active = -1;
    run(0.2);
    for (int i = 0; i < 2; i++) {
        legs[i].vbus = 24.0f;
        power_on(i);
    }
    run(0.5);
}

/* Fresh desk, both legs at slightly different heights, homed. */
static void setup(int homed)
{
    memset(&bus, 0, sizeof bus);
    bus.active = -1;
    keepalive_on = 0;
    for (int i = 0; i < 2; i++) {
        free(legs[i].flash.mem);
        memset(&legs[i], 0, sizeof legs[i]);
        fake_flash_init(&legs[i].flash);
        legs[i].height = 12.0 + 3.0 * i;
        legs[i].obstacle_up = 1e9;
        legs[i].vbus = 24.0f;
        legs[i].enc_sign = 1.0;
        params_t p;
        params_defaults(&p);
        p.node_addr = (float)(i + 1);
        params_save(&p, &legs[i].flash.ops);
        power_on(i);
    }
    run(0.5);
    if (homed) {
        keepalive_on = 1;
        CHECK(command(ADDR_LEADER, MSG_HOME, NULL, 0) == ACK_OK);
        wait_idle(30);
        CHECK(legs[0].node.homed && legs[1].node.homed);
        CHECK(legs[0].node.state == ST_IDLE && legs[1].node.state == ST_IDLE);
    }
    max_skew = fabs(legs[0].height - legs[1].height);
    max_current = 0;
}

static double pos_mm(int i) { return node_pos(&legs[i].node) / CPM; }

int main(void)
{
    printf("homing\n");
    setup(0);
    CHECK(move_to(100) == ACK_NOT_HOMED);
    keepalive_on = 1;
    CHECK(command(ADDR_FOLLOWER, MSG_HOME, NULL, 0) == ACK_NOT_LEADER);
    CHECK(command(ADDR_LEADER, MSG_HOME, NULL, 0) == ACK_OK);
    wait_idle(30);
    for (int i = 0; i < 2; i++) {
        CHECK(legs[i].node.homed && legs[i].node.fault == F_NONE);
        CHECK(fabs(legs[i].height - 3.0) < 0.5);    /* backed off from the stop */
        CHECK(fabs(pos_mm(i)) < 0.4);
    }
    CHECK(max_home_current < 1.7);                  /* reduced homing current */
    printf("  peak current towards the stop %.2f A\n", max_home_current);

    printf("synchronous move up and down\n");
    setup(1);
    CHECK(move_to(100) == ACK_OK);
    wait_idle(30);
    CHECK(legs[0].node.state == ST_IDLE && legs[0].node.fault == F_NONE);
    CHECK(fabs(pos_mm(0) - 100) < 0.5 && fabs(pos_mm(1) - 100) < 0.5);
    CHECK(max_skew < 1.0);
    printf("  skew %.2f mm, peak current %.2f A\n", max_skew, max_current);
    CHECK(max_current < 3.2);
    CHECK(move_to(20) == ACK_OK);
    wait_idle(30);
    CHECK(fabs(pos_mm(0) - 20) < 0.5 && fabs(pos_mm(1) - 20) < 0.5 && max_skew < 1.0);
    CHECK(move_to(20.5) == ACK_OK);                 /* very short move */
    wait_idle(10);
    CHECK(legs[0].node.fault == F_NONE && fabs(pos_mm(0) - 20.5) < 0.5);
    CHECK(move_to(501) == ACK_RANGE);

    printf("position survives a power cycle\n");
    double h0 = pos_mm(0), h1 = pos_mm(1);
    keepalive_on = 0;
    power_cycle();
    CHECK(legs[0].node.homed && legs[1].node.homed);
    CHECK(fabs(pos_mm(0) - h0) < 0.01 && fabs(pos_mm(1) - h1) < 0.01);

    printf("power cut while moving forces new homing\n");
    keepalive_on = 1;
    CHECK(move_to(150) == ACK_OK);
    run(3);
    keepalive_on = 0;
    power_cycle();
    CHECK(!legs[0].node.homed && !legs[1].node.homed);

    printf("undervoltage while moving keeps the position\n");
    setup(1);
    CHECK(move_to(200) == ACK_OK);
    run(4);
    legs[0].vbus = legs[1].vbus = 15.0f;
    run(0.1);
    CHECK(legs[0].node.state == ST_FAULT && legs[1].node.state == ST_FAULT);
    h0 = pos_mm(0);
    h1 = pos_mm(1);
    keepalive_on = 0;
    power_cycle();
    CHECK(legs[0].node.homed && legs[1].node.homed);
    CHECK(fabs(pos_mm(0) - h0) < 0.1 && fabs(pos_mm(1) - h1) < 0.1);

    printf("jog, keepalive timeout and stop\n");
    setup(1);
    int8_t up = 1;
    CHECK(command(ADDR_LEADER, MSG_JOG, &up, 1) == ACK_OK);
    run(3);
    CHECK(legs[0].height > 15 && legs[0].node.state == ST_MOVE);
    keepalive_on = 0;
    run(1.5);
    CHECK(legs[0].node.state == ST_IDLE && legs[1].node.state == ST_IDLE);
    CHECK(legs[0].node.fault == F_NONE && max_skew < 1.0);
    keepalive_on = 1;
    CHECK(command(ADDR_LEADER, MSG_JOG, &up, 1) == ACK_OK);
    run(2);
    CHECK(command(ADDR_LEADER, MSG_STOP, NULL, 0) == ACK_OK);
    wait_idle(3);
    CHECK(legs[0].node.state == ST_IDLE && legs[1].node.state == ST_IDLE);
    CHECK(legs[0].node.fault == F_NONE && legs[1].node.fault == F_NONE);
    CHECK(move_to(100) == ACK_OK);
    run(2);
    frame_t all = { .dst = ADDR_BROADCAST, .src = ADDR_HOST, .type = MSG_STOP };
    queue_tx(2, &all);
    run(0.05);
    CHECK(!legs[0].node.drive && !legs[1].node.drive);

    for (int leg = 1; leg >= 0; leg--) {
        printf("obstacle on the %s leg\n", leg ? "following" : "leading");
        setup(1);
        legs[leg].obstacle_up = 60;
        CHECK(move_to(200) == ACK_OK);
        wait_idle(30);
        CHECK(legs[0].node.state == ST_FAULT && legs[0].node.fault == F_COLLISION);
        CHECK(!legs[0].node.drive && !legs[1].node.drive);
        CHECK(legs[leg].height < 60 - 10);          /* backed off */
        CHECK(max_skew < 5.0);
        printf("  stopped at %.1f / %.1f mm, skew %.2f mm, leader fault %d\n",
               legs[0].height, legs[1].height, max_skew, legs[0].node.fault);
        CHECK(move_to(100) == ACK_FAULT);
        legs[leg].obstacle_up = 1e9;
        command(ADDR_FOLLOWER, MSG_CLEAR_FAULT, NULL, 0);
        command(ADDR_LEADER, MSG_CLEAR_FAULT, NULL, 0);
        run(0.5);
        CHECK(move_to(100) == ACK_OK);
        wait_idle(30);
        CHECK(fabs(pos_mm(0) - 100) < 0.5 && fabs(pos_mm(1) - 100) < 0.5);
    }

    printf("bus cable breaks while moving\n");
    setup(1);
    CHECK(move_to(200) == ACK_OK);
    run(3);
    bus.cut = 1;
    run(0.25);
    CHECK(!legs[0].node.drive && !legs[1].node.drive);
    CHECK(legs[0].node.fault == F_PEER_LOST && legs[1].node.fault == F_PEER_LOST);

    printf("wrong encoder direction is caught\n");
    setup(0);
    legs[0].enc_sign = -1.0;
    legs[1].enc_sign = -1.0;
    keepalive_on = 1;
    double start = legs[0].height;
    command(ADDR_LEADER, MSG_HOME, NULL, 0);
    wait_idle(30);
    CHECK(!legs[0].node.homed);
    CHECK(legs[0].node.fault != F_NONE);
    CHECK(fabs(legs[0].height - start) < 30);
    printf("  fault %d after %.1f mm\n", legs[0].node.fault, fabs(legs[0].height - start));

    printf("bootloader request\n");
    setup(1);
    CHECK(command(ADDR_LEADER, MSG_ENTER_BOOTLOADER, NULL, 0) == ACK_OK);
    run(0.1);
    CHECK(legs[0].rebooted_to_bl && !legs[1].rebooted_to_bl);

    printf("simulation: %s (%d failed checks)\n", fails ? "FAILED" : "ok", fails);
    return fails != 0;
}
