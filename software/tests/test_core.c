/* Unit tests of the hardware independent code. */
#include <math.h>
#include <stdio.h>
#include "control.h"
#include "fake_flash.h"
#include "params.h"
#include "poslog.h"
#include "proto.h"
#include "update.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void test_frames(void)
{
    static const uint16_t lengths[] = { 0, 1, 5, 248, 249, 250, 251, 252, 268, PROTO_MAX_PAYLOAD };
    proto_rx_t rx = { 0 };
    for (unsigned k = 0; k < sizeof lengths / sizeof *lengths; k++) {
        for (int pattern = 0; pattern < 3; pattern++) {
            frame_t a = { .dst = 1, .src = 0, .type = 7, .seq = (uint8_t)k }, b;
            a.len = lengths[k];
            for (unsigned i = 0; i < a.len; i++)
                a.payload[i] = (uint8_t)(pattern == 0 ? 0 : pattern == 1 ? 0xAA : i * 7);
            uint8_t wire[PROTO_MAX_WIRE];
            size_t n = proto_encode(&a, wire);
            CHECK(n <= PROTO_MAX_WIRE);
            int got = 0;
            for (size_t i = 0; i < n; i++)
                got += proto_rx_byte(&rx, wire[i], &b);
            CHECK(got == 1);
            CHECK(b.len == a.len && b.type == a.type && !memcmp(a.payload, b.payload, a.len));
            /* a flipped bit must be rejected */
            wire[n / 2] ^= 0x10;
            got = 0;
            for (size_t i = 0; i < n; i++)
                got += proto_rx_byte(&rx, wire[i], &b);
            CHECK(got == 0);
        }
    }
    CHECK(crc16_ccitt("123456789", 9) == 0x29B1);
    CHECK(crc32_ieee(0, "123456789", 9) == 0xCBF43926u);
}

static void test_encoder_and_profile(void)
{
    encoder_t e = { 0 };
    encoder_update(&e, 4000, false, 0.001f);
    int32_t want = 0;
    for (int i = 1; i <= 1000; i++) { /* 250 turns forwards in uneven steps */
        want += 1024;
        encoder_update(&e, (uint16_t)((4000 + want) & 0xFFF), false, 0.001f);
    }
    CHECK(e.counts == want);
    CHECK(encoder_diff(5, 4090) == 11 && encoder_diff(4090, 5) == -11);

    traj_t t;
    traj_reset(&t, 5000000.0);
    t.target = 5000000.0 - 81920.0;
    float vmax = 0, last = 0, amax = 0;
    int ms = 0;
    while (!traj_done(&t) && ms < 20000) {
        traj_step(&t, 81920.0f, 163840.0f, 0.001f, 1.0f);
        if (fabsf(t.vel) > vmax)
            vmax = fabsf(t.vel);
        if (!traj_done(&t) && fabsf(t.vel - last) > amax)
            amax = fabsf(t.vel - last);
        last = t.vel;
        CHECK(t.pos >= t.target - 1.0);
        ms++;
    }
    CHECK(traj_done(&t) && ms < 3000);
    CHECK(vmax <= 81920.0f * 1.001f && amax <= 164.0f * 1.01f);
}

static void test_current_reconstruction(void)
{
    params_t p;
    curctrl_t c = { 0 };
    params_defaults(&p);
    c.duty = 0.25f;
    curctrl_step(&c, &p, 2.0f, 3.0f, 0.5f, 24.0f, 0.0f, 0.00025f);
    CHECK(fabsf(c.i_meas - 2.0f) < 1e-3f); /* 0.5 V average at 25 % duty = 2 A */
    /* never more than the model limit, even with a huge set point */
    for (int i = 0; i < 4000; i++)
        curctrl_step(&c, &p, 50.0f, 1.0f, 0.0f, 24.0f, 0.0f, 0.00025f);
    CHECK(c.duty <= p.motor_r_ohm * 1.0f / 24.0f + 1e-3f);
    /* measured overcurrent pulls the duty down */
    float before = c.duty;
    curctrl_step(&c, &p, 1.0f, 1.0f, 2.0f * before, 24.0f, 0.0f, 0.00025f);
    CHECK(c.duty < before);
}

static void test_params(void)
{
    fake_flash_t f;
    fake_flash_init(&f);
    params_t p, q;
    params_load(&p, &f.ops);
    CHECK(p.node_addr == 1 && p.current_max_a == 3.0f);
    CHECK(!params_set(&p, 0, 3.0f));
    CHECK(!params_set(&p, 0, NAN));
    p.vmax_mm_s = 22;
    CHECK(params_save(&p, &f.ops));
    p.vmax_mm_s = 33;
    CHECK(params_save(&p, &f.ops));
    params_load(&q, &f.ops);
    CHECK(q.vmax_mm_s == 33);
    p.vmax_mm_s = 44; /* power lost during the next save: previous value stays */
    f.cut_after = 20;
    params_save(&p, &f.ops);
    f.cut_after = -1;
    params_load(&q, &f.ops);
    CHECK(q.vmax_mm_s == 33);
    for (unsigned i = 0; i < PARAM_COUNT; i++)
        CHECK(strlen(params_name(i)) <= 15);
}

static void test_poslog(void)
{
    fake_flash_t f;
    fake_flash_init(&f);
    poslog_t log, again;
    poslog_init(&log, &f.ops);
    CHECK(!log.have_last);
    for (int i = 0; i < 5000; i++) { /* several times around the ring */
        CHECK(poslog_append(&log, POSLOG_HOMED, i, (uint16_t)(i & 0xFFF)));
        poslog_maintain(&log);
        if (i % 97 == 0) {
            poslog_init(&again, &f.ops);
            CHECK(again.have_last && again.last.pos == i);
        }
    }
    CHECK(f.erases < 40);
    /* torn write: the record before it survives, later writes still work */
    for (int cut = 1; cut < 16; cut += 3) {
        int32_t good = 100000 + cut;
        CHECK(poslog_append(&log, POSLOG_HOMED, good, 1));
        f.cut_after = cut;
        poslog_append(&log, POSLOG_HOMED | POSLOG_MOVING, -1, 2);
        f.cut_after = -1;
        poslog_init(&log, &f.ops);
        CHECK(log.have_last && log.last.pos == good);
    }
    CHECK(poslog_append(&log, POSLOG_HOMED, 4242, 3));
    poslog_init(&again, &f.ops);
    CHECK(again.last.pos == 4242);
}

static bool bl(update_t *u, uint8_t type, const void *data, uint16_t len, uint8_t *code)
{
    frame_t f = { .dst = ADDR_BROADCAST, .src = ADDR_HOST, .type = type }, r;
    pl_bytes(&f, u->uid, 8);
    pl_bytes(&f, data, len);
    if (!update_on_frame(u, &f, &r))
        return false;
    *code = r.payload[1];
    return true;
}

static void test_update(void)
{
    fake_flash_t f;
    fake_flash_init(&f);
    update_t u = { .flash = &f.ops, .uid = { 1, 2, 3, 4, 5, 6, 7, 8 }, .addr = 1 };
    static uint8_t image[10000];
    for (unsigned i = 0; i < sizeof image; i++)
        image[i] = (uint8_t)(i * 13);
    uint32_t sp = 0x20040000u, pc = FL_XIP_BASE + FL_APP_VECTORS + 0x201u;
    memcpy(image + 0x100, &sp, 4);
    memcpy(image + 0x104, &pc, 4);

    CHECK(!update_app_valid(&f.ops)); /* empty flash */
    uint32_t size = sizeof image, crc = crc32_ieee(0, image, size);
    uint8_t code = 99, pkt[260];
    CHECK(bl(&u, MSG_BL_ERASE, &size, 4, &code) && code == ACK_OK);
    CHECK(!update_app_valid(&f.ops));
    for (uint32_t off = 0; off < size; off += 256) {
        uint32_t n = size - off < 256 ? size - off : 256;
        memcpy(pkt, &off, 4);
        memcpy(pkt + 4, image + off, n);
        CHECK(bl(&u, MSG_BL_WRITE, pkt, (uint16_t)(n + 4), &code) && code == ACK_OK);
        if (off == 4096) {
            CHECK(!update_app_valid(&f.ops)); /* interrupted: must not boot */
            CHECK(bl(&u, MSG_BL_WRITE, pkt, (uint16_t)(n + 4), &code) && code == ACK_OK);
        }
    }
    uint32_t v[3] = { size, crc ^ 1, 7 };
    CHECK(bl(&u, MSG_BL_VERIFY, v, 12, &code) && code == ACK_FAILED);
    CHECK(!update_app_valid(&f.ops));
    v[1] = crc;
    CHECK(bl(&u, MSG_BL_VERIFY, v, 12, &code) && code == ACK_OK);
    CHECK(update_app_valid(&f.ops));
    f.mem[FL_APP_OFFSET + 5000] ^= 1;
    CHECK(!update_app_valid(&f.ops)); /* corrupted image */

    /* outside the application area nothing may be written */
    uint32_t big = FL_APP_MAX_SIZE + 1;
    CHECK(bl(&u, MSG_BL_ERASE, &big, 4, &code) && code == ACK_RANGE);
    size = 512;
    CHECK(bl(&u, MSG_BL_ERASE, &size, 4, &code) && code == ACK_OK);
    uint32_t off = 0xFFFFFF00u;
    memcpy(pkt, &off, 4);
    CHECK(bl(&u, MSG_BL_WRITE, pkt, 260, &code) && code == ACK_RANGE);
    u.uid[0] ^= 1;
    frame_t other = { .dst = ADDR_BROADCAST, .src = ADDR_HOST, .type = MSG_BL_ERASE }, r;
    pl_bytes(&other, "\0\0\0\0\0\0\0\0", 8);
    pl_u32(&other, 100);
    CHECK(!update_on_frame(&u, &other, &r)); /* meant for another board */
}

int main(void)
{
    test_frames();
    test_encoder_and_profile();
    test_current_reconstruction();
    test_params();
    test_poslog();
    test_update();
    printf("unit tests: %s (%d failed checks)\n", fails ? "FAILED" : "ok", fails);
    return fails != 0;
}
