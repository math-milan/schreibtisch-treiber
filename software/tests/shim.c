/* Shared library for test_desk.py: the C codec and the real bootloader logic. */
#include "fake_flash.h"
#include "node.h"
#include "proto.h"
#include "update.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

static fake_flash_t flash;
static update_t upd;
static proto_rx_t rx;

API size_t shim_encode(uint8_t dst, uint8_t src, uint8_t type, uint8_t seq,
                       const uint8_t *payload, uint16_t len, uint8_t *wire)
{
    frame_t f = { .dst = dst, .src = src, .type = type, .seq = seq };
    pl_bytes(&f, payload, len);
    return proto_encode(&f, wire);
}

API void shim_board(void)
{
    static const uint8_t uid[8] = { 0xE6, 1, 2, 3, 4, 5, 6, 7 };
    fake_flash_init(&flash);
    upd = (update_t){ .flash = &flash.ops, .addr = 1 };
    memcpy(upd.uid, uid, 8);
}

/* Bytes from the host; returns the number of reply bytes written to out. */
API size_t shim_feed(const uint8_t *data, size_t n, uint8_t *out)
{
    size_t w = 0;
    frame_t f, r;
    for (size_t i = 0; i < n; i++)
        if (proto_rx_byte(&rx, data[i], &f) && update_on_frame(&upd, &f, &r))
            w += proto_encode(&r, out + w);
    return w;
}

API const uint8_t *shim_app(void) { return flash.mem + FL_APP_OFFSET; }
API int shim_app_valid(void) { return update_app_valid(&flash.ops); }

/* ---- one application board (dual = 0) with a very simple motor ------- */
static node_t node;
static fake_flash_t nflash;
static uint8_t out_buf[8192];
static size_t out_len;
static double turns = 8.0;              /* encoder position, end stop at 0 */
static motor_cmd_t cmd;

static void nsend(void *ctx, const frame_t *f)
{
    (void)ctx;
    if (out_len + PROTO_MAX_WIRE <= sizeof out_buf)
        out_len += proto_encode(f, out_buf + out_len);
}

static void nreboot(void *ctx) { (void)ctx; }

API void shim_node(void)
{
    static const uint8_t uid[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    static const node_hal_t hal = { nsend, nreboot, NULL };
    params_t p;
    fake_flash_init(&nflash);
    params_defaults(&p);
    p.dual = 0;
    params_save(&p, &nflash.ops);
    node_init(&node, &hal, &nflash.ops, uid);
}

/* Run `ms` milliseconds, then handle the bytes from the host. */
API size_t shim_node_run(const uint8_t *data, size_t n, unsigned ms, uint8_t *out)
{
    static proto_rx_t nrx;
    frame_t f;
    while (ms--) {
        double speed = 0.0;
        for (int i = 0; i < 4; i++) {
            cmd = node_fast(&node, 0.05f, 24.0f);
            speed = cmd.enable ? cmd.duty * 24.0 / 0.35 : 0.0; /* rev/s */
            turns += speed / NODE_FAST_HZ;
            if (turns < 0.0)
                turns = 0.0;
        }
        node_inputs_t in = { (uint16_t)((long)(turns * 4096.0) & 0xFFF), true, 24.0f, 30.0f };
        node_tick(&node, &in);
    }
    for (size_t i = 0; i < n; i++)
        if (proto_rx_byte(&nrx, data[i], &f))
            node_on_frame(&node, &f);
    size_t len = out_len;
    memcpy(out, out_buf, len);
    out_len = 0;
    return len;
}
