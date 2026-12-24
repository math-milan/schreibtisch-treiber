#include "update.h"

#include <stddef.h>
#include <string.h>

#define HDR_MAGIC       0x41505031u
#define HDR_WRITING     0xFFFFFFFFu /* becomes HDR_COMPLETE after verify */
#define HDR_COMPLETE    0x600D600Du

typedef struct {
    uint32_t magic, state, size, crc, version;
} app_header_t;

static void read_header(const flash_ops_t *fl, app_header_t *h)
{
    fl->read(fl->ctx, FL_APP_HDR_OFFSET, h, sizeof *h);
}

static uint32_t flash_crc(const flash_ops_t *fl, uint32_t offset, uint32_t size)
{
    uint8_t buf[FL_PAGE];
    uint32_t crc = 0;
    while (size) {
        uint32_t n = size < sizeof buf ? size : (uint32_t)sizeof buf;
        fl->read(fl->ctx, offset, buf, n);
        crc = crc32_ieee(crc, buf, n);
        offset += n;
        size -= n;
    }
    return crc;
}

static bool vectors_plausible(const flash_ops_t *fl)
{
    uint32_t v[2];
    fl->read(fl->ctx, FL_APP_VECTORS, v, sizeof v);
    uint32_t lo = FL_XIP_BASE + FL_APP_VECTORS;
    uint32_t hi = FL_XIP_BASE + FL_APP_OFFSET + FL_APP_MAX_SIZE;
    return v[0] > 0x20000000u && v[0] <= 0x20042000u && (v[1] & 1u) && v[1] > lo && v[1] < hi;
}

bool update_app_valid(const flash_ops_t *fl)
{
    app_header_t h;
    read_header(fl, &h);
    if (!vectors_plausible(fl))
        return false;
    /* erased header: flashed over SWD, nothing to check against */
    if (h.magic == 0xFFFFFFFFu)
        return true;
    return h.magic == HDR_MAGIC && h.state == HDR_COMPLETE && h.size <= FL_APP_MAX_SIZE &&
           flash_crc(fl, FL_APP_OFFSET, h.size) == h.crc;
}

static void write_header(const flash_ops_t *fl, const app_header_t *h)
{
    fl->erase(fl->ctx, FL_APP_HDR_OFFSET);
    fl->program(fl->ctx, FL_APP_HDR_OFFSET, h, sizeof *h);
}

static uint8_t do_erase(update_t *u, uint32_t size)
{
    if (size == 0 || size > FL_APP_MAX_SIZE)
        return ACK_RANGE;
    /* first mark the application as incomplete */
    app_header_t h = { HDR_MAGIC, HDR_WRITING, size, 0, 0 };
    write_header(u->flash, &h);
    for (uint32_t off = 0; off < size; off += FL_SECTOR)
        u->flash->erase(u->flash->ctx, FL_APP_OFFSET + off);
    return ACK_OK;
}

static uint8_t do_write(update_t *u, uint32_t offset, const uint8_t *data, uint32_t len)
{
    app_header_t h;
    uint8_t check[FL_PAGE];
    read_header(u->flash, &h);
    if (h.magic != HDR_MAGIC || h.state != HDR_WRITING)
        return ACK_FAILED;
    if (len == 0 || len > FL_PAGE || offset > h.size || len > h.size - offset)
        return ACK_RANGE;
    u->flash->program(u->flash->ctx, FL_APP_OFFSET + offset, data, len);
    u->flash->read(u->flash->ctx, FL_APP_OFFSET + offset, check, len);
    return memcmp(check, data, len) == 0 ? ACK_OK : ACK_FAILED;
}

static uint8_t do_verify(update_t *u, uint32_t size, uint32_t crc, uint32_t version)
{
    if (size == 0 || size > FL_APP_MAX_SIZE)
        return ACK_RANGE;
    if (flash_crc(u->flash, FL_APP_OFFSET, size) != crc)
        return ACK_FAILED;
    app_header_t h = { HDR_MAGIC, HDR_COMPLETE, size, crc, version };
    write_header(u->flash, &h);
    return update_app_valid(u->flash) ? ACK_OK : ACK_FAILED;
}

static void reply_init(const update_t *u, const frame_t *f, frame_t *r, uint8_t type)
{
    r->dst = f->src;
    r->src = u->addr;
    r->type = type;
    r->seq = f->seq;
    r->len = 0;
}

static bool ack(const update_t *u, const frame_t *f, frame_t *r, uint8_t code)
{
    reply_init(u, f, r, MSG_ACK);
    pl_u8(r, f->type);
    pl_u8(r, code);
    return true;
}

bool update_on_frame(update_t *u, const frame_t *f, frame_t *r)
{
    if (f->src != ADDR_HOST || (f->dst != u->addr && f->dst != ADDR_BROADCAST))
        return false;

    if (f->type == MSG_DISCOVER) {
        reply_init(u, f, r, MSG_DISCOVER_RSP);
        pl_bytes(r, u->uid, 8);
        pl_u8(r, u->addr);
        pl_u8(r, 1); /* bootloader */
        pl_u32(r, BL_VERSION);
        return true;
    }
    if (f->type < MSG_BL_INFO || f->type > MSG_BL_BOOT)
        return false;
    /* every bootloader command names the board by its unique id */
    if (f->len < 8 || memcmp(f->payload, u->uid, 8) != 0) {
        if (f->type == MSG_BL_INFO && f->len == 0)
            u->touched = true; /* "stay in the bootloader", any board */
        return false;
    }
    u->touched = true;
    const uint8_t *p = f->payload + 8;
    uint16_t n = (uint16_t)(f->len - 8);

    switch (f->type) {
    case MSG_BL_INFO: {
        app_header_t h;
        read_header(u->flash, &h);
        reply_init(u, f, r, MSG_BL_INFO_RSP);
        pl_bytes(r, u->uid, 8);
        pl_u32(r, BL_VERSION);
        pl_u8(r, update_app_valid(u->flash));
        pl_u32(r, h.magic == HDR_MAGIC ? h.version : 0);
        pl_u32(r, FL_APP_MAX_SIZE);
        return true;
    }
    case MSG_BL_ERASE:
        return ack(u, f, r, n >= 4 ? do_erase(u, rd_u32(p)) : ACK_RANGE);
    case MSG_BL_WRITE:
        return ack(u, f, r, n > 4 ? do_write(u, rd_u32(p), p + 4, n - 4u) : ACK_RANGE);
    case MSG_BL_VERIFY:
        return ack(u, f, r, n >= 12 ? do_verify(u, rd_u32(p), rd_u32(p + 4), rd_u32(p + 8))
                                    : ACK_RANGE);
    default: /* MSG_BL_BOOT */
        if (!update_app_valid(u->flash))
            return ack(u, f, r, ACK_FAILED);
        u->boot_requested = true;
        return ack(u, f, r, ACK_OK);
    }
}
