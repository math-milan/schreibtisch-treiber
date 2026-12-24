#include "proto.h"

#include <string.h>

uint16_t crc16_ccitt(const void *data, size_t len)
{
    const uint8_t *p = data;
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

uint32_t crc32_ieee(uint32_t crc, const void *data, size_t len)
{
    const uint8_t *p = data;
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t code_at = 0, w = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (in[i] != 0) {
            out[w++] = in[i];
            code++;
        }
        if (in[i] == 0 || code == 0xFF) {
            out[code_at] = code;
            code_at = w++;
            code = 1;
        }
    }
    out[code_at] = code;
    return w;
}

/* In-place decode; returns decoded length or 0 on a malformed block. */
static size_t cobs_decode(uint8_t *buf, size_t len)
{
    size_t r = 0, w = 0;
    while (r < len) {
        uint8_t code = buf[r++];
        if (code == 0 || r + code - 1 > len)
            return 0;
        for (uint8_t i = 1; i < code; i++)
            buf[w++] = buf[r++];
        if (code != 0xFF && r < len)
            buf[w++] = 0;
    }
    return w;
}

size_t proto_encode(const frame_t *f, uint8_t *wire)
{
    uint8_t raw[PROTO_MAX_RAW];
    size_t n = 0;
    raw[n++] = f->dst;
    raw[n++] = f->src;
    raw[n++] = f->type;
    raw[n++] = f->seq;
    memcpy(&raw[n], f->payload, f->len);
    n += f->len;
    uint16_t crc = crc16_ccitt(raw, n);
    raw[n++] = (uint8_t)crc;
    raw[n++] = (uint8_t)(crc >> 8);

    wire[0] = 0; /* resynchronises receivers after noise or a collision */
    size_t w = 1 + cobs_encode(raw, n, &wire[1]);
    wire[w++] = 0;
    return w;
}

bool proto_rx_byte(proto_rx_t *rx, uint8_t byte, frame_t *out)
{
    if (byte != 0) {
        if (rx->n < sizeof rx->buf)
            rx->buf[rx->n++] = byte;
        else
            rx->overflow = true;
        return false;
    }
    size_t len = rx->overflow ? 0 : cobs_decode(rx->buf, rx->n);
    rx->n = 0;
    rx->overflow = false;
    if (len < 6 || len > PROTO_MAX_RAW)
        return false;
    if (crc16_ccitt(rx->buf, len - 2) != rd_u16(&rx->buf[len - 2]))
        return false;
    out->dst = rx->buf[0];
    out->src = rx->buf[1];
    out->type = rx->buf[2];
    out->seq = rx->buf[3];
    out->len = (uint16_t)(len - 6);
    memcpy(out->payload, &rx->buf[4], out->len);
    return true;
}

void pl_bytes(frame_t *f, const void *p, size_t n)
{
    if (f->len + n > PROTO_MAX_PAYLOAD)
        return;
    memcpy(&f->payload[f->len], p, n);
    f->len = (uint16_t)(f->len + n);
}

void pl_u8(frame_t *f, uint8_t v) { pl_bytes(f, &v, 1); }

void pl_u16(frame_t *f, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    pl_bytes(f, b, 2);
}

void pl_u32(frame_t *f, uint32_t v)
{
    pl_u16(f, (uint16_t)v);
    pl_u16(f, (uint16_t)(v >> 16));
}

void pl_f32(frame_t *f, float v)
{
    uint32_t u;
    memcpy(&u, &v, 4);
    pl_u32(f, u);
}

uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

uint32_t rd_u32(const uint8_t *p) { return rd_u16(p) | ((uint32_t)rd_u16(p + 2) << 16); }

float rd_f32(const uint8_t *p)
{
    uint32_t u = rd_u32(p);
    float v;
    memcpy(&v, &u, 4);
    return v;
}
