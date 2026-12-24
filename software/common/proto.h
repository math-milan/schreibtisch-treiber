/* RS485 protocol: CRC, COBS framing and payload packing. See PROTOCOL.md. */
#ifndef PROTO_H
#define PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_BAUD          460800u

#define ADDR_HOST           0u
#define ADDR_LEADER         1u
#define ADDR_FOLLOWER       2u
#define ADDR_HANDSET        3u
#define ADDR_BROADCAST      0xFFu

#define PROTO_MAX_PAYLOAD   272u
#define PROTO_MAX_RAW       (4u + PROTO_MAX_PAYLOAD + 2u)
/* COBS overhead + leading and trailing delimiter */
#define PROTO_MAX_WIRE      (PROTO_MAX_RAW + PROTO_MAX_RAW / 254u + 4u)

enum msg_type {
    MSG_PING = 0x01,
    MSG_DISCOVER = 0x02,
    MSG_SET_ADDR = 0x03,
    MSG_GET_STATUS = 0x04,
    MSG_PARAM_GET = 0x05,
    MSG_PARAM_SET = 0x06,
    MSG_PARAM_SAVE = 0x07,
    MSG_HOME = 0x10,
    MSG_MOVE = 0x11,
    MSG_JOG = 0x12,
    MSG_STOP = 0x13,
    MSG_KEEPALIVE = 0x14,
    MSG_CLEAR_FAULT = 0x15,
    MSG_TELEMETRY_CFG = 0x20,
    MSG_ENTER_BOOTLOADER = 0x30,
    MSG_SYNC = 0x40,
    MSG_SYNC_RSP = 0x41,
    MSG_BL_INFO = 0x50,
    MSG_BL_ERASE = 0x51,
    MSG_BL_WRITE = 0x52,
    MSG_BL_VERIFY = 0x53,
    MSG_BL_BOOT = 0x54,
    MSG_DISCOVER_RSP = 0x82,
    MSG_STATUS = 0x84,
    MSG_PARAM = 0x85,
    MSG_TELEMETRY = 0xA0,
    MSG_BL_INFO_RSP = 0xD0,
    MSG_ACK = 0x7F,
};

enum ack_code {
    ACK_OK = 0,
    ACK_BUSY = 1,
    ACK_NOT_HOMED = 2,
    ACK_FAULT = 3,
    ACK_RANGE = 4,
    ACK_UNSUPPORTED = 5,
    ACK_NOT_LEADER = 6,
    ACK_NO_PEER = 7,
    ACK_FAILED = 8,
};

typedef struct {
    uint8_t dst, src, type, seq;
    uint16_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} frame_t;

typedef struct {
    uint8_t buf[PROTO_MAX_WIRE];
    size_t n;
    bool overflow;
} proto_rx_t;

uint16_t crc16_ccitt(const void *data, size_t len);
uint32_t crc32_ieee(uint32_t crc, const void *data, size_t len); /* start with 0 */

/* Returns the number of bytes written to wire (>= PROTO_MAX_WIRE bytes). */
size_t proto_encode(const frame_t *f, uint8_t *wire);
/* Feed one received byte; true when *out holds a frame with valid CRC. */
bool proto_rx_byte(proto_rx_t *rx, uint8_t byte, frame_t *out);

/* Little-endian payload helpers. */
void pl_u8(frame_t *f, uint8_t v);
void pl_u16(frame_t *f, uint16_t v);
void pl_u32(frame_t *f, uint32_t v);
void pl_f32(frame_t *f, float v);
void pl_bytes(frame_t *f, const void *p, size_t n);
uint16_t rd_u16(const uint8_t *p);
uint32_t rd_u32(const uint8_t *p);
float rd_f32(const uint8_t *p);

#endif
