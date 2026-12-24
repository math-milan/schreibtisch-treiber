/* Append-only log of the leg position in FL_POSLOG_SECTORS flash sectors. */
#ifndef POSLOG_H
#define POSLOG_H

#include <stdbool.h>
#include <stdint.h>
#include "flash_layout.h"

#define POSLOG_HOMED    0x01u
#define POSLOG_MOVING   0x02u   /* written before the motor starts */

typedef struct {
    uint16_t magic;
    uint8_t flags;
    uint8_t reserved;
    uint32_t seq;
    int32_t pos;                /* encoder counts above home */
    uint16_t angle;             /* raw AS5600 angle belonging to pos */
    uint16_t crc;
} poslog_rec_t;

typedef struct {
    const flash_ops_t *fl;
    poslog_rec_t last;
    bool have_last;
    uint32_t next;              /* slot index of the next write */
} poslog_t;

/* Scans the log; also prepares free space. Call with the motor off. */
void poslog_init(poslog_t *log, const flash_ops_t *fl);
/* Programs one record. Never erases, so it takes < 1 ms. */
bool poslog_append(poslog_t *log, uint8_t flags, int32_t pos, uint16_t angle);
/* Erases the following sector in advance (slow). Call with the motor off. */
void poslog_maintain(poslog_t *log);

#endif
