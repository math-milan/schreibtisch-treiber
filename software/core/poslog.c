#include "poslog.h"

#include <stddef.h>
#include <string.h>
#include "proto.h"

#define REC_MAGIC       0x5053u
#define SLOTS_PER_SEC   (FL_SECTOR / sizeof(poslog_rec_t))
#define SLOTS           (FL_POSLOG_SECTORS * SLOTS_PER_SEC)

static uint32_t slot_offset(uint32_t slot)
{
    return FL_POSLOG_OFFSET + slot * (uint32_t)sizeof(poslog_rec_t);
}

static void read_slot(const poslog_t *log, uint32_t slot, poslog_rec_t *r)
{
    log->fl->read(log->fl->ctx, slot_offset(slot), r, sizeof *r);
}

static bool is_blank(const poslog_rec_t *r)
{
    const uint8_t *p = (const uint8_t *)r;
    for (size_t i = 0; i < sizeof *r; i++)
        if (p[i] != 0xFF)
            return false;
    return true;
}

static bool is_valid(const poslog_rec_t *r)
{
    return r->magic == REC_MAGIC && r->crc == crc16_ccitt(r, offsetof(poslog_rec_t, crc));
}

static bool sector_is_blank(const poslog_t *log, uint32_t sector)
{
    poslog_rec_t r;
    for (uint32_t i = 0; i < SLOTS_PER_SEC; i++) {
        read_slot(log, sector * SLOTS_PER_SEC + i, &r);
        if (!is_blank(&r))
            return false;
    }
    return true;
}

static void erase_sector(poslog_t *log, uint32_t sector)
{
    log->fl->erase(log->fl->ctx, FL_POSLOG_OFFSET + sector * FL_SECTOR);
}

void poslog_init(poslog_t *log, const flash_ops_t *fl)
{
    poslog_rec_t r;
    memset(log, 0, sizeof *log);
    log->fl = fl;
    for (uint32_t i = 0; i < SLOTS; i++) {
        read_slot(log, i, &r);
        if (is_valid(&r) && (!log->have_last || r.seq > log->last.seq)) {
            log->last = r;
            log->have_last = true;
            log->next = (i + 1) % SLOTS;
        }
    }
    if (!log->have_last && !sector_is_blank(log, 0))
        erase_sector(log, 0);
    poslog_maintain(log);
}

bool poslog_append(poslog_t *log, uint8_t flags, int32_t pos, uint16_t angle)
{
    poslog_rec_t r, check;
    memset(&r, 0, sizeof r);
    r.magic = REC_MAGIC;
    r.flags = flags;
    r.seq = log->have_last ? log->last.seq + 1 : 1;
    r.pos = pos;
    r.angle = angle;
    r.crc = crc16_ccitt(&r, offsetof(poslog_rec_t, crc));

    /* skip slots left half-written by a power failure */
    for (uint32_t tries = 0; tries < SLOTS_PER_SEC; tries++) {
        uint32_t slot = log->next;
        read_slot(log, slot, &check);
        log->next = (slot + 1) % SLOTS;
        if (!is_blank(&check))
            continue;
        log->fl->program(log->fl->ctx, slot_offset(slot), &r, sizeof r);
        read_slot(log, slot, &check);
        if (memcmp(&check, &r, sizeof r) != 0)
            continue;
        log->last = r;
        log->have_last = true;
        return true;
    }
    return false;
}

void poslog_maintain(poslog_t *log)
{
    uint32_t cur = log->next / SLOTS_PER_SEC;
    uint32_t after = (cur + 1) % FL_POSLOG_SECTORS;
    /* a sector entered at its first slot must be blank */
    if (log->next % SLOTS_PER_SEC == 0 && !sector_is_blank(log, cur))
        erase_sector(log, cur);
    if (!sector_is_blank(log, after))
        erase_sector(log, after);
}
