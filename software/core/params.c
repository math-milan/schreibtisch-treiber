#include "params.h"

#include <string.h>
#include "proto.h"

#define PARAM_MAGIC 0x4B534431u /* "1DSK" */

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t count;
    params_t values;
    uint32_t crc;
} param_block_t;

static const struct {
    const char *name;
    float def, lo, hi;
} table[] = {
#define PARAM_ROW(name, def, lo, hi) { #name, def, lo, hi },
    PARAM_LIST(PARAM_ROW)
#undef PARAM_ROW
};

void params_defaults(params_t *p)
{
    float *v = (float *)p;
    for (unsigned i = 0; i < PARAM_COUNT; i++)
        v[i] = table[i].def;
}

const char *params_name(unsigned idx) { return idx < PARAM_COUNT ? table[idx].name : ""; }

float params_get(const params_t *p, unsigned idx)
{
    return idx < PARAM_COUNT ? ((const float *)p)[idx] : 0.0f;
}

bool params_set(params_t *p, unsigned idx, float value)
{
    /* the negated comparison also rejects NaN */
    if (idx >= PARAM_COUNT || !(value >= table[idx].lo && value <= table[idx].hi))
        return false;
    ((float *)p)[idx] = value;
    return true;
}

static bool read_copy(const flash_ops_t *fl, int copy, param_block_t *b)
{
    fl->read(fl->ctx, FL_PARAM_OFFSET + (uint32_t)copy * FL_SECTOR, b, sizeof *b);
    return b->magic == PARAM_MAGIC && b->count == PARAM_COUNT &&
           b->crc == crc32_ieee(0, b, offsetof(param_block_t, crc));
}

/* Index of the newest valid copy, or -1. */
static int newest(const flash_ops_t *fl, param_block_t *out)
{
    param_block_t b;
    int best = -1;
    for (int i = 0; i < 2; i++) {
        if (read_copy(fl, i, &b) && (best < 0 || b.seq > out->seq)) {
            *out = b;
            best = i;
        }
    }
    return best;
}

void params_load(params_t *p, const flash_ops_t *fl)
{
    param_block_t b;
    params_defaults(p);
    if (newest(fl, &b) < 0)
        return;
    for (unsigned i = 0; i < PARAM_COUNT; i++)
        params_set(p, i, params_get(&b.values, i));
}

bool params_save(const params_t *p, const flash_ops_t *fl)
{
    param_block_t old, b;
    int cur = newest(fl, &old);
    int target = cur == 0 ? 1 : 0; /* never overwrite the only good copy */

    memset(&b, 0, sizeof b);
    b.magic = PARAM_MAGIC;
    b.seq = cur < 0 ? 1 : old.seq + 1;
    b.count = PARAM_COUNT;
    b.values = *p;
    b.crc = crc32_ieee(0, &b, offsetof(param_block_t, crc));

    uint32_t off = FL_PARAM_OFFSET + (uint32_t)target * FL_SECTOR;
    fl->erase(fl->ctx, off);
    fl->program(fl->ctx, off, &b, sizeof b);
    return read_copy(fl, target, &old) && old.seq == b.seq;
}
