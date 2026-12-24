/* RAM model of the SPI flash (NOR: program clears bits, erase sets them). */
#ifndef FAKE_FLASH_H
#define FAKE_FLASH_H

#include <stdlib.h>
#include <string.h>
#include "flash_layout.h"

#define FAKE_SIZE 0x1000000u

typedef struct {
    uint8_t *mem;
    unsigned erases;
    int cut_after;      /* >= 0: bytes that still get programmed before power loss */
    flash_ops_t ops;
} fake_flash_t;

static void ff_read(void *c, uint32_t off, void *dst, uint32_t len)
{
    memcpy(dst, ((fake_flash_t *)c)->mem + off, len);
}

static void ff_erase(void *c, uint32_t off)
{
    fake_flash_t *f = c;
    if (f->cut_after == 0)
        return;
    memset(f->mem + off, 0xFF, FL_SECTOR);
    f->erases++;
}

static void ff_program(void *c, uint32_t off, const void *src, uint32_t len)
{
    fake_flash_t *f = c;
    const uint8_t *s = src;
    for (uint32_t i = 0; i < len; i++) {
        if (f->cut_after == 0)
            return;
        if (f->cut_after > 0)
            f->cut_after--;
        f->mem[off + i] &= s[i];
    }
}

static void fake_flash_init(fake_flash_t *f)
{
    f->mem = malloc(FAKE_SIZE);
    memset(f->mem, 0xFF, FAKE_SIZE);
    f->erases = 0;
    f->cut_after = -1;
    f->ops = (flash_ops_t){ ff_read, ff_erase, ff_program, f };
}

#endif
