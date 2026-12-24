/*
 * Layout of the 16 MB SPI flash. Offsets are relative to the start of flash.
 * boot/pico_flash_region.ld and app_flash_region.ld must match.
 */
#ifndef FLASH_LAYOUT_H
#define FLASH_LAYOUT_H

#include <stdint.h>

#define FL_SECTOR           4096u
#define FL_PAGE             256u
#define FL_XIP_BASE         0x10000000u

#define FL_BOOT_OFFSET      0x000000u
#define FL_BOOT_SIZE        0x010000u                       /* 64 KB */

#define FL_APP_HDR_OFFSET   0x010000u                       /* one sector */
#define FL_APP_OFFSET       0x011000u                       /* boot2 copy + image */
#define FL_APP_MAX_SIZE     (0x100000u - FL_APP_OFFSET)
#define FL_APP_VECTORS      (FL_APP_OFFSET + 0x100u)

#define FL_POSLOG_SECTORS   4u
#define FL_POSLOG_OFFSET    (0x1000000u - (FL_POSLOG_SECTORS + 2u) * FL_SECTOR)
#define FL_PARAM_OFFSET     (0x1000000u - 2u * FL_SECTOR)   /* two copies */

/* Flash access, implemented by the drivers and by the tests. */
typedef struct {
    void (*read)(void *ctx, uint32_t offset, void *dst, uint32_t len);
    void (*erase)(void *ctx, uint32_t offset);              /* one sector */
    /* Any length and alignment; only clears bits (1 -> 0). */
    void (*program)(void *ctx, uint32_t offset, const void *src, uint32_t len);
    void *ctx;
} flash_ops_t;

#endif
