#include "drivers.h"

#include <string.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"

#define ERASE_WATCHDOG_MS   2000

static void hw_read(void *ctx, uint32_t offset, void *dst, uint32_t len)
{
    (void)ctx;
    memcpy(dst, (const void *)(uintptr_t)(FL_XIP_BASE + offset), len);
}

/* XIP is off while the flash is busy, so no interrupt may run from flash. */
static void hw_erase(void *ctx, uint32_t offset)
{
    (void)ctx;
    bool wd = (watchdog_hw->ctrl & WATCHDOG_CTRL_ENABLE_BITS) != 0;
    if (wd)
        watchdog_enable(ERASE_WATCHDOG_MS, true);
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(offset, FL_SECTOR);
    restore_interrupts(irq);
    if (wd)
        watchdog_enable(100, true);
}

static void hw_program(void *ctx, uint32_t offset, const void *src, uint32_t len)
{
    (void)ctx;
    static uint8_t page[FL_PAGE]; /* source must be in RAM */
    const uint8_t *p = src;
    while (len) {
        uint32_t base = offset & ~(FL_PAGE - 1u);
        uint32_t at = offset - base;
        uint32_t n = FL_PAGE - at;
        if (n > len)
            n = len;
        memset(page, 0xFF, sizeof page); /* 0xFF leaves existing bytes alone */
        memcpy(page + at, p, n);
        uint32_t irq = save_and_disable_interrupts();
        flash_range_program(base, page, FL_PAGE);
        restore_interrupts(irq);
        offset += n;
        p += n;
        len -= n;
    }
}

const flash_ops_t flash_hw_ops = { hw_read, hw_erase, hw_program, NULL };
