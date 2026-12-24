/* Handshake between application and bootloader via watchdog scratch registers
 * (they survive a watchdog reset; the SDK itself uses scratch 4..7). */
#ifndef BOOT_SHARED_H
#define BOOT_SHARED_H

#define BOOT_SCRATCH_REQUEST    0
#define BOOT_SCRATCH_CRASHES    1
#define BOOT_REQUEST_MAGIC      0xB007C0DEu
#define BOOT_MAX_CRASHES        3u

#endif
