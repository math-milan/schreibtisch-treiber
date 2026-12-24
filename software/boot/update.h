/* Firmware update protocol and "is the application intact" decision. */
#ifndef UPDATE_H
#define UPDATE_H

#include <stdbool.h>
#include "flash_layout.h"
#include "proto.h"

#define BL_VERSION 0x00010000u

typedef struct {
    const flash_ops_t *flash;
    uint8_t uid[8];
    uint8_t addr;           /* bus address from the stored parameters */
    bool touched;           /* a bootloader command arrived */
    bool boot_requested;
} update_t;

bool update_app_valid(const flash_ops_t *fl);
/* Returns true if *reply has to be sent. */
bool update_on_frame(update_t *u, const frame_t *f, frame_t *reply);

#endif
