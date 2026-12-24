/* Bootloader: starts the application or receives a new one over RS485. */
#include "boot_shared.h"
#include "drivers.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/resets.h"
#include "hardware/structs/nvic.h"
#include "hardware/structs/scb.h"
#include "hardware/watchdog.h"
#include "params.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "project_config.h"
#include "update.h"

#define LISTEN_MS           300
#define ABANDON_MS          60000   /* update mode left if the host is gone */

static __attribute__((noreturn)) void start_application(void)
{
    nvic_hw->icer = 0xFFFFFFFFu;
    nvic_hw->icpr = 0xFFFFFFFFu;
    reset_block(RESETS_RESET_UART1_BITS | RESETS_RESET_DMA_BITS);

    const uint32_t *vectors = (const uint32_t *)(FL_XIP_BASE + FL_APP_VECTORS);
    scb_hw->vtor = (uintptr_t)vectors;
    __asm volatile("msr msp, %0\n"
                   "bx  %1\n"
                   :: "r"(vectors[0]), "r"(vectors[1]));
    __builtin_unreachable();
}

static void reboot(void)
{
    for (int i = 0; i < 100 && !rs485_tx_idle(); i++) {
        rs485_poll();
        sleep_ms(1);
    }
    watchdog_reboot(0, 0, 0);
    for (;;)
        tight_loop_contents();
}

static void handle_bus(update_t *u)
{
    static frame_t f, r;
    rs485_poll();
    while (rs485_receive(&f))
        if (update_on_frame(u, &f, &r))
            rs485_send(&r);
}

int main(void)
{
    bool requested = watchdog_hw->scratch[BOOT_SCRATCH_REQUEST] == BOOT_REQUEST_MAGIC;
    watchdog_hw->scratch[BOOT_SCRATCH_REQUEST] = 0;
    /* true only for a watchdog timeout, not for an intended reboot */
    if (watchdog_enable_caused_reboot())
        watchdog_hw->scratch[BOOT_SCRATCH_CRASHES]++;
    else
        watchdog_hw->scratch[BOOT_SCRATCH_CRASHES] = 0;
    bool crashing = watchdog_hw->scratch[BOOT_SCRATCH_CRASHES] >= BOOT_MAX_CRASHES;

    static params_t params;
    static update_t u;
    params_load(&params, &flash_hw_ops);
    u.flash = &flash_hw_ops;
    u.addr = (uint8_t)params.node_addr;
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    for (int i = 0; i < 8; i++)
        u.uid[i] = id.id[i];

    rs485_init(PROTO_BAUD);

    bool valid = update_app_valid(&flash_hw_ops);
    if (valid && !requested && !crashing) {
        absolute_time_t end = make_timeout_time_ms(LISTEN_MS);
        while (!time_reached(end) && !u.touched)
            handle_bus(&u);
        if (!u.touched)
            start_application();
    }

    gpio_init(STATUS_LED_PIN);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
    absolute_time_t abandon = make_timeout_time_ms(ABANDON_MS);
    for (;;) {
        u.touched = false;
        handle_bus(&u);
        if (u.touched)
            abandon = make_timeout_time_ms(ABANDON_MS);
        if (u.boot_requested || (time_reached(abandon) && update_app_valid(&flash_hw_ops))) {
            watchdog_hw->scratch[BOOT_SCRATCH_CRASHES] = 0;
            reboot();
        }
        if (time_reached(abandon))
            abandon = make_timeout_time_ms(ABANDON_MS);
        gpio_put(STATUS_LED_PIN, (to_ms_since_boot(get_absolute_time()) / 80) & 1);
    }
}
