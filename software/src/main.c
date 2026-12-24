#include "common.h"

#include "boot_shared.h"
#include "drivers.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "node.h"
#include "pico/unique_id.h"

#define WATCHDOG_MS     100
#define HEALTHY_MS      5000

static node_t node;
static volatile float last_shunt, last_vbus;

static bool fast_loop(repeating_timer_t *t)
{
    (void)t;
    float v_shunt, vbus;
    adc_dma_read(&v_shunt, &vbus);
    last_shunt = v_shunt;
    last_vbus = vbus;
    motor_cmd_t cmd = node_fast(&node, v_shunt, vbus);
    motor_set(cmd.enable, cmd.duty);
    return true;
}

static void send_frame(void *ctx, const frame_t *f)
{
    (void)ctx;
    rs485_send(f);
}

static void reboot_to_bootloader(void *ctx)
{
    (void)ctx;
    for (int i = 0; i < 100 && !rs485_tx_idle(); i++) {
        rs485_poll();
        sleep_ms(1);
    }
    watchdog_hw->scratch[BOOT_SCRATCH_REQUEST] = BOOT_REQUEST_MAGIC;
    watchdog_reboot(0, 0, 0);
    for (;;)
        tight_loop_contents();
}

static void update_led(void)
{
    uint32_t ms = node.ms;
    bool on;
    if (node.state == ST_FAULT)                 /* blink the fault number */
        on = (ms % 3000) < (uint32_t)node.fault * 300 && (ms % 300) < 150;
    else if (node.drive)
        on = true;
    else if (!node.homed)
        on = (ms % 500) < 250;
    else
        on = (ms % 2000) < 50;                  /* heartbeat */
    gpio_put(STATUS_LED_PIN, on ? STATUS_LED_ON : STATUS_LED_OFF);
}

int main(void)
{
    motor_init(); /* first: defined levels on the bridge inputs */
    gpio_init(STATUS_LED_PIN);
    gpio_put(STATUS_LED_PIN, STATUS_LED_OFF);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
    adc_dma_init();
    sensors_init();
    rs485_init(PROTO_BAUD);

    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    const node_hal_t hal = { send_frame, reboot_to_bootloader, NULL };
    node_init(&node, &hal, &flash_hw_ops, id.id);

    repeating_timer_t timer;
    add_repeating_timer_us(-(1000000 / NODE_FAST_HZ), fast_loop, NULL, &timer);

    watchdog_enable(WATCHDOG_MS, true);

    node_inputs_t in = { .temp_c = 25.0f };
    absolute_time_t next = get_absolute_time();
    frame_t f;

    while (true) {
        rs485_poll();
        while (rs485_receive(&f))
            node_on_frame(&node, &f);

        if (!time_reached(next))
            continue;
        next = delayed_by_us(next, 1000000 / NODE_TICK_HZ);
        if (time_reached(next)) /* fell behind (flash erase): do not catch up */
            next = make_timeout_time_us(1000000 / NODE_TICK_HZ);

        in.enc_ok = as5600_read(&in.enc_raw);
        if (node.ms % 500 == 0 && !tmp102_read(&in.temp_c))
            in.temp_c = 25.0f; /* sensor missing must not block the desk */
        in.vbus = last_vbus;
        node_tick(&node, &in);
        update_led();

        if (node.ms == HEALTHY_MS)
            watchdog_hw->scratch[BOOT_SCRATCH_CRASHES] = 0;
        watchdog_update();
    }
}
