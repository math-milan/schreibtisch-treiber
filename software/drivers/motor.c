#include "drivers.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "project_config.h"

static uint16_t top;

void motor_init(void)
{
    top = (uint16_t)(clock_get_hz(clk_sys) / MOTOR_PWM_FREQ_HZ - 1);
    const uint pins[2] = { MOTOR_IN1_PIN, MOTOR_IN2_PIN };
    uint32_t mask = 0;
    for (int i = 0; i < 2; i++) {
        uint slice = pwm_gpio_to_slice_num(pins[i]);
        pwm_set_wrap(slice, top);
        pwm_set_gpio_level(pins[i], 0);
        pwm_set_counter(slice, 0);
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
        mask |= 1u << slice;
    }
    pwm_set_mask_enabled(mask); /* both slices in phase */
}

void motor_set(bool enable, float duty)
{
    if (!enable) { /* coast */
        pwm_set_gpio_level(MOTOR_POSITIVE_PIN, 0);
        pwm_set_gpio_level(MOTOR_NEGATIVE_PIN, 0);
        return;
    }
    float mag = duty < 0.0f ? -duty : duty;
    if (mag > 1.0f)
        mag = 1.0f;
    uint16_t high = (uint16_t)(top + 1);
    uint16_t pwm = (uint16_t)((1.0f - mag) * (float)high); /* high = brake */
    pwm_set_gpio_level(MOTOR_POSITIVE_PIN, duty >= 0.0f ? high : pwm);
    pwm_set_gpio_level(MOTOR_NEGATIVE_PIN, duty >= 0.0f ? pwm : high);
}
