#include "drivers.h"

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "project_config.h"

#define AS5600_CONF_HI      0x07
#define AS5600_STATUS       0x0B    /* followed by RAW ANGLE 0x0C, 0x0D */
#define AS5600_MD           0x20    /* magnet detected */
#define TIMEOUT_US          500

static void bus_init(void)
{
    i2c_init(SENSOR_I2C, SENSOR_I2C_BAUD_HZ);
    gpio_set_function(SENSOR_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SENSOR_I2C_SCL_PIN, GPIO_FUNC_I2C);
}

static bool read_regs(uint8_t addr, uint8_t reg, uint8_t *dst, size_t n)
{
    return i2c_write_timeout_us(SENSOR_I2C, addr, &reg, 1, true, TIMEOUT_US) == 1 &&
           i2c_read_timeout_us(SENSOR_I2C, addr, dst, n, false, TIMEOUT_US) == (int)n;
}

void sensors_init(void)
{
    bus_init();
    /* slow filter 2x (SF = 11): shortest delay, needed for the speed loop */
    const uint8_t conf[2] = { AS5600_CONF_HI, 0x03 };
    i2c_write_timeout_us(SENSOR_I2C, AS5600_I2C_ADDR, conf, 2, false, TIMEOUT_US);
}

bool as5600_read(uint16_t *angle)
{
    uint8_t b[3];
    if (!read_regs(AS5600_I2C_ADDR, AS5600_STATUS, b, sizeof b))
        return false;
    *angle = (uint16_t)(((b[1] & 0x0F) << 8) | b[2]);
    return (b[0] & AS5600_MD) != 0;
}

bool tmp102_read(float *temp_c)
{
    uint8_t b[2];
    if (!read_regs(TMP102_I2C_ADDR, 0x00, b, sizeof b))
        return false;
    int16_t raw = (int16_t)((b[0] << 8) | b[1]);
    *temp_c = (float)(raw >> 4) * 0.0625f;
    return true;
}
