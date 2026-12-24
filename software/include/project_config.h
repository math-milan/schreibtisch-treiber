
#ifndef __PROJECT_CONFIG_H__
#define __PROJECT_CONFIG_H__

/*
 * Hardware definitions, derived from hardware/hardware.kicad_sch (netlist).
 */

/* ---- Clock and memory -------------------------------------------------- */
#define BOARD_XOSC_HZ               12000000u               /* Y1 */
#define BOARD_FLASH_SIZE_BYTES      (16u * 1024u * 1024u)   /* U2 W25Q128JVS */

/* ---- Status LED (D1) --------------------------------------------------- */
#define STATUS_LED_PIN              11
#define STATUS_LED_ON               0       /* active low: LED to +3V3 */
#define STATUS_LED_OFF              1

/* ---- I2C bus: AS5600 (U7) and TMP102 (U8) ------------------------------ */
#define SENSOR_I2C                  i2c0
#define SENSOR_I2C_SDA_PIN          16
#define SENSOR_I2C_SCL_PIN          17
#define SENSOR_I2C_BAUD_HZ          400000u /* external pull-ups R3/R4 */

#define AS5600_I2C_ADDR             0x36    /* DIR pin tied to GND */
#define TMP102_I2C_ADDR             0x48    /* ADD0 tied to GND */

/* ---- Motor driver DRV8231 (U6) ----------------------------------------- */
#define MOTOR_IN1_PIN               22      /* PWM slice 3, channel A; OUT1 = M- (J6) */
#define MOTOR_IN2_PIN               24      /* PWM slice 4, channel A; OUT2 = M+ (J7) */

/* Drive this pin to make M+ positive with respect to M-, keep the other low */
#define MOTOR_POSITIVE_PIN          MOTOR_IN2_PIN
#define MOTOR_NEGATIVE_PIN          MOTOR_IN1_PIN

#define MOTOR_PWM_FREQ_HZ           25000u  /* firmware choice, above audible range */

/* Hardware current limit: VREF / (10 * R9) = 3.3 V / (10 * 0.1 ohm) */
#define MOTOR_CURRENT_LIMIT_A       3.3f

/* ---- Analog inputs ----------------------------------------------------- */
#define ADC_VREF_V                  3.3f
#define ADC_FULL_SCALE              4096.0f

/* Bus voltage: divider R7 82k / R8 10k, buffered by U5B */
#define VBUS_SENSE_PIN              26
#define VBUS_SENSE_ADC_CHANNEL      0
#define VBUS_DIVIDER_RATIO          ((82.0f + 10.0f) / 10.0f)  /* max. 30.3 V */

/*
 * Motor current: shunt R9 0.1 ohm, U5A gain 1 + 9k/1k = 10, RC 1k/100nF.
 * The shunt sits in the low side of the bridge: no current is visible while
 * both outputs are low (brake), and negative current reads as zero.
 */
#define ISENSE_PIN                  27
#define ISENSE_ADC_CHANNEL          1
#define ISENSE_SHUNT_OHM            0.1f
#define ISENSE_GAIN                 10.0f

#define ADC_RAW_TO_VOLT(raw)        ((float)(raw) * ADC_VREF_V / ADC_FULL_SCALE)
#define ADC_RAW_TO_VBUS_V(raw)      (ADC_RAW_TO_VOLT(raw) * VBUS_DIVIDER_RATIO)
#define ADC_RAW_TO_CURRENT_A(raw)   (ADC_RAW_TO_VOLT(raw) / (ISENSE_SHUNT_OHM * ISENSE_GAIN))

/* ---- RS485: THVD1424 (U9), half duplex on Y/Z (J4 = D+, J5 = D-) ------- */
#define RS485_UART                  uart1
#define RS485_UART_TX_PIN           20
#define RS485_UART_RX_PIN           21
#define RS485_DE_PIN                18      /* driver enable, active high */
#define RS485_NRE_PIN               19      /* receiver enable, active LOW */
#define RS485_MAX_BAUD              500000u /* SLR tied high (slew limited) */

#endif // __PROJECT_CONFIG_H__
