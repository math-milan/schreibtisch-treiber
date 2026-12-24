/* Hardware access for the RP2040. */
#ifndef DRIVERS_H
#define DRIVERS_H

#include <stdbool.h>
#include <stdint.h>
#include "flash_layout.h"
#include "proto.h"

/* H bridge: slow decay PWM on IN1/IN2 */
void motor_init(void);
void motor_set(bool enable, float duty);    /* duty > 0 makes M+ positive */

/* free running ADC with DMA */
void adc_dma_init(void);
void adc_dma_read(float *v_shunt, float *vbus);

/* AS5600 and TMP102 on the shared I2C bus */
void sensors_init(void);
bool as5600_read(uint16_t *angle);          /* false: error or no magnet */
bool tmp102_read(float *temp_c);

/* RS485 half duplex */
void rs485_init(uint32_t baud);
void rs485_send(const frame_t *f);          /* queued */
void rs485_poll(void);                      /* call continuously */
bool rs485_receive(frame_t *out);
bool rs485_tx_idle(void);

extern const flash_ops_t flash_hw_ops;

#endif
