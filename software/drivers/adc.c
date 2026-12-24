#include "drivers.h"

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "project_config.h"

/* 400 ksps, two channels: 64 samples cover 160 us = 4 PWM periods */
#define RING_BITS   7                       /* 128 bytes */
#define SAMPLES     64

static uint16_t ring[SAMPLES] __attribute__((aligned(1u << RING_BITS)));
static int dma_ch;

static void start(void)
{
    adc_run(false);
    adc_fifo_drain();
    adc_select_input(VBUS_SENSE_ADC_CHANNEL); /* even index = bus voltage */
    dma_channel_set_write_addr(dma_ch, ring, false);
    dma_channel_set_trans_count(dma_ch, 0x0FFFFFFFu, true);
    adc_run(true);
}

void adc_dma_init(void)
{
    adc_init();
    adc_gpio_init(VBUS_SENSE_PIN);
    adc_gpio_init(ISENSE_PIN);
    adc_set_round_robin((1u << VBUS_SENSE_ADC_CHANNEL) | (1u << ISENSE_ADC_CHANNEL));
    adc_fifo_setup(true, true, 1, false, false);
    adc_set_clkdiv(119.0f); /* 48 MHz / 120 */

    dma_ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, RING_BITS);
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure(dma_ch, &c, ring, &adc_hw->fifo, 0, false);
    start();
}

void adc_dma_read(float *v_shunt, float *vbus)
{
    if (!dma_channel_is_busy(dma_ch))
        start(); /* transfer count used up (after about 11 minutes) */
    uint32_t bus = 0, cur = 0;
    for (int i = 0; i < SAMPLES; i += 2) {
        bus += ring[i];
        cur += ring[i + 1];
    }
    *vbus = ADC_RAW_TO_VBUS_V((float)bus / (SAMPLES / 2));
    *v_shunt = ADC_RAW_TO_VOLT((float)cur / (SAMPLES / 2));
}
