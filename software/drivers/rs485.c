#include "drivers.h"

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/time.h"
#include "project_config.h"

#define RX_SIZE         1024u               /* power of two */
#define TX_SLOTS        4
#define BUS_IDLE_US     100                 /* gap before we start talking */

static volatile uint8_t rx_ring[RX_SIZE];
static volatile uint32_t rx_head;
static volatile uint32_t rx_time;
static uint32_t rx_tail;
static proto_rx_t parser;

static struct { uint8_t data[PROTO_MAX_WIRE]; size_t len; } tx[TX_SLOTS];
static unsigned tx_first, tx_count;
static bool sending;
static int tx_dma;

static void on_rx(void)
{
    while (uart_is_readable(RS485_UART)) {
        uint32_t dr = uart_get_hw(RS485_UART)->dr;
        if (dr & 0xF00u)
            dr = 0; /* framing/break error: ends (and discards) the frame */
        rx_ring[rx_head % RX_SIZE] = (uint8_t)dr;
        rx_head++;
    }
    rx_time = time_us_32();
}

static void direction(bool transmit)
{
    /* DE active high, /RE active low: receiver off while sending (no echo) */
    gpio_put(RS485_NRE_PIN, transmit);
    gpio_put(RS485_DE_PIN, transmit);
}

void rs485_init(uint32_t baud)
{
    gpio_init(RS485_DE_PIN);
    gpio_init(RS485_NRE_PIN);
    direction(false);
    gpio_set_dir(RS485_DE_PIN, GPIO_OUT);
    gpio_set_dir(RS485_NRE_PIN, GPIO_OUT);

    uart_init(RS485_UART, baud);
    gpio_set_function(RS485_UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(RS485_UART_RX_PIN, GPIO_FUNC_UART);
    gpio_pull_up(RS485_UART_RX_PIN); /* R output floats while /RE is high */

    tx_dma = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(tx_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_dreq(&c, uart_get_dreq(RS485_UART, true));
    dma_channel_configure(tx_dma, &c, &uart_get_hw(RS485_UART)->dr, NULL, 0, false);

    int irq = UART0_IRQ + uart_get_index(RS485_UART);
    irq_set_exclusive_handler(irq, on_rx);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(RS485_UART, true, false);
}

void rs485_send(const frame_t *f)
{
    if (tx_count == TX_SLOTS)
        return; /* bus blocked; the protocol repeats what matters */
    unsigned slot = (tx_first + tx_count) % TX_SLOTS;
    tx[slot].len = proto_encode(f, tx[slot].data);
    tx_count++;
}

void rs485_poll(void)
{
    if (sending) {
        if (dma_channel_is_busy(tx_dma) || (uart_get_hw(RS485_UART)->fr & UART_UARTFR_BUSY_BITS))
            return;
        direction(false);
        sending = false;
        tx_first = (tx_first + 1) % TX_SLOTS;
        tx_count--;
        rx_time = time_us_32(); /* leave a gap for the answer */
    }
    if (tx_count && time_us_32() - rx_time > BUS_IDLE_US) {
        direction(true);
        sending = true;
        dma_channel_transfer_from_buffer_now(tx_dma, tx[tx_first].data, tx[tx_first].len);
    }
}

bool rs485_receive(frame_t *out)
{
    while (rx_tail != rx_head) {
        uint8_t b = rx_ring[rx_tail % RX_SIZE];
        rx_tail++;
        if (proto_rx_byte(&parser, b, out))
            return true;
    }
    return false;
}

bool rs485_tx_idle(void) { return tx_count == 0; }
