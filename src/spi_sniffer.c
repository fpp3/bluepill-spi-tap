#include "spi_sniffer.h"
#include "board_pins.h"
#include "systick.h"

#include <string.h>

#include <libopencm3/cm3/cortex.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/spi.h>

#define DMA_CCR_MOSI_CAP (DMA_CCR_PL_VERY_HIGH | DMA_CCR_MSIZE_8BIT | \
                          DMA_CCR_PSIZE_8BIT   | DMA_CCR_MINC       | \
                          DMA_CCR_TCIE         | DMA_CCR_EN)

#define DMA_CCR_MOSI_SINK (DMA_CCR_PL_VERY_HIGH | DMA_CCR_MSIZE_8BIT | \
                           DMA_CCR_PSIZE_8BIT   | DMA_CCR_TCIE       | \
                           DMA_CCR_EN)

#define DMA_CCR_MISO_CAP (DMA_CCR_PL_HIGH    | DMA_CCR_MSIZE_8BIT | \
                          DMA_CCR_PSIZE_8BIT | DMA_CCR_MINC       | \
                          DMA_CCR_EN)

static volatile bool             s_running = false;
static volatile bool             s_sync_lost = false;
static sniff_spi_mode_t          s_spi_mode = SNIFF_SPI_MODE0;
static uint32_t                  s_spi_cr1 = 0;

/* Double-buffered DMA capture arrays for zero-delay ping-pong re-arming */
static uint8_t                   s_dma_mosi[2][SNIFF_CAPTURE_BYTES];
static uint8_t                   s_dma_miso[2][SNIFF_CAPTURE_BYTES];
static volatile uint8_t          s_active_buf = 0;
static volatile uint8_t          s_dummy_sink = 0;
static volatile uint32_t         s_overflow_phase = 0;

/* Lock-free SPSC ring buffer (ISR produces head, main loop consumes tail) */
static sniff_txn_t               s_queue[SNIFF_QUEUE_SIZE];
static volatile uint16_t         s_q_head = 0;
static volatile uint16_t         s_q_tail = 0;
static volatile sniff_stats_t    s_stats;

static void update_spi_cr1_cache(void)
{
    uint32_t cr1 = SPI_CR1_RXONLY | SPI_CR1_DFF_8BIT | SPI_CR1_MSBFIRST;
    if (s_spi_mode == SNIFF_SPI_MODE3) {
        cr1 |= SPI_CR1_CPOL_CLK_TO_1_WHEN_IDLE | SPI_CR1_CPHA_CLK_TRANSITION_2;
    } else {
        cr1 |= SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE | SPI_CR1_CPHA_CLK_TRANSITION_1;
    }
    s_spi_cr1 = cr1;
}

/*
 * Fast register-level re-arm (~300 ns total).
 * Refuses to enable SPI1/SPI2 if CS (PA4) is already LOW so we NEVER wake up
 * mid-byte and emit bit-shifted garbage.
 */
static inline bool arm_capture_fast(uint8_t buf_idx)
{
    if ((GPIO_IDR(SPI1_PORT) & SPI1_CS_PIN) == 0U) {
        s_sync_lost = true;
        s_stats.resync_skips++;
        return false;
    }

    s_overflow_phase = 0;

    /* Reset SPI1 & SPI2 shift registers cleanly to bit 0 */
    RCC_APB2RSTR |= RCC_APB2RSTR_SPI1RST;
    RCC_APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
    RCC_APB1RSTR |= RCC_APB1RSTR_SPI2RST;
    RCC_APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;

    /* Re-arm DMA1 Ch2 (MOSI) */
    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = 0;
    DMA_IFCR(SNIFF_MOSI_DMA) = DMA_IFCR_CGIF(SNIFF_MOSI_DMA_CH);
    DMA_CPAR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = (uint32_t)&SPI1_DR;
    DMA_CMAR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = (uint32_t)s_dma_mosi[buf_idx];
    DMA_CNDTR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = SNIFF_CAPTURE_BYTES;
    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = DMA_CCR_MOSI_CAP;

    /* Re-arm DMA1 Ch4 (MISO) */
    DMA_CCR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = 0;
    DMA_IFCR(SNIFF_MISO_DMA) = DMA_IFCR_CGIF(SNIFF_MISO_DMA_CH);
    DMA_CPAR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = (uint32_t)&SPI2_DR;
    DMA_CMAR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = (uint32_t)s_dma_miso[buf_idx];
    DMA_CNDTR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = SNIFF_CAPTURE_BYTES;
    DMA_CCR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = DMA_CCR_MISO_CAP;

    /* Enable SPI1 & SPI2 Slave RX-Only with Hardware NSS */
    SPI_CR2(SPI1) = SPI_CR2_RXDMAEN;
    SPI_CR2(SPI2) = SPI_CR2_RXDMAEN;
    SPI_CR1(SPI1) = s_spi_cr1 | SPI_CR1_SPE;
    SPI_CR1(SPI2) = s_spi_cr1 | SPI_CR1_SPE;

    s_sync_lost = false;
    return true;
}

/*
 * Fires when MOSI DMA fills the first SNIFF_CAPTURE_BYTES bytes while CS is still LOW.
 * Switches DMA1_Ch2 to non-incrementing sink mode to preserve the 32-byte header
 * while still counting the exact total transfer length.
 */
void dma1_channel2_isr(void)
{
    if ((DMA_ISR(SNIFF_MOSI_DMA) & DMA_ISR_TCIF(SNIFF_MOSI_DMA_CH)) == 0U) {
        return;
    }
    DMA_IFCR(SNIFF_MOSI_DMA) = DMA_IFCR_CTCIF(SNIFF_MOSI_DMA_CH);

    if (!s_running || s_sync_lost) {
        return;
    }

    s_overflow_phase++;
    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = 0;
    DMA_CMAR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = (uint32_t)&s_dummy_sink;
    DMA_CNDTR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = 65535U;
    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = DMA_CCR_MOSI_SINK;
}

/*
 * Rising edge on PA4 (S_CS deasserted):
 * 1. Snapshot DMA counters and stop peripherals.
 * 2. Immediately ping-pong re-arm hardware on the alternate buffer (only if CS == HIGH).
 * 3. Copy the completed buffer into the lock-free transaction queue.
 */
void exti4_isr(void)
{
    EXTI_PR = SNIFF_CS_EXTI;

    if (!s_running) {
        return;
    }

    if (s_sync_lost) {
        /* Waiting for a clean CS == HIGH boundary to resync */
        (void)arm_capture_fast(s_active_buf);
        return;
    }

    /* Snapshot before stopping */
    uint32_t mosi_rem = DMA_CNDTR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH);
    uint32_t miso_rem = DMA_CNDTR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH);
    uint32_t ovf      = s_overflow_phase;
    uint8_t  done_buf = s_active_buf;

    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = 0;
    DMA_CCR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = 0;
    SPI_CR1(SPI1) = s_spi_cr1;
    SPI_CR1(SPI2) = s_spi_cr1;

    /* Immediately flip to the alternate buffer and re-arm BEFORE memcpy */
    uint8_t next_buf = done_buf ^ 1U;
    s_active_buf = next_buf;
    (void)arm_capture_fast(next_buf);

    uint32_t total_len;
    uint8_t  cap_len;
    uint8_t  truncated = 0;

    if (ovf == 0U) {
        total_len = (mosi_rem <= SNIFF_CAPTURE_BYTES)
                        ? (SNIFF_CAPTURE_BYTES - mosi_rem)
                        : 0U;
        cap_len = (uint8_t)total_len;
    } else {
        total_len = SNIFF_CAPTURE_BYTES
                  + (ovf - 1U) * 65535U
                  + (65535U - mosi_rem);
        cap_len = SNIFF_CAPTURE_BYTES;
        truncated = 1U;
    }

    uint8_t miso_cap = (miso_rem <= SNIFF_CAPTURE_BYTES)
                           ? (uint8_t)(SNIFF_CAPTURE_BYTES - miso_rem)
                           : 0U;

    if (total_len == 0U) {
        s_stats.empty_cs_pulses++;
        return;
    }

    uint32_t now = millis();
    s_stats.total_txns++;
    s_stats.total_bytes += total_len;
    s_stats.last_activity_ms = now;

    uint16_t next_head = (uint16_t)(s_q_head + 1U);
    if ((uint16_t)(next_head - s_q_tail) <= SNIFF_QUEUE_SIZE) {
        sniff_txn_t *slot = &s_queue[s_q_head & (SNIFF_QUEUE_SIZE - 1U)];
        slot->timestamp_ms = now;
        slot->total_len = total_len;
        slot->captured_len = cap_len;
        slot->miso_captured_len = miso_cap;
        slot->truncated = truncated;
        slot->reserved = 0;
        memcpy(slot->mosi, s_dma_mosi[done_buf], cap_len);
        if (miso_cap > 0U) {
            memcpy(slot->miso, s_dma_miso[done_buf], miso_cap);
        }
        s_q_head = next_head;
    } else {
        s_stats.dropped_txns++;
    }
}

void spi_sniffer_init(void)
{
    rcc_periph_clock_enable(RCC_GPIOA);
    rcc_periph_clock_enable(RCC_GPIOB);
    rcc_periph_clock_enable(RCC_AFIO);
    rcc_periph_clock_enable(RCC_SPI1);
    rcc_periph_clock_enable(RCC_SPI2);
    rcc_periph_clock_enable(RCC_DMA1);

    /* Keep SPI2 pins floating permanently (passive MISO sniffer only) */
    gpio_set_mode(SPI2_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, SPI2_SNIFF_PINS | SPI2_MISO_PIN);

    update_spi_cr1_cache();

    /* Same preemption priority for EXTI4 and DMA1_Ch2 so they never race each other */
    nvic_set_priority(SNIFF_CS_IRQ, 0x10);
    nvic_set_priority(SNIFF_MOSI_DMA_IRQ, 0x10);

    exti_select_source(SNIFF_CS_EXTI, SPI1_PORT);
    exti_set_trigger(SNIFF_CS_EXTI, EXTI_TRIGGER_RISING);
    exti_disable_request(SNIFF_CS_EXTI);
    exti_reset_request(SNIFF_CS_EXTI);

    memset((void *)&s_stats, 0, sizeof(s_stats));
}

void spi_sniffer_start(void)
{
    if (s_running) {
        return;
    }

    /* Ensure ALL SPI1 and SPI2 pins are strictly passive Floating Inputs (100% Hi-Z) */
    gpio_set_mode(SPI1_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, SPI1_ALL_PINS);
    gpio_set_mode(SPI2_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, SPI2_SNIFF_PINS | SPI2_MISO_PIN);

    update_spi_cr1_cache();
    s_active_buf = 0;

    /* Only arm immediately if CS is idle HIGH; otherwise wait for first rising edge */
    if (!arm_capture_fast(s_active_buf)) {
        /* s_sync_lost is already true; don't count initial mid-txn start as a resync skip */
        if (s_stats.resync_skips > 0U) {
            s_stats.resync_skips--;
        }
    }

    exti_reset_request(SNIFF_CS_EXTI);
    s_running = true;
    exti_enable_request(SNIFF_CS_EXTI);
    nvic_enable_irq(SNIFF_MOSI_DMA_IRQ);
    nvic_enable_irq(SNIFF_CS_IRQ);
}

void spi_sniffer_stop(void)
{
    s_running = false;
    s_sync_lost = false;
    exti_disable_request(SNIFF_CS_EXTI);
    nvic_disable_irq(SNIFF_CS_IRQ);
    nvic_disable_irq(SNIFF_MOSI_DMA_IRQ);
    exti_reset_request(SNIFF_CS_EXTI);

    DMA_CCR(SNIFF_MOSI_DMA, SNIFF_MOSI_DMA_CH) = 0;
    DMA_CCR(SNIFF_MISO_DMA, SNIFF_MISO_DMA_CH) = 0;
    DMA_IFCR(SNIFF_MOSI_DMA) = DMA_IFCR_CGIF(SNIFF_MOSI_DMA_CH);
    DMA_IFCR(SNIFF_MISO_DMA) = DMA_IFCR_CGIF(SNIFF_MISO_DMA_CH);

    spi_disable(SPI1);
    spi_disable(SPI2);
    rcc_periph_reset_pulse(RST_SPI1);
    rcc_periph_reset_pulse(RST_SPI2);
}

bool spi_sniffer_is_running(void)
{
    return s_running;
}

void spi_sniffer_set_spi_mode(sniff_spi_mode_t mode)
{
    bool was_running = s_running;
    if (was_running) {
        spi_sniffer_stop();
    }
    s_spi_mode = mode;
    update_spi_cr1_cache();
    if (was_running) {
        spi_sniffer_start();
    }
}

sniff_spi_mode_t spi_sniffer_get_spi_mode(void)
{
    return s_spi_mode;
}

bool spi_sniffer_pop(sniff_txn_t *out)
{
    if (s_q_head == s_q_tail) {
        return false;
    }
    *out = s_queue[s_q_tail & (SNIFF_QUEUE_SIZE - 1U)];
    __asm__ volatile("" ::: "memory");
    s_q_tail++;
    return true;
}

void spi_sniffer_clear(void)
{
    cm_disable_interrupts();
    s_q_tail = s_q_head;
    cm_enable_interrupts();
}

void spi_sniffer_get_stats(sniff_stats_t *out)
{
    cm_disable_interrupts();
    *out = s_stats;
    cm_enable_interrupts();
}

void spi_sniffer_reset_stats(void)
{
    cm_disable_interrupts();
    memset((void *)&s_stats, 0, sizeof(s_stats));
    cm_enable_interrupts();
}
