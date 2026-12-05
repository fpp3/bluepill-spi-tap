#include "spi_master.h"
#include "board_pins.h"
#include "config.h"

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/spi.h>

static bool     s_enabled = false;
static uint32_t s_actual_hz = DEFAULT_SPI_FREQ_HZ;
static uint32_t s_baud_bits = SPI_CR1_BAUDRATE_FPCLK_DIV_8; /* 72 / 8 = 9 MHz */

static void compute_prescaler(uint32_t req_hz, uint32_t *out_bits, uint32_t *out_hz)
{
    static const struct {
        uint32_t div;
        uint32_t bits;
    } k_table[] = {
        /* Cap at /4 = 18 MHz per STM32F103 datasheet SPI spec */
        {   4U, SPI_CR1_BAUDRATE_FPCLK_DIV_4   }, /* 18.00 MHz */
        {   8U, SPI_CR1_BAUDRATE_FPCLK_DIV_8   }, /*  9.00 MHz */
        {  16U, SPI_CR1_BAUDRATE_FPCLK_DIV_16  }, /*  4.50 MHz */
        {  32U, SPI_CR1_BAUDRATE_FPCLK_DIV_32  }, /*  2.25 MHz */
        {  64U, SPI_CR1_BAUDRATE_FPCLK_DIV_64  }, /*  1.125 MHz */
        { 128U, SPI_CR1_BAUDRATE_FPCLK_DIV_128 }, /* 562.5 kHz */
        { 256U, SPI_CR1_BAUDRATE_FPCLK_DIV_256 }, /* 281.25 kHz */
    };

    if (req_hz > MAX_SPI_FREQ_HZ) {
        req_hz = MAX_SPI_FREQ_HZ;
    }

    /* Pick highest supported frequency <= req_hz; fallback to lowest (281.25 kHz) */
    for (size_t i = 0; i < sizeof(k_table) / sizeof(k_table[0]); i++) {
        uint32_t f = APB2_HZ / k_table[i].div;
        if (f <= req_hz) {
            *out_bits = k_table[i].bits;
            *out_hz = f;
            return;
        }
    }

    *out_bits = SPI_CR1_BAUDRATE_FPCLK_DIV_256;
    *out_hz = APB2_HZ / 256U;
}

static void spi1_configure_master(void)
{
    rcc_periph_clock_enable(RCC_SPI1);
    rcc_periph_reset_pulse(RST_SPI1);

    spi_init_master(SPI1,
                    s_baud_bits,
                    SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE,
                    SPI_CR1_CPHA_CLK_TRANSITION_1,
                    SPI_CR1_DFF_8BIT,
                    SPI_CR1_MSBFIRST);

    spi_enable_software_slave_management(SPI1);
    spi_set_nss_high(SPI1);
    spi_enable(SPI1);
}

void spi_master_enable(void)
{
    rcc_periph_clock_enable(RCC_GPIOA);
    rcc_periph_clock_enable(RCC_AFIO);

    /* Ensure CS is HIGH before enabling output driver */
    gpio_set(SPI1_PORT, SPI1_CS_PIN);
    gpio_set_mode(SPI1_PORT, GPIO_MODE_OUTPUT_50_MHZ,
                  GPIO_CNF_OUTPUT_PUSHPULL, SPI1_CS_PIN);

    /* MISO = Input Floating; SCK & MOSI = AF Push-Pull 50 MHz */
    gpio_set_mode(SPI1_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, SPI1_MISO_PIN);
    gpio_set_mode(SPI1_PORT, GPIO_MODE_OUTPUT_50_MHZ,
                  GPIO_CNF_OUTPUT_ALTFN_PUSHPULL, SPI1_SCK_PIN | SPI1_MOSI_PIN);

    spi1_configure_master();
    s_enabled = true;
}

void spi_master_disable(void)
{
    if (s_enabled) {
        while (SPI_SR(SPI1) & SPI_SR_BSY) {
            /* wait for ongoing transfer */
        }
        gpio_set(SPI1_PORT, SPI1_CS_PIN);
        spi_disable(SPI1);
        rcc_periph_reset_pulse(RST_SPI1);
        s_enabled = false;
    }

    /* Guarantee 100% Hi-Z on all SPI1 pins */
    rcc_periph_clock_enable(RCC_GPIOA);
    gpio_set_mode(SPI1_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, SPI1_ALL_PINS);
}

bool spi_master_is_enabled(void)
{
    return s_enabled;
}

uint32_t spi_master_set_freq(uint32_t req_hz)
{
    compute_prescaler(req_hz, &s_baud_bits, &s_actual_hz);
    if (s_enabled) {
        while (SPI_SR(SPI1) & SPI_SR_BSY) {
        }
        spi1_configure_master();
    }
    return s_actual_hz;
}

uint32_t spi_master_get_freq(void)
{
    return s_actual_hz;
}

void spi_master_cs_low(void)
{
    gpio_clear(SPI1_PORT, SPI1_CS_PIN);
}

void spi_master_cs_high(void)
{
    while (SPI_SR(SPI1) & SPI_SR_BSY) {
    }
    gpio_set(SPI1_PORT, SPI1_CS_PIN);
}

uint8_t spi_master_xfer_byte(uint8_t tx)
{
    while (!(SPI_SR(SPI1) & SPI_SR_TXE)) {
    }
    SPI_DR(SPI1) = tx;
    while (!(SPI_SR(SPI1) & SPI_SR_RXNE)) {
    }
    return (uint8_t)SPI_DR(SPI1);
}

void spi_master_write_buf(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        (void)spi_master_xfer_byte(buf[i]);
    }
    while (SPI_SR(SPI1) & SPI_SR_BSY) {
    }
}

void spi_master_read_buf(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] = spi_master_xfer_byte(0xFF);
    }
    while (SPI_SR(SPI1) & SPI_SR_BSY) {
    }
}

void spi_master_read_jedec_id(uint8_t id[3])
{
    spi_master_cs_low();
    (void)spi_master_xfer_byte(0x9F);
    id[0] = spi_master_xfer_byte(0xFF);
    id[1] = spi_master_xfer_byte(0xFF);
    id[2] = spi_master_xfer_byte(0xFF);
    spi_master_cs_high();
}

uint8_t spi_master_read_sr1(void)
{
    spi_master_cs_low();
    (void)spi_master_xfer_byte(0x05);
    uint8_t sr = spi_master_xfer_byte(0xFF);
    spi_master_cs_high();
    return sr;
}
