#include "mux_ctrl.h"
#include "board_pins.h"
#include "config.h"
#include "spi_master.h"
#include "spi_sniffer.h"
#include "systick.h"
#include "usb_cdc.h"

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

static bool       s_initialized = false;
static mux_mode_t s_mode = MUX_MODE_A;
static mux_mode_t s_boot_mode = MUX_MODE_A;
static bool       s_rst_held = false;
static bool       s_rst_active_high = false;
static uint32_t   s_rst_settle_ms = DEFAULT_RST_SETTLE_MS;
static bool       s_auto_serprog = true;
static bool       s_sniff_enabled = true;
static bool       s_debug_events = true;

static void wait_ms_with_usb(uint32_t ms)
{
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < ms) {
        usb_cdc_poll();
    }
}

static void apply_rst_pin(bool hold)
{
    s_rst_held = hold;
    if (!s_initialized) {
        return;
    }
    if (!s_rst_active_high) {
        /* Standard Active-LOW Open-Drain: LOW = hold in reset, HIGH = Hi-Z release */
        gpio_set_mode(TARGET_RST_PORT, GPIO_MODE_OUTPUT_2_MHZ,
                      GPIO_CNF_OUTPUT_OPENDRAIN, TARGET_RST_PIN);
        if (hold) {
            gpio_clear(TARGET_RST_PORT, TARGET_RST_PIN);
        } else {
            gpio_set(TARGET_RST_PORT, TARGET_RST_PIN);
        }
    } else {
        /* Active-HIGH Reset (rare): Push-Pull HIGH = hold in reset, LOW = release */
        gpio_set_mode(TARGET_RST_PORT, GPIO_MODE_OUTPUT_2_MHZ,
                      GPIO_CNF_OUTPUT_PUSHPULL, TARGET_RST_PIN);
        if (hold) {
            gpio_set(TARGET_RST_PORT, TARGET_RST_PIN);
        } else {
            gpio_clear(TARGET_RST_PORT, TARGET_RST_PIN);
        }
    }
}

static void ext_mux_set_oe(bool enable)
{
    /* Active LOW /OE on PB1 (optional external 74CB3Q3257 / relay driver) */
    if (enable) {
        gpio_clear(MUX_CTRL_PORT, MUX_OE_N_PIN);
    } else {
        gpio_set(MUX_CTRL_PORT, MUX_OE_N_PIN);
    }
}

static void ext_mux_set_sel(bool select_b)
{
    if (select_b) {
        gpio_set(MUX_CTRL_PORT, MUX_SEL_PIN);
    } else {
        gpio_clear(MUX_CTRL_PORT, MUX_SEL_PIN);
    }
}

void mux_init(void)
{
    rcc_periph_clock_enable(RCC_GPIOA);
    rcc_periph_clock_enable(RCC_GPIOB);

    /* Ensure optional external MUX starts isolated (/OE=1) before selecting channel */
    gpio_set(MUX_CTRL_PORT, MUX_OE_N_PIN);
    gpio_clear(MUX_CTRL_PORT, MUX_SEL_PIN);
    gpio_set_mode(MUX_CTRL_PORT, GPIO_MODE_OUTPUT_2_MHZ,
                  GPIO_CNF_OUTPUT_PUSHPULL, MUX_SEL_PIN | MUX_OE_N_PIN);

    /* Guarantee SPI1 pins are Hi-Z at boot so we never interfere with target */
    spi_master_disable();
    s_initialized = true;

    if (s_boot_mode == MUX_MODE_B) {
        apply_rst_pin(true);
        ext_mux_set_sel(true);
        if (s_rst_settle_ms > 0U) {
            delay_ms(s_rst_settle_ms);
        }
        ext_mux_set_oe(true);
        spi_master_enable();
        s_mode = MUX_MODE_B;
    } else if (s_boot_mode == MUX_MODE_OFF) {
        apply_rst_pin(true);
        ext_mux_set_oe(false);
        s_mode = MUX_MODE_OFF;
    } else {
        apply_rst_pin(false);
        ext_mux_set_sel(false);
        ext_mux_set_oe(true);
        s_mode = MUX_MODE_A;
        if (s_sniff_enabled) {
            spi_sniffer_start();
        }
    }
}

void mux_set_mode(mux_mode_t mode)
{
    if (mode == s_mode) {
        /* Still enforce sniffer state if already in Mode A */
        if (mode == MUX_MODE_A) {
            if (s_sniff_enabled && !spi_sniffer_is_running()) {
                spi_sniffer_start();
            } else if (!s_sniff_enabled && spi_sniffer_is_running()) {
                spi_sniffer_stop();
            }
        }
        return;
    }

    /* Always perform safe break-before-make transition */
    spi_sniffer_stop();
    spi_master_disable();
    ext_mux_set_oe(false); /* Isolate optional external mux */

    switch (mode) {
    case MUX_MODE_A:
        /* Target owns W25X40: keep Blue Pill Hi-Z, arm sniffer BEFORE releasing RST */
        ext_mux_set_sel(false);
        ext_mux_set_oe(true);
        if (s_sniff_enabled) {
            spi_sniffer_start();
        }
        s_mode = MUX_MODE_A;
        if (s_rst_held) {
            wait_ms_with_usb(5);
            apply_rst_pin(false);
        }
        break;

    case MUX_MODE_B:
        /* Blue Pill owns W25X40: hold Target in Reset first, wait settle, enable SPI1 Master */
        apply_rst_pin(true);
        ext_mux_set_sel(true);
        if (s_rst_settle_ms > 0U) {
            wait_ms_with_usb(s_rst_settle_ms);
        }
        ext_mux_set_oe(true);
        spi_master_enable();
        s_mode = MUX_MODE_B;
        break;

    case MUX_MODE_OFF:
    default:
        /* Isolated park: SPI Hi-Z + Target held in Reset */
        apply_rst_pin(true);
        s_mode = MUX_MODE_OFF;
        break;
    }
}

mux_mode_t mux_get_mode(void)
{
    return s_mode;
}

const char *mux_mode_name(mux_mode_t mode)
{
    switch (mode) {
    case MUX_MODE_A:   return "A (TARGET/SNIFF)";
    case MUX_MODE_B:   return "B (PROGRAMMER/SERPROG)";
    case MUX_MODE_OFF: return "OFF (HI-Z + RST HELD)";
    default:           return "UNKNOWN";
    }
}

void mux_rst_hold(void)
{
    apply_rst_pin(true);
}

void mux_rst_release(void)
{
    /* Safety: never release Target while Blue Pill is actively driving SPI1! */
    if (s_mode == MUX_MODE_B) {
        mux_set_mode(MUX_MODE_A);
        return;
    }
    apply_rst_pin(false);
}

void mux_rst_pulse(uint32_t ms)
{
    if (s_mode == MUX_MODE_B) {
        /* Switch back to A before pulsing target reset so SPI bus is Hi-Z */
        mux_set_mode(MUX_MODE_A);
    }
    apply_rst_pin(true);
    wait_ms_with_usb(ms > 0U ? ms : DEFAULT_RST_PULSE_MS);
    apply_rst_pin(false);
}

bool mux_rst_is_held(void)
{
    return s_rst_held;
}

void mux_rst_set_settle_ms(uint32_t ms)
{
    if (ms > 2000U) {
        ms = 2000U;
    }
    s_rst_settle_ms = ms;
}

uint32_t mux_rst_get_settle_ms(void)
{
    return s_rst_settle_ms;
}

void mux_rst_set_active_high(bool active_high)
{
    s_rst_active_high = active_high;
    apply_rst_pin(s_rst_held);
}

bool mux_rst_is_active_high(void)
{
    return s_rst_active_high;
}

void mux_set_auto_serprog(bool enable)
{
    s_auto_serprog = enable;
}

bool mux_get_auto_serprog(void)
{
    return s_auto_serprog;
}

void mux_set_sniff_enabled(bool enable)
{
    s_sniff_enabled = enable;
    if (s_initialized && s_mode == MUX_MODE_A) {
        if (enable) {
            spi_sniffer_start();
        } else {
            spi_sniffer_stop();
        }
    }
}

bool mux_get_sniff_enabled(void)
{
    return s_sniff_enabled;
}

void mux_set_boot_mode(mux_mode_t mode)
{
    if (mode != MUX_MODE_OFF && mode != MUX_MODE_A && mode != MUX_MODE_B) {
        mode = MUX_MODE_A;
    }
    s_boot_mode = mode;
}

mux_mode_t mux_get_boot_mode(void)
{
    return s_boot_mode;
}

void mux_set_debug_events(bool enable)
{
    s_debug_events = enable;
}

bool mux_get_debug_events(void)
{
    return s_debug_events;
}
