#include "cfg_store.h"
#include "cli.h"
#include "jedec_decoder.h"
#include "mux_ctrl.h"
#include "serprog.h"
#include "spi_sniffer.h"
#include "systick.h"
#include "usb_cdc.h"

#include <libopencm3/stm32/rcc.h>

static void update_status_led(void)
{
    uint32_t now = millis();
    mux_mode_t mode = mux_get_mode();

    if (mode == MUX_MODE_B) {
        /* Solid ON while Blue Pill owns the SPI bus (Programmer / serprog) */
        led_set(1);
        return;
    }

    if (mode == MUX_MODE_OFF) {
        /* Double-blink pattern when parked OFF (Hi-Z + Reset held) */
        uint32_t phase = now % 1000U;
        led_set((phase < 80U) || (phase >= 180U && phase < 260U));
        return;
    }

    /* Mode A: fast blink on recent SPI activity, slow heartbeat when idle */
    sniff_stats_t st;
    spi_sniffer_get_stats(&st);
    if (st.total_txns > 0U && (uint32_t)(now - st.last_activity_ms) < 200U) {
        led_set(((now / 50U) & 1U) != 0U);
    } else {
        led_set((now % 1000U) < 100U);
    }
}

int main(void)
{
    /* 8 MHz HSE crystal -> 72 MHz SYSCLK, 48 MHz USB clock, 72 MHz APB2, 36 MHz APB1 */
    rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);

    systick_init();
    led_init();
    spi_sniffer_init();
    cfg_store_init(); /* Load persisted settings from Flash before driving pins */
    mux_init();       /* Enters configured boot_mode cleanly */
    usb_cdc_init();   /* Pulses PA12 LOW for clean USB re-enumeration */
    serprog_init();
    cli_init();

    while (1) {
        usb_cdc_poll();

        /* Process binary flashrom serprog commands on Port 1 (/dev/ttyACM1) */
        serprog_poll();

        /* Process interactive CLI commands on Port 0 (/dev/ttyACM0) */
        cli_poll();

        /* Drain captured SPI transactions to Port 0 (bounded per loop so USB stays responsive) */
        sniff_txn_t txn;
        for (int i = 0; i < 4 && spi_sniffer_pop(&txn); i++) {
            jedec_emit_txn(&txn);
        }

        update_status_led();
    }

    return 0;
}
