#include "systick.h"
#include "board_pins.h"
#include "config.h"

#include <libopencm3/cm3/systick.h>
#include <libopencm3/cm3/nvic.h>

static volatile uint32_t g_ms_ticks = 0;

void sys_tick_handler(void)
{
    g_ms_ticks++;
}

void systick_init(void)
{
    /* 72 MHz / 8 = 9 MHz -> reload 9000 - 1 => 1 kHz (1 ms tick) */
    systick_set_clocksource(STK_CSR_CLKSOURCE_AHB_DIV8);
    systick_set_reload((SYSCLK_HZ / 8U / 1000U) - 1U);
    systick_clear();
    nvic_set_priority(NVIC_SYSTICK_IRQ, 0x40);
    systick_interrupt_enable();
    systick_counter_enable();
}

uint32_t millis(void)
{
    return g_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = g_ms_ticks;
    while ((uint32_t)(g_ms_ticks - start) < ms) {
        __asm__ volatile("nop");
    }
}

void led_init(void)
{
    rcc_periph_clock_enable(RCC_GPIOC);
    gpio_set(LED_PORT, LED_PIN); /* OFF initially (Active LOW) */
    gpio_set_mode(LED_PORT, GPIO_MODE_OUTPUT_2_MHZ,
                  GPIO_CNF_OUTPUT_PUSHPULL, LED_PIN);
}

void led_set(int on)
{
    if (on) {
        gpio_clear(LED_PORT, LED_PIN);
    } else {
        gpio_set(LED_PORT, LED_PIN);
    }
}

void led_toggle(void)
{
    gpio_toggle(LED_PORT, LED_PIN);
}
