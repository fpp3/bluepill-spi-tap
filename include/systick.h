#ifndef SYSTICK_H
#define SYSTICK_H

#include <stdint.h>

void systick_init(void);
uint32_t millis(void);
void delay_ms(uint32_t ms);

/* Onboard PC13 LED helpers (Active LOW on Blue Pill) */
void led_init(void);
void led_set(int on);
void led_toggle(void);

#endif /* SYSTICK_H */
