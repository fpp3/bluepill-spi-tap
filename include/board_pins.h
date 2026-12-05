#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/spi.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/cm3/nvic.h>

/*
 * ============================================================================
 * Blue Pill (STM32F103C8T6) Pinout — In-Circuit Serprog + Passive Sniffer
 * ============================================================================
 *
 * USB FS (Dual Virtual UART: /dev/ttyACM0 = CLI/Sniffer, /dev/ttyACM1 = serprog):
 *   PA11  -> USB_DM
 *   PA12  -> USB_DP (pulsed LOW at boot for host re-enumeration)
 *
 * SWD Debug (reserved, always free):
 *   PA13  -> SWDIO
 *   PA14  -> SWCLK
 *
 * Status LED:
 *   PC13  -> Onboard Blue Pill LED (Active LOW)
 *
 * Target Reset Control (Open-Drain, never drives 3.3V actively):
 *   PB10  -> TARGET_RST_N (connect to target MCU/SoC RESET pin)
 *
 * Optional External Bus-Switch Control (unused in direct in-circuit wiring,
 * ready if an external 74CB3Q3257 bus switch or relay is added):
 *   PB0   -> MUX_SEL  (0 = Bus A [Target], 1 = Bus B [Programmer])
 *   PB1   -> MUX_OE_N (0 = Enabled, 1 = Hi-Z isolated)
 *
 * SPI Flash Bus (connect in parallel to W25X40):
 *   PA4   -> S_CS   (SPI1_NSS + EXTI4 in Mode A; GPIO Push-Pull CS in Mode B)
 *   PA5   -> S_SCK  (Input Float in Mode A; SPI1_SCK AF_PP in Mode B)
 *   PA6   -> S_MISO (Input Float in Mode A; SPI1_MISO Input Float in Mode B)
 *   PA7   -> S_MOSI (Input Float in Mode A; SPI1_MOSI AF_PP in Mode B)
 *
 * Optional Full-Duplex MISO Sniffer Jumpers (on the Blue Pill itself):
 *   PB12  <- jumper to PA4 (S_CS   -> SPI2_NSS)
 *   PB13  <- jumper to PA5 (S_SCK  -> SPI2_SCK)
 *   PB15  <- jumper to PA6 (S_MISO -> SPI2_MOSI, Slave RX-Only input)
 *   (Without these 3 jumpers, MOSI commands/addresses are still captured normally.)
 */

/* Status LED (Active LOW) */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO13

/* USB D+ for software re-enumeration pulse */
#define USB_DP_PORT         GPIOA
#define USB_DP_PIN          GPIO12

/* Target Reset (Open-Drain) */
#define TARGET_RST_PORT     GPIOB
#define TARGET_RST_PIN      GPIO10

/* Optional External MUX Control (74CB3Q3257 / Relays) */
#define MUX_CTRL_PORT       GPIOB
#define MUX_SEL_PIN         GPIO0
#define MUX_OE_N_PIN        GPIO1

/* Primary SPI Bus (SPI1: Master in Mode B, MOSI Slave RX-Only in Mode A) */
#define SPI1_PORT           GPIOA
#define SPI1_CS_PIN         GPIO4
#define SPI1_SCK_PIN        GPIO5
#define SPI1_MISO_PIN       GPIO6
#define SPI1_MOSI_PIN       GPIO7
#define SPI1_ALL_PINS       (SPI1_CS_PIN | SPI1_SCK_PIN | SPI1_MISO_PIN | SPI1_MOSI_PIN)

/* CS EXTI for SPI transaction framing */
#define SNIFF_CS_EXTI       EXTI4
#define SNIFF_CS_IRQ        NVIC_EXTI4_IRQ

/* Secondary SPI Sniffer (SPI2: MISO Slave RX-Only in Mode A via jumpers) */
#define SPI2_PORT           GPIOB
#define SPI2_CS_PIN         GPIO12
#define SPI2_SCK_PIN        GPIO13
#define SPI2_MISO_PIN       GPIO14  /* Unused (kept floating) */
#define SPI2_MOSI_PIN       GPIO15  /* Connected to S_MISO! */
#define SPI2_SNIFF_PINS     (SPI2_CS_PIN | SPI2_SCK_PIN | SPI2_MOSI_PIN)

/* DMA1 Channels */
#define SNIFF_MOSI_DMA      DMA1
#define SNIFF_MOSI_DMA_CH   DMA_CHANNEL2  /* SPI1_RX */
#define SNIFF_MOSI_DMA_IRQ  NVIC_DMA1_CHANNEL2_IRQ

#define SNIFF_MISO_DMA      DMA1
#define SNIFF_MISO_DMA_CH   DMA_CHANNEL4  /* SPI2_RX */

#endif /* BOARD_PINS_H */
