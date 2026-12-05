#ifndef CONFIG_H
#define CONFIG_H

#define FW_NAME                 "BluePill-SPITap"
#define FW_VERSION              "1.1.0"

/* System clock (STM32F103C8T6 8 MHz HSE -> 72 MHz PLL) */
#define SYSCLK_HZ               72000000UL
#define APB2_HZ                 72000000UL
#define APB1_HZ                 36000000UL

/* USB CDC ring buffer sizes (must be powers of two) */
#define CDC0_RX_BUF_SIZE        256U    /* CLI input */
#define CDC0_TX_BUF_SIZE        2048U   /* CLI + Sniffer log output */
#define CDC1_RX_BUF_SIZE        512U    /* flashrom serprog RX */
#define CDC1_TX_BUF_SIZE        512U    /* flashrom serprog TX */
#define USB_MAX_PACKET_SIZE     64U

/* SPI Sniffer capture & queue sizing (RAM budget friendly for 20 KB SRAM) */
#define SNIFF_CAPTURE_BYTES     32U     /* Header + payload preview bytes per CS txn */
#define SNIFF_QUEUE_SIZE        64U     /* Power of 2: 64 * ~76B = ~4.8 KB */

/* Default target reset settle timing */
#define DEFAULT_RST_SETTLE_MS   15U
#define DEFAULT_RST_PULSE_MS    50U

/* Default SPI Master frequency for serprog (9 MHz = 72 MHz / 8) */
#define DEFAULT_SPI_FREQ_HZ     9000000UL
#define MAX_SPI_FREQ_HZ         18000000UL

/* CLI line buffer */
#define CLI_LINE_MAX            128U

/* Persistent configuration storage (last 1 KB page of 64 KB STM32F103C8 Flash) */
#define CFG_FLASH_PAGE_ADDR     0x0800FC00UL
#define CFG_FLASH_PAGE_SIZE     1024U

#endif /* CONFIG_H */
