#ifndef SPI_SNIFFER_H
#define SPI_SNIFFER_H

#include "config.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SNIFF_SPI_MODE0 = 0,    /* CPOL=0, CPHA=0 (standard W25X40 default) */
    SNIFF_SPI_MODE3 = 3     /* CPOL=1, CPHA=1 */
} sniff_spi_mode_t;

typedef struct {
    uint32_t timestamp_ms;
    uint32_t total_len;
    uint8_t  captured_len;
    uint8_t  miso_captured_len;
    uint8_t  truncated;
    uint8_t  reserved;
    uint8_t  mosi[SNIFF_CAPTURE_BYTES];
    uint8_t  miso[SNIFF_CAPTURE_BYTES];
} sniff_txn_t;

typedef struct {
    uint32_t total_txns;
    uint32_t total_bytes;
    uint32_t dropped_txns;
    uint32_t empty_cs_pulses;
    uint32_t resync_skips;
    uint32_t last_activity_ms;
} sniff_stats_t;

void spi_sniffer_init(void);
void spi_sniffer_start(void);
void spi_sniffer_stop(void);
bool spi_sniffer_is_running(void);

void             spi_sniffer_set_spi_mode(sniff_spi_mode_t mode);
sniff_spi_mode_t spi_sniffer_get_spi_mode(void);

/* Pop next captured transaction (lock-free consumer from main loop) */
bool spi_sniffer_pop(sniff_txn_t *out);
void spi_sniffer_clear(void);

void spi_sniffer_get_stats(sniff_stats_t *out);
void spi_sniffer_reset_stats(void);

#endif /* SPI_SNIFFER_H */
