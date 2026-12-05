#ifndef SPI_MASTER_H
#define SPI_MASTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void     spi_master_enable(void);
void     spi_master_disable(void);
bool     spi_master_is_enabled(void);

/* Sets SPI1 clock <= req_hz (clamped to [281250, 18000000]); returns actual Hz */
uint32_t spi_master_set_freq(uint32_t req_hz);
uint32_t spi_master_get_freq(void);

/* Chip select control (PA4) */
void     spi_master_cs_low(void);
void     spi_master_cs_high(void);

/* Fast single-byte & buffer transfers */
uint8_t  spi_master_xfer_byte(uint8_t tx);
void     spi_master_write_buf(const uint8_t *buf, size_t len);
void     spi_master_read_buf(uint8_t *buf, size_t len);

/* Quick W25X40 / JEDEC NOR Flash diagnostic helpers (caller must be in Mode B) */
void     spi_master_read_jedec_id(uint8_t id[3]);
uint8_t  spi_master_read_sr1(void);

#endif /* SPI_MASTER_H */
