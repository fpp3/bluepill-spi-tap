#ifndef JEDEC_DECODER_H
#define JEDEC_DECODER_H

#include "spi_sniffer.h"

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    SNIFF_FMT_DECODE = 0,   /* Decoded W25X40/JEDEC commands + preview */
    SNIFF_FMT_RAW    = 1,   /* Raw hex MOSI + MISO dump                */
    SNIFF_FMT_QUIET  = 2    /* Count-only (no live USB printing)       */
} sniff_fmt_t;

void        jedec_set_format(sniff_fmt_t fmt);
sniff_fmt_t jedec_get_format(void);
const char *jedec_format_name(sniff_fmt_t fmt);

/* Optional filter to suppress repetitive 0x05 RDSR polling noise */
void        jedec_set_filter_rdsr(bool enable);
bool        jedec_get_filter_rdsr(void);

/* Format and emit a captured SPI transaction to CDC Port 0 (CLI/Sniffer) */
void        jedec_emit_txn(const sniff_txn_t *txn);

/* Decode W25X40 / JEDEC ID into human-readable string */
const char *jedec_lookup_chip(uint8_t mfr, uint8_t mem_type, uint8_t cap);

#endif /* JEDEC_DECODER_H */
