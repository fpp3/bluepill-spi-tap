#include "jedec_decoder.h"
#include "usb_cdc.h"

#include <stdio.h>

static sniff_fmt_t s_fmt = SNIFF_FMT_DECODE;
static bool        s_filter_rdsr = false;

void jedec_set_format(sniff_fmt_t fmt)
{
    s_fmt = fmt;
}

sniff_fmt_t jedec_get_format(void)
{
    return s_fmt;
}

const char *jedec_format_name(sniff_fmt_t fmt)
{
    switch (fmt) {
    case SNIFF_FMT_DECODE: return "decode";
    case SNIFF_FMT_RAW:    return "raw";
    case SNIFF_FMT_QUIET:  return "quiet";
    default:               return "unknown";
    }
}

void jedec_set_filter_rdsr(bool enable)
{
    s_filter_rdsr = enable;
}

bool jedec_get_filter_rdsr(void)
{
    return s_filter_rdsr;
}

const char *jedec_lookup_chip(uint8_t mfr, uint8_t mem_type, uint8_t cap)
{
    if (mfr == 0xEF) { /* Winbond */
        if (mem_type == 0x30) {
            switch (cap) {
            case 0x11: return "Winbond W25X10 (128 KB)";
            case 0x12: return "Winbond W25X20 (256 KB)";
            case 0x13: return "Winbond W25X40 (512 KB)";
            case 0x14: return "Winbond W25X80 (1 MB)";
            case 0x15: return "Winbond W25X16 (2 MB)";
            case 0x16: return "Winbond W25X32 (4 MB)";
            case 0x17: return "Winbond W25X64 (8 MB)";
            default:   return "Winbond W25Xxx";
            }
        }
        if (mem_type == 0x40) {
            switch (cap) {
            case 0x13: return "Winbond W25Q40 (512 KB)";
            case 0x14: return "Winbond W25Q80 (1 MB)";
            case 0x15: return "Winbond W25Q16 (2 MB)";
            case 0x16: return "Winbond W25Q32 (4 MB)";
            case 0x17: return "Winbond W25Q64 (8 MB)";
            case 0x18: return "Winbond W25Q128 (16 MB)";
            default:   return "Winbond W25Qxx";
            }
        }
        return "Winbond SPI Flash";
    }
    if (mfr == 0xC2) return "Macronix MX25xx";
    if (mfr == 0x20) return "Micron/ST M25P/N25Q";
    if (mfr == 0xBF) return "SST/Microchip SST25xx";
    if (mfr == 0xC8) return "GigaDevice GD25xx";
    if (mfr == 0x1C) return "EON EN25xx";
    if (mfr == 0xFF && mem_type == 0xFF && cap == 0xFF) {
        return "NONE (bus floating / MISO stuck HIGH)";
    }
    if (mfr == 0x00 && mem_type == 0x00 && cap == 0x00) {
        return "NONE (MISO stuck LOW / target contention?)";
    }
    return "Unknown JEDEC SPI Flash";
}

static size_t append_hex_preview(char *dst, size_t max_len,
                                 const uint8_t *data, uint8_t start,
                                 uint8_t avail, uint8_t max_bytes)
{
    size_t pos = 0;
    if (start >= avail) {
        return 0;
    }
    uint8_t count = avail - start;
    if (count > max_bytes) {
        count = max_bytes;
    }
    for (uint8_t i = 0; i < count; i++) {
        int n = snprintf(dst + pos, max_len - pos, "%s%02X",
                         (i == 0) ? "" : " ", data[start + i]);
        if (n <= 0 || (size_t)n >= max_len - pos) {
            break;
        }
        pos += (size_t)n;
    }
    if ((avail - start) > max_bytes && pos + 4 < max_len) {
        pos += (size_t)snprintf(dst + pos, max_len - pos, "...");
    }
    return pos;
}

static uint32_t decode_addr24(const uint8_t *m)
{
    return ((uint32_t)m[1] << 16) | ((uint32_t)m[2] << 8) | (uint32_t)m[3];
}

static void emit_raw(const sniff_txn_t *txn)
{
    char line[192];
    int pos = snprintf(line, sizeof(line), "[%lu.%03lu] len=%lu%s MOSI:",
                       (unsigned long)(txn->timestamp_ms / 1000U),
                       (unsigned long)(txn->timestamp_ms % 1000U),
                       (unsigned long)txn->total_len,
                       txn->truncated ? "+" : "");
    if (pos > 0 && (size_t)pos < sizeof(line)) {
        pos += (int)append_hex_preview(line + pos, sizeof(line) - (size_t)pos,
                                       txn->mosi, 0, txn->captured_len, 16);
    }
    if (txn->miso_captured_len > 0 && pos > 0 && (size_t)pos + 8 < sizeof(line)) {
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, " | MISO:");
        pos += (int)append_hex_preview(line + pos, sizeof(line) - (size_t)pos,
                                       txn->miso, 0, txn->miso_captured_len, 16);
    }
    if (pos > 0 && (size_t)pos + 3 < sizeof(line)) {
        line[pos++] = '\r';
        line[pos++] = '\n';
        line[pos] = '\0';
    }
    usb_cdc_write_atomic(CDC_PORT_CLI, line, (size_t)pos);
}

static void emit_decoded(const sniff_txn_t *txn)
{
    if (txn->captured_len == 0) {
        return;
    }

    uint8_t op = txn->mosi[0];
    if (s_filter_rdsr && op == 0x05) {
        return;
    }

    char hex[64];
    hex[0] = '\0';

    unsigned long sec = (unsigned long)(txn->timestamp_ms / 1000U);
    unsigned long ms  = (unsigned long)(txn->timestamp_ms % 1000U);

    switch (op) {
    case 0x03: /* READ */
        if (txn->captured_len >= 4) {
            uint32_t addr = decode_addr24(txn->mosi);
            uint32_t data_len = (txn->total_len > 4U) ? (txn->total_len - 4U) : 0U;
            if (txn->miso_captured_len > 4U) {
                append_hex_preview(hex, sizeof(hex), txn->miso, 4,
                                   txn->miso_captured_len, 12);
                usb_cdc_printf_atomic(CDC_PORT_CLI,
                               "[%lu.%03lu] READ      @0x%06lX (%lu B) -> [%s]\r\n",
                               sec, ms, (unsigned long)addr,
                               (unsigned long)data_len, hex);
            } else {
                usb_cdc_printf_atomic(CDC_PORT_CLI,
                               "[%lu.%03lu] READ      @0x%06lX (%lu B)\r\n",
                               sec, ms, (unsigned long)addr,
                               (unsigned long)data_len);
            }
            return;
        }
        break;

    case 0x0B: /* FAST_READ */
    case 0x3B: /* DUAL_READ */
        if (txn->captured_len >= 4) {
            uint32_t addr = decode_addr24(txn->mosi);
            uint32_t data_len = (txn->total_len > 5U) ? (txn->total_len - 5U) : 0U;
            const char *name = (op == 0x0B) ? "FAST_READ" : "DUAL_READ";
            if (txn->miso_captured_len > 5U) {
                append_hex_preview(hex, sizeof(hex), txn->miso, 5,
                                   txn->miso_captured_len, 12);
                usb_cdc_printf_atomic(CDC_PORT_CLI,
                               "[%lu.%03lu] %-9s @0x%06lX (%lu B) -> [%s]\r\n",
                               sec, ms, name, (unsigned long)addr,
                               (unsigned long)data_len, hex);
            } else {
                usb_cdc_printf_atomic(CDC_PORT_CLI,
                               "[%lu.%03lu] %-9s @0x%06lX (%lu B)\r\n",
                               sec, ms, name, (unsigned long)addr,
                               (unsigned long)data_len);
            }
            return;
        }
        break;

    case 0x02: /* Page Program */
        if (txn->captured_len >= 4) {
            uint32_t addr = decode_addr24(txn->mosi);
            uint32_t data_len = (txn->total_len > 4U) ? (txn->total_len - 4U) : 0U;
            append_hex_preview(hex, sizeof(hex), txn->mosi, 4,
                               txn->captured_len, 12);
            usb_cdc_printf_atomic(CDC_PORT_CLI,
                           "[%lu.%03lu] PAGE_PROG @0x%06lX (%lu B) <- [%s]\r\n",
                           sec, ms, (unsigned long)addr,
                           (unsigned long)data_len, hex);
            return;
        }
        break;

    case 0x20: /* Sector Erase 4K */
    case 0x52: /* Block Erase 32K */
    case 0xD8: /* Block Erase 64K */
        if (txn->captured_len >= 4) {
            const char *name = (op == 0x20) ? "ERASE_4K " :
                               (op == 0x52) ? "ERASE_32K" : "ERASE_64K";
            usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] %s @0x%06lX\r\n",
                           sec, ms, name, (unsigned long)decode_addr24(txn->mosi));
            return;
        }
        break;

    case 0x06:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] WREN\r\n", sec, ms);
        return;

    case 0x04:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] WRDI\r\n", sec, ms);
        return;

    case 0x05:
        if (txn->miso_captured_len >= 2) {
            uint8_t sr = txn->miso[1];
            usb_cdc_printf_atomic(CDC_PORT_CLI,
                           "[%lu.%03lu] RDSR      -> 0x%02X (BUSY=%u WEL=%u)\r\n",
                           sec, ms, sr, (unsigned)(sr & 1U), (unsigned)((sr >> 1) & 1U));
        } else {
            usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] RDSR      (%lu B)\r\n",
                           sec, ms, (unsigned long)txn->total_len);
        }
        return;

    case 0x01:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] WRSR      <- 0x%02X\r\n",
                       sec, ms, (txn->captured_len >= 2) ? txn->mosi[1] : 0U);
        return;

    case 0xC7:
    case 0x60:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] CHIP_ERASE\r\n", sec, ms);
        return;

    case 0x9F:
        if (txn->miso_captured_len >= 4) {
            usb_cdc_printf_atomic(CDC_PORT_CLI,
                           "[%lu.%03lu] JEDEC_ID  -> %02X %02X %02X (%s)\r\n",
                           sec, ms, txn->miso[1], txn->miso[2], txn->miso[3],
                           jedec_lookup_chip(txn->miso[1], txn->miso[2], txn->miso[3]));
        } else {
            usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] JEDEC_ID  (%lu B)\r\n",
                           sec, ms, (unsigned long)txn->total_len);
        }
        return;

    case 0x90:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] MFTR_DEV_ID (%lu B)\r\n",
                       sec, ms, (unsigned long)txn->total_len);
        return;

    case 0xAB:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] RES / WAKE (%lu B)\r\n",
                       sec, ms, (unsigned long)txn->total_len);
        return;

    case 0xB9:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] POWER_DOWN\r\n", sec, ms);
        return;

    case 0x4B:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] READ_UID  (%lu B)\r\n",
                       sec, ms, (unsigned long)txn->total_len);
        return;

    case 0x5A:
        usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] READ_SFDP (%lu B)\r\n",
                       sec, ms, (unsigned long)txn->total_len);
        return;

    default:
        break;
    }

    /* Fallback for unknown or short opcodes */
    append_hex_preview(hex, sizeof(hex), txn->mosi, 0, txn->captured_len, 12);
    usb_cdc_printf_atomic(CDC_PORT_CLI, "[%lu.%03lu] OP=0x%02X   (%lu B) MOSI:[%s]\r\n",
                   sec, ms, op, (unsigned long)txn->total_len, hex);
}

void jedec_emit_txn(const sniff_txn_t *txn)
{
    if (s_fmt == SNIFF_FMT_QUIET || !usb_cdc_is_configured()) {
        return;
    }
    if (s_fmt == SNIFF_FMT_RAW) {
        emit_raw(txn);
    } else {
        emit_decoded(txn);
    }
}
