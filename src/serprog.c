#include "serprog.h"
#include "config.h"
#include "mux_ctrl.h"
#include "spi_master.h"
#include "usb_cdc.h"

#include <stdbool.h>
#include <string.h>

/* flashrom serprog protocol opcodes (serprog-protocol.txt) */
#define S_ACK               0x06U
#define S_NAK               0x15U

#define S_CMD_NOP           0x00U
#define S_CMD_Q_IFACE       0x01U
#define S_CMD_Q_CMDMAP      0x02U
#define S_CMD_Q_PGMNAME     0x03U
#define S_CMD_Q_SERBUF      0x04U
#define S_CMD_Q_BUSTYPE     0x05U
#define S_CMD_SYNCNOP       0x10U
#define S_CMD_S_BUSTYPE     0x12U
#define S_CMD_O_SPIOP       0x13U
#define S_CMD_S_SPI_FREQ    0x14U
#define S_CMD_S_PIN_STATE   0x15U

#define BUS_SPI             (1U << 3)
#define SERPROG_IO_TIMEOUT  3000U

static serprog_stats_t s_stats;
static bool            s_auto_acquired = false;
static bool            s_prev_dtr = false;

static void send_u8(uint8_t b)
{
    usb_cdc_write_exact(CDC_PORT_SERPROG, &b, 1U, SERPROG_IO_TIMEOUT);
}

static bool ensure_bus_b(void)
{
    if (mux_get_mode() == MUX_MODE_B) {
        return true;
    }
    if (mux_get_auto_serprog()) {
        mux_set_mode(MUX_MODE_B);
        s_auto_acquired = true;
        if (mux_get_debug_events()) {
            usb_cdc_puts(CDC_PORT_CLI,
                         "\r\n[SERPROG] Auto-switch -> B (target in RESET, SPI1 Master active)\r\n");
        }
        return true;
    }
    if (mux_get_debug_events()) {
        usb_cdc_puts(CDC_PORT_CLI,
                     "\r\n[SERPROG] Rejected: MUX is in mode A (run 'mux b' or 'auto on')\r\n");
    }
    return false;
}

static void release_if_auto(const char *reason)
{
    if (s_auto_acquired) {
        s_auto_acquired = false;
        mux_set_mode(MUX_MODE_A);
        if (mux_get_debug_events()) {
            usb_cdc_printf(CDC_PORT_CLI,
                           "[SERPROG] %s -> Auto-switch -> A (ops=%lu tx=%luB rx=%luB)\r\n",
                           reason,
                           (unsigned long)s_stats.spi_ops,
                           (unsigned long)s_stats.bytes_written,
                           (unsigned long)s_stats.bytes_read);
        }
    }
}

static void handle_cmdmap(void)
{
    uint8_t resp[1 + 32];
    memset(resp, 0, sizeof(resp));
    resp[0] = S_ACK;

    /* Supported command bitmap (little-endian bit per opcode) */
    const uint8_t cmds[] = {
        S_CMD_NOP,
        S_CMD_Q_IFACE,
        S_CMD_Q_CMDMAP,
        S_CMD_Q_PGMNAME,
        S_CMD_Q_SERBUF,
        S_CMD_Q_BUSTYPE,
        S_CMD_SYNCNOP,
        S_CMD_S_BUSTYPE,
        S_CMD_O_SPIOP,
        S_CMD_S_SPI_FREQ,
        S_CMD_S_PIN_STATE,
    };
    for (size_t i = 0; i < sizeof(cmds); i++) {
        uint8_t c = cmds[i];
        resp[1 + (c >> 3)] |= (uint8_t)(1U << (c & 7U));
    }

    usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
}

static void handle_spiop(void)
{
    uint8_t hdr[6];
    if (!usb_cdc_read_exact(CDC_PORT_SERPROG, hdr, 6U, SERPROG_IO_TIMEOUT)) {
        s_stats.errors++;
        send_u8(S_NAK);
        return;
    }

    uint32_t slen = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) | ((uint32_t)hdr[2] << 16);
    uint32_t rlen = (uint32_t)hdr[3] | ((uint32_t)hdr[4] << 8) | ((uint32_t)hdr[5] << 16);

    if (!ensure_bus_b()) {
        /* Drain incoming slen payload so host stream stays synchronized */
        uint8_t discard[64];
        uint32_t rem = slen;
        while (rem > 0U) {
            size_t chunk = (rem > sizeof(discard)) ? sizeof(discard) : (size_t)rem;
            if (!usb_cdc_read_exact(CDC_PORT_SERPROG, discard, chunk, SERPROG_IO_TIMEOUT)) {
                break;
            }
            rem -= (uint32_t)chunk;
        }
        s_stats.errors++;
        send_u8(S_NAK);
        return;
    }

    uint8_t buf[64];
    spi_master_cs_low();

    /* Stream slen bytes from USB CDC1 -> SPI1 MOSI */
    uint32_t rem_w = slen;
    while (rem_w > 0U) {
        size_t chunk = (rem_w > sizeof(buf)) ? sizeof(buf) : (size_t)rem_w;
        if (!usb_cdc_read_exact(CDC_PORT_SERPROG, buf, chunk, SERPROG_IO_TIMEOUT)) {
            spi_master_cs_high();
            s_stats.errors++;
            send_u8(S_NAK);
            return;
        }
        spi_master_write_buf(buf, chunk);
        rem_w -= (uint32_t)chunk;
    }

    /* ACK immediately, then stream rlen bytes from SPI1 MISO -> USB CDC1 */
    send_u8(S_ACK);

    uint32_t rem_r = rlen;
    while (rem_r > 0U) {
        size_t chunk = (rem_r > sizeof(buf)) ? sizeof(buf) : (size_t)rem_r;
        spi_master_read_buf(buf, chunk);
        if (!usb_cdc_write_exact(CDC_PORT_SERPROG, buf, chunk, SERPROG_IO_TIMEOUT)) {
            s_stats.errors++;
            break;
        }
        rem_r -= (uint32_t)chunk;
    }

    spi_master_cs_high();

    s_stats.spi_ops++;
    s_stats.bytes_written += slen;
    s_stats.bytes_read += rlen;
}

static void handle_set_spi_freq(void)
{
    uint8_t p[4];
    if (!usb_cdc_read_exact(CDC_PORT_SERPROG, p, 4U, SERPROG_IO_TIMEOUT)) {
        s_stats.errors++;
        send_u8(S_NAK);
        return;
    }

    uint32_t req_hz = (uint32_t)p[0]
                    | ((uint32_t)p[1] << 8)
                    | ((uint32_t)p[2] << 16)
                    | ((uint32_t)p[3] << 24);
    if (req_hz == 0U) {
        /* serprog spec: 0 Hz is reserved and must be NAK'd */
        send_u8(S_NAK);
        return;
    }

    uint32_t actual = spi_master_set_freq(req_hz);
    uint8_t resp[5] = {
        S_ACK,
        (uint8_t)(actual & 0xFFU),
        (uint8_t)((actual >> 8) & 0xFFU),
        (uint8_t)((actual >> 16) & 0xFFU),
        (uint8_t)((actual >> 24) & 0xFFU),
    };
    usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
}

static void handle_set_pin_state(void)
{
    uint8_t state = 0;
    if (!usb_cdc_read_exact(CDC_PORT_SERPROG, &state, 1U, SERPROG_IO_TIMEOUT)) {
        s_stats.errors++;
        send_u8(S_NAK);
        return;
    }

    if (state != 0U) {
        if (!ensure_bus_b()) {
            send_u8(S_NAK);
            return;
        }
    } else {
        release_if_auto("flashrom finished");
    }
    send_u8(S_ACK);
}

void serprog_init(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
    s_auto_acquired = false;
    s_prev_dtr = false;
}

void serprog_poll(void)
{
    /* Safety net: if flashrom was aborted (Ctrl+C) and closed port, release Target */
    bool dtr = usb_cdc_dtr(CDC_PORT_SERPROG);
    if (s_prev_dtr && !dtr) {
        release_if_auto("Port closed");
    }
    s_prev_dtr = dtr;

    int ch = usb_cdc_getc(CDC_PORT_SERPROG);
    if (ch < 0) {
        return;
    }

    uint8_t cmd = (uint8_t)ch;
    switch (cmd) {
    case S_CMD_NOP:
        send_u8(S_ACK);
        break;

    case S_CMD_Q_IFACE: {
        const uint8_t resp[3] = { S_ACK, 0x01, 0x00 }; /* Interface v1 */
        usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
        break;
    }

    case S_CMD_Q_CMDMAP:
        handle_cmdmap();
        break;

    case S_CMD_Q_PGMNAME: {
        uint8_t resp[1 + 16];
        memset(resp, 0, sizeof(resp));
        resp[0] = S_ACK;
        memcpy(&resp[1], FW_NAME, sizeof(FW_NAME) < 16 ? sizeof(FW_NAME) : 15);
        usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
        break;
    }

    case S_CMD_Q_SERBUF: {
        uint8_t resp[3] = {
            S_ACK,
            (uint8_t)(CDC1_RX_BUF_SIZE & 0xFFU),
            (uint8_t)((CDC1_RX_BUF_SIZE >> 8) & 0xFFU),
        };
        usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
        break;
    }

    case S_CMD_Q_BUSTYPE: {
        const uint8_t resp[2] = { S_ACK, BUS_SPI };
        usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
        break;
    }

    case S_CMD_SYNCNOP: {
        const uint8_t resp[2] = { S_NAK, S_ACK };
        usb_cdc_write_exact(CDC_PORT_SERPROG, resp, sizeof(resp), SERPROG_IO_TIMEOUT);
        break;
    }

    case S_CMD_S_BUSTYPE: {
        uint8_t bus = 0;
        if (!usb_cdc_read_exact(CDC_PORT_SERPROG, &bus, 1U, SERPROG_IO_TIMEOUT)) {
            send_u8(S_NAK);
        } else if (bus & BUS_SPI) {
            send_u8(S_ACK);
        } else {
            send_u8(S_NAK);
        }
        break;
    }

    case S_CMD_O_SPIOP:
        handle_spiop();
        break;

    case S_CMD_S_SPI_FREQ:
        handle_set_spi_freq();
        break;

    case S_CMD_S_PIN_STATE:
        handle_set_pin_state();
        break;

    default:
        s_stats.errors++;
        send_u8(S_NAK);
        break;
    }
}

void serprog_get_stats(serprog_stats_t *out)
{
    *out = s_stats;
}
