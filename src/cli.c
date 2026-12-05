#include "cli.h"
#include "cfg_store.h"
#include "config.h"
#include "jedec_decoder.h"
#include "mux_ctrl.h"
#include "serprog.h"
#include "spi_master.h"
#include "spi_sniffer.h"
#include "usb_cdc.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static char   s_line[CLI_LINE_MAX];
static size_t s_line_len = 0;
static bool   s_prev_dtr = false;
static bool   s_last_was_cr = false;

static void print_prompt(void)
{
    usb_cdc_puts(CDC_PORT_CLI, "spitap> ");
}

static void print_banner(void)
{
    usb_cdc_printf(CDC_PORT_CLI,
        "\r\n=== %s v%s (STM32F103 Blue Pill) ===\r\n"
        "Port 0 (this): Control CLI + SPI Sniffer (W25X40 JEDEC)\r\n"
        "Port 1 (ACM1): flashrom -p serprog:dev=/dev/ttyACM1 -c \"W25X40\"\r\n"
        "Type 'help' for commands.\r\n\r\n",
        FW_NAME, FW_VERSION);
    print_prompt();
}

static void print_help(void)
{
    usb_cdc_puts(CDC_PORT_CLI,
        "Commands:\r\n"
        "  status                  Show MUX, Reset, Sniffer, Serprog & Config status\r\n"
        "  mux a | b | off         Switch bus (a=Target/Sniff, b=Programmer, off=Hi-Z)\r\n"
        "  auto on | off           Auto-switch A<->B when flashrom runs on Port 1\r\n"
        "  debug on | off          Verbose [SERPROG] event messages on CLI Port 0\r\n"
        "  rst hold | release      Manually hold/release TARGET_RST (PB10)\r\n"
        "  rst pulse [ms]          Reset-pulse the target board (default 50ms)\r\n"
        "  rst delay <ms>          Settle delay after asserting RST before Bus B\r\n"
        "  rst pol low | high      Reset pin polarity (default: low Open-Drain)\r\n"
        "  sniff on | off          Enable/disable passive SPI sniffer in Mode A\r\n"
        "  sniff fmt decode|raw|quiet   Sniffer output format\r\n"
        "  sniff spi 0 | 3         Sniffer SPI mode (CPOL/CPHA 0 or 3)\r\n"
        "  sniff rdsr on | off     Filter out repetitive 0x05 RDSR polling\r\n"
        "  sniff stats | clear     Show or reset sniffer statistics\r\n"
        "  flash id                Read JEDEC ID + SR1 (requires Mode B)\r\n"
        "  flash probe             Temp switch -> B, read JEDEC ID, return -> A\r\n"
        "  freq <hz>               Set SPI1 Master clock (281250..18000000 Hz)\r\n"
        "  cfg show | save | load | reset   Manage persistent Flash configuration\r\n"
        "  cfg boot a | b | off    Set startup MUX mode on power-up\r\n"
        "  help                    Show this help\r\n");
}

static void print_cfg_show(void)
{
    cfg_info_t ci;
    cfg_store_get_info(&ci);

    usb_cdc_printf(CDC_PORT_CLI,
        "Persistent Config (Flash 0x%08lX):\r\n"
        "  Storage      : %s (slot=%u/%u, seq=%lu)%s\r\n"
        "  boot_mode    : %s\r\n"
        "  rst_pol      : %s\r\n"
        "  rst_delay    : %lu ms\r\n"
        "  auto_serprog : %s\r\n"
        "  debug_events : %s\r\n",
        (unsigned long)CFG_FLASH_PAGE_ADDR,
        ci.has_saved ? "SAVED" : "DEFAULTS (not saved yet)",
        (unsigned)ci.slot_index,
        (unsigned)ci.total_slots,
        (unsigned long)ci.seq,
        ci.dirty ? " [UNSAVED CHANGES]" : "",
        mux_mode_name(mux_get_boot_mode()),
        mux_rst_is_active_high() ? "high (Push-Pull)" : "low (Open-Drain)",
        (unsigned long)mux_rst_get_settle_ms(),
        mux_get_auto_serprog() ? "on" : "off",
        mux_get_debug_events() ? "on" : "off");

    usb_cdc_printf(CDC_PORT_CLI,
        "  sniff        : %s (spi=%u, fmt=%s, rdsr_filter=%s)\r\n"
        "  spi_freq     : %lu Hz\r\n",
        mux_get_sniff_enabled() ? "on" : "off",
        (unsigned)spi_sniffer_get_spi_mode(),
        jedec_format_name(jedec_get_format()),
        jedec_get_filter_rdsr() ? "on" : "off",
        (unsigned long)spi_master_get_freq());
}

static void print_status(void)
{
    sniff_stats_t st;
    serprog_stats_t sp;
    cfg_info_t ci;
    spi_sniffer_get_stats(&st);
    serprog_get_stats(&sp);
    cfg_store_get_info(&ci);

    usb_cdc_printf(CDC_PORT_CLI,
        "MUX Mode     : %s (boot=%s)\r\n"
        "Auto Serprog : %s | Debug Events: %s\r\n"
        "TARGET_RST   : %s (polarity=%s, settle=%lums)\r\n"
        "SPI1 Master  : %s (%lu Hz)\r\n"
        "Sniffer      : %s (want=%s, mode=SPI%u, fmt=%s, hide_rdsr=%s)\r\n",
        mux_mode_name(mux_get_mode()),
        mux_mode_name(mux_get_boot_mode()),
        mux_get_auto_serprog() ? "ON" : "OFF",
        mux_get_debug_events() ? "ON" : "OFF",
        mux_rst_is_held() ? "HELD (in reset)" : "RELEASED (running)",
        mux_rst_is_active_high() ? "active-HIGH" : "active-LOW OD",
        (unsigned long)mux_rst_get_settle_ms(),
        spi_master_is_enabled() ? "ENABLED" : "HI-Z",
        (unsigned long)spi_master_get_freq(),
        spi_sniffer_is_running() ? "RUNNING" : "STOPPED",
        mux_get_sniff_enabled() ? "ON" : "OFF",
        (unsigned)spi_sniffer_get_spi_mode(),
        jedec_format_name(jedec_get_format()),
        jedec_get_filter_rdsr() ? "ON" : "OFF");

    usb_cdc_printf(CDC_PORT_CLI,
        "Sniff Stats  : txns=%lu bytes=%lu dropped=%lu empty_cs=%lu resync=%lu\r\n"
        "Serprog Stats: ops=%lu tx=%luB rx=%luB err=%lu\r\n"
        "Config Flash : %s (slot=%u/%u, seq=%lu)%s\r\n"
        "USB CLI Drops: %lu B\r\n",
        (unsigned long)st.total_txns,
        (unsigned long)st.total_bytes,
        (unsigned long)st.dropped_txns,
        (unsigned long)st.empty_cs_pulses,
        (unsigned long)st.resync_skips,
        (unsigned long)sp.spi_ops,
        (unsigned long)sp.bytes_written,
        (unsigned long)sp.bytes_read,
        (unsigned long)sp.errors,
        ci.has_saved ? "saved" : "defaults",
        (unsigned)ci.slot_index,
        (unsigned)ci.total_slots,
        (unsigned long)ci.seq,
        ci.dirty ? " [MODIFIED - run 'cfg save']" : "",
        (unsigned long)usb_cdc_tx_drops(CDC_PORT_CLI));
}

static void print_flash_id(void)
{
    uint8_t id[3];
    spi_master_read_jedec_id(id);
    uint8_t sr1 = spi_master_read_sr1();

    usb_cdc_printf(CDC_PORT_CLI,
        "JEDEC ID : %02X %02X %02X -> %s\r\n"
        "Status R1: 0x%02X (BUSY=%u WEL=%u BP=%u SRP=%u)\r\n",
        id[0], id[1], id[2],
        jedec_lookup_chip(id[0], id[1], id[2]),
        sr1,
        (unsigned)(sr1 & 1U),
        (unsigned)((sr1 >> 1) & 1U),
        (unsigned)((sr1 >> 2) & 7U),
        (unsigned)((sr1 >> 7) & 1U));
}

static int tokenize(char *line, char *argv[], int max_args)
{
    int argc = 0;
    char *p = line;
    while (*p != '\0' && argc < max_args) {
        while (*p != '\0' && isspace((unsigned char)*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p)) {
            *p = (char)tolower((unsigned char)*p);
            p++;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    return argc;
}

static void execute_line(char *line)
{
    char *argv[6];
    int argc = tokenize(line, argv, 6);
    if (argc == 0) {
        return;
    }

    const char *cmd = argv[0];

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
    } else if (strcmp(cmd, "status") == 0 || strcmp(cmd, "st") == 0) {
        print_status();
    } else if (strcmp(cmd, "mux") == 0) {
        if (argc < 2) {
            usb_cdc_printf(CDC_PORT_CLI, "Current MUX mode: %s\r\n",
                           mux_mode_name(mux_get_mode()));
        } else if (strcmp(argv[1], "a") == 0) {
            mux_set_mode(MUX_MODE_A);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> MUX A (Target active, Blue Pill Hi-Z + Sniffer)\r\n");
        } else if (strcmp(argv[1], "b") == 0) {
            mux_set_mode(MUX_MODE_B);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> MUX B (Target held in RESET, SPI1 Master/Serprog active)\r\n");
        } else if (strcmp(argv[1], "off") == 0) {
            mux_set_mode(MUX_MODE_OFF);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> MUX OFF (SPI Hi-Z, Target held in RESET)\r\n");
        } else {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: mux a | b | off\r\n");
        }
    } else if (strcmp(cmd, "auto") == 0) {
        if (argc >= 2 && strcmp(argv[1], "on") == 0) {
            mux_set_auto_serprog(true);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Auto serprog switching ON\r\n");
        } else if (argc >= 2 && strcmp(argv[1], "off") == 0) {
            mux_set_auto_serprog(false);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Auto serprog switching OFF (manual 'mux b' required)\r\n");
        } else {
            usb_cdc_printf(CDC_PORT_CLI, "Auto serprog: %s (usage: auto on|off)\r\n",
                           mux_get_auto_serprog() ? "ON" : "OFF");
        }
    } else if (strcmp(cmd, "rst") == 0) {
        if (argc < 2) {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: rst hold|release|pulse [ms]|delay <ms>|pol low|high\r\n");
        } else if (strcmp(argv[1], "hold") == 0) {
            mux_rst_hold();
            usb_cdc_puts(CDC_PORT_CLI, "OK -> TARGET_RST held\r\n");
        } else if (strcmp(argv[1], "release") == 0) {
            mux_rst_release();
            usb_cdc_puts(CDC_PORT_CLI, "OK -> TARGET_RST released\r\n");
        } else if (strcmp(argv[1], "pulse") == 0) {
            uint32_t ms = (argc >= 3) ? (uint32_t)strtoul(argv[2], NULL, 10) : DEFAULT_RST_PULSE_MS;
            if (ms == 0U || ms > 5000U) {
                ms = DEFAULT_RST_PULSE_MS;
            }
            usb_cdc_printf(CDC_PORT_CLI, "Pulsing TARGET_RST for %lu ms...\r\n", (unsigned long)ms);
            mux_rst_pulse(ms);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Target reset complete\r\n");
        } else if (strcmp(argv[1], "delay") == 0 && argc >= 3) {
            uint32_t ms = (uint32_t)strtoul(argv[2], NULL, 10);
            mux_rst_set_settle_ms(ms);
            usb_cdc_printf(CDC_PORT_CLI, "OK -> RST settle delay = %lu ms\r\n",
                           (unsigned long)mux_rst_get_settle_ms());
        } else if (strcmp(argv[1], "pol") == 0 && argc >= 3) {
            if (strcmp(argv[2], "low") == 0) {
                mux_rst_set_active_high(false);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> TARGET_RST active-LOW (Open-Drain)\r\n");
            } else if (strcmp(argv[2], "high") == 0) {
                mux_rst_set_active_high(true);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> TARGET_RST active-HIGH (Push-Pull)\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: rst pol low | high\r\n");
            }
        } else {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: rst hold|release|pulse [ms]|delay <ms>|pol low|high\r\n");
        }
    } else if (strcmp(cmd, "sniff") == 0) {
        if (argc < 2) {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: sniff on|off|fmt|spi|rdsr|stats|clear\r\n");
        } else if (strcmp(argv[1], "on") == 0) {
            mux_set_sniff_enabled(true);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer ENABLED\r\n");
        } else if (strcmp(argv[1], "off") == 0) {
            mux_set_sniff_enabled(false);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer DISABLED\r\n");
        } else if (strcmp(argv[1], "fmt") == 0 && argc >= 3) {
            if (strcmp(argv[2], "decode") == 0) {
                jedec_set_format(SNIFF_FMT_DECODE);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer format: decode\r\n");
            } else if (strcmp(argv[2], "raw") == 0) {
                jedec_set_format(SNIFF_FMT_RAW);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer format: raw\r\n");
            } else if (strcmp(argv[2], "quiet") == 0) {
                jedec_set_format(SNIFF_FMT_QUIET);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer format: quiet (count only)\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: sniff fmt decode | raw | quiet\r\n");
            }
        } else if (strcmp(argv[1], "spi") == 0 && argc >= 3) {
            if (strcmp(argv[2], "0") == 0) {
                spi_sniffer_set_spi_mode(SNIFF_SPI_MODE0);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer SPI Mode 0 (CPOL=0 CPHA=0)\r\n");
            } else if (strcmp(argv[2], "3") == 0) {
                spi_sniffer_set_spi_mode(SNIFF_SPI_MODE3);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer SPI Mode 3 (CPOL=1 CPHA=1)\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: sniff spi 0 | 3\r\n");
            }
        } else if (strcmp(argv[1], "rdsr") == 0 && argc >= 3) {
            if (strcmp(argv[2], "on") == 0) {
                jedec_set_filter_rdsr(true);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Hiding repetitive 0x05 RDSR polls\r\n");
            } else if (strcmp(argv[2], "off") == 0) {
                jedec_set_filter_rdsr(false);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Showing 0x05 RDSR polls\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: sniff rdsr on | off\r\n");
            }
        } else if (strcmp(argv[1], "stats") == 0) {
            sniff_stats_t st;
            spi_sniffer_get_stats(&st);
            usb_cdc_printf(CDC_PORT_CLI,
                "Sniffer stats: txns=%lu bytes=%lu dropped=%lu empty_cs=%lu resync=%lu\r\n",
                (unsigned long)st.total_txns,
                (unsigned long)st.total_bytes,
                (unsigned long)st.dropped_txns,
                (unsigned long)st.empty_cs_pulses,
                (unsigned long)st.resync_skips);
        } else if (strcmp(argv[1], "clear") == 0) {
            spi_sniffer_clear();
            spi_sniffer_reset_stats();
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Sniffer queue & stats cleared\r\n");
        } else {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: sniff on|off|fmt|spi|rdsr|stats|clear\r\n");
        }
    } else if (strcmp(cmd, "flash") == 0) {
        if (argc >= 2 && strcmp(argv[1], "id") == 0) {
            if (mux_get_mode() != MUX_MODE_B) {
                usb_cdc_puts(CDC_PORT_CLI,
                    "Error: MUX must be in mode B (run 'mux b' or 'flash probe')\r\n");
            } else {
                print_flash_id();
            }
        } else if (argc >= 2 && strcmp(argv[1], "probe") == 0) {
            mux_mode_t prev = mux_get_mode();
            mux_set_mode(MUX_MODE_B);
            print_flash_id();
            mux_set_mode(prev);
        } else {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: flash id | probe\r\n");
        }
    } else if (strcmp(cmd, "freq") == 0) {
        if (argc < 2) {
            usb_cdc_printf(CDC_PORT_CLI, "SPI1 Master freq: %lu Hz\r\n",
                           (unsigned long)spi_master_get_freq());
        } else {
            uint32_t req = (uint32_t)strtoul(argv[1], NULL, 10);
            if (req == 0U) {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: freq <hz> (e.g. freq 9000000)\r\n");
            } else {
                uint32_t actual = spi_master_set_freq(req);
                usb_cdc_printf(CDC_PORT_CLI, "OK -> SPI1 Master freq = %lu Hz\r\n",
                               (unsigned long)actual);
            }
        }
    } else if (strcmp(cmd, "debug") == 0) {
        if (argc >= 2 && strcmp(argv[1], "on") == 0) {
            mux_set_debug_events(true);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Debug event logs ON\r\n");
        } else if (argc >= 2 && strcmp(argv[1], "off") == 0) {
            mux_set_debug_events(false);
            usb_cdc_puts(CDC_PORT_CLI, "OK -> Debug event logs OFF\r\n");
        } else {
            usb_cdc_printf(CDC_PORT_CLI, "Debug events: %s (usage: debug on|off)\r\n",
                           mux_get_debug_events() ? "ON" : "OFF");
        }
    } else if (strcmp(cmd, "cfg") == 0) {
        if (argc < 2 || strcmp(argv[1], "show") == 0) {
            print_cfg_show();
        } else if (strcmp(argv[1], "save") == 0) {
            cfg_save_result_t res = cfg_store_save();
            cfg_info_t ci;
            cfg_store_get_info(&ci);
            if (res == CFG_SAVE_OK) {
                usb_cdc_printf(CDC_PORT_CLI,
                    "OK -> Saved to Flash (slot=%u/%u, seq=%lu)\r\n",
                    (unsigned)ci.slot_index, (unsigned)ci.total_slots,
                    (unsigned long)ci.seq);
            } else if (res == CFG_SAVE_UNCHANGED) {
                usb_cdc_puts(CDC_PORT_CLI, "OK -> No changes to save\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "ERROR -> Flash write/verify failed\r\n");
            }
        } else if (strcmp(argv[1], "load") == 0) {
            bool from_flash = cfg_store_load();
            if (from_flash) {
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Reloaded saved configuration from Flash\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "OK -> No saved config in Flash; restored defaults\r\n");
            }
        } else if (strcmp(argv[1], "reset") == 0) {
            if (cfg_store_reset()) {
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Flash config erased and factory defaults restored\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "ERROR -> Flash erase failed (defaults applied in RAM)\r\n");
            }
        } else if (strcmp(argv[1], "boot") == 0 && argc >= 3) {
            if (strcmp(argv[2], "a") == 0) {
                mux_set_boot_mode(MUX_MODE_A);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Boot mode = A (run 'cfg save' to persist)\r\n");
            } else if (strcmp(argv[2], "b") == 0) {
                mux_set_boot_mode(MUX_MODE_B);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Boot mode = B (run 'cfg save' to persist)\r\n");
            } else if (strcmp(argv[2], "off") == 0) {
                mux_set_boot_mode(MUX_MODE_OFF);
                usb_cdc_puts(CDC_PORT_CLI, "OK -> Boot mode = OFF (run 'cfg save' to persist)\r\n");
            } else {
                usb_cdc_puts(CDC_PORT_CLI, "Usage: cfg boot a | b | off\r\n");
            }
        } else {
            usb_cdc_puts(CDC_PORT_CLI, "Usage: cfg show | save | load | reset | boot a|b|off\r\n");
        }
    } else {
        usb_cdc_printf(CDC_PORT_CLI, "Unknown command '%s'. Type 'help'.\r\n", cmd);
    }
}

void cli_init(void)
{
    s_line_len = 0;
    s_prev_dtr = false;
    s_last_was_cr = false;
}

void cli_poll(void)
{
    bool dtr = usb_cdc_dtr(CDC_PORT_CLI);
    if (dtr && !s_prev_dtr) {
        print_banner();
    }
    s_prev_dtr = dtr;

    int ch;
    while ((ch = usb_cdc_getc(CDC_PORT_CLI)) >= 0) {
        char c = (char)ch;

        if (c == '\n' && s_last_was_cr) {
            s_last_was_cr = false;
            continue;
        }
        s_last_was_cr = (c == '\r');

        if (c == '\r' || c == '\n') {
            usb_cdc_puts(CDC_PORT_CLI, "\r\n");
            s_line[s_line_len] = '\0';
            execute_line(s_line);
            s_line_len = 0;
            print_prompt();
        } else if (c == '\b' || c == 0x7F) {
            if (s_line_len > 0U) {
                s_line_len--;
                usb_cdc_puts(CDC_PORT_CLI, "\b \b");
            }
        } else if (c >= 0x20 && c < 0x7F) {
            if (s_line_len < CLI_LINE_MAX - 1U) {
                s_line[s_line_len++] = c;
                usb_cdc_write(CDC_PORT_CLI, &c, 1U);
            }
        }
    }
}
