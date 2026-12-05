#include "cfg_store.h"
#include "config.h"
#include "jedec_decoder.h"
#include "mux_ctrl.h"
#include "spi_master.h"
#include "spi_sniffer.h"

#include <stddef.h>
#include <string.h>

#include <libopencm3/stm32/flash.h>
#include <libopencm3/stm32/rcc.h>

#define CFG_MAGIC               0x54415043UL /* 'TAPC' (SPI-Tap Config) */
#define CFG_VERSION             1U
#define CFG_RECORD_SIZE         32U
#define CFG_SLOTS_PER_PAGE      (CFG_FLASH_PAGE_SIZE / CFG_RECORD_SIZE)

/* Bitmask for cfg_record_t.flags */
#define CFG_FLAG_RST_ACTIVE_HI  (1U << 0)
#define CFG_FLAG_AUTO_SERPROG   (1U << 1)
#define CFG_FLAG_SNIFF_ENABLED  (1U << 2)
#define CFG_FLAG_FILTER_RDSR    (1U << 3)
#define CFG_FLAG_DEBUG_EVENTS   (1U << 4)

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t spi_freq_hz;
    uint16_t rst_settle_ms;
    uint8_t  sniff_spi_mode;
    uint8_t  sniff_fmt;
    uint8_t  boot_mode;
    uint8_t  reserved[7];
    uint32_t seq;
    uint32_t crc32;
} cfg_record_t;

_Static_assert(sizeof(cfg_record_t) == CFG_RECORD_SIZE, "cfg_record_t must be 32 bytes");

static bool         s_has_saved = false;
static uint8_t      s_active_slot = 0;
static uint32_t     s_active_seq = 0;
static cfg_record_t s_baseline; /* Last loaded/saved snapshot for dirty detection */

static uint32_t crc32_calc(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = -(crc & 1UL);
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

static bool record_is_valid(const cfg_record_t *r)
{
    if (r->magic != CFG_MAGIC || r->version != CFG_VERSION) {
        return false;
    }
    uint32_t expected = crc32_calc((const uint8_t *)r, offsetof(cfg_record_t, crc32));
    return r->crc32 == expected;
}

static bool slot_is_erased(uint8_t slot)
{
    const uint32_t *p = (const uint32_t *)(CFG_FLASH_PAGE_ADDR + (uint32_t)slot * CFG_RECORD_SIZE);
    for (size_t i = 0; i < CFG_RECORD_SIZE / sizeof(uint32_t); i++) {
        if (p[i] != 0xFFFFFFFFUL) {
            return false;
        }
    }
    return true;
}

static void fill_defaults(cfg_record_t *r)
{
    memset(r, 0, sizeof(*r));
    r->magic = CFG_MAGIC;
    r->version = CFG_VERSION;
    r->flags = CFG_FLAG_AUTO_SERPROG | CFG_FLAG_SNIFF_ENABLED | CFG_FLAG_DEBUG_EVENTS;
    r->spi_freq_hz = DEFAULT_SPI_FREQ_HZ;
    r->rst_settle_ms = DEFAULT_RST_SETTLE_MS;
    r->sniff_spi_mode = (uint8_t)SNIFF_SPI_MODE0;
    r->sniff_fmt = (uint8_t)SNIFF_FMT_DECODE;
    r->boot_mode = (uint8_t)MUX_MODE_A;
}

static void capture_live(cfg_record_t *r)
{
    memset(r, 0, sizeof(*r));
    r->magic = CFG_MAGIC;
    r->version = CFG_VERSION;

    uint16_t flags = 0;
    if (mux_rst_is_active_high())  flags |= CFG_FLAG_RST_ACTIVE_HI;
    if (mux_get_auto_serprog())    flags |= CFG_FLAG_AUTO_SERPROG;
    if (mux_get_sniff_enabled())   flags |= CFG_FLAG_SNIFF_ENABLED;
    if (jedec_get_filter_rdsr())   flags |= CFG_FLAG_FILTER_RDSR;
    if (mux_get_debug_events())    flags |= CFG_FLAG_DEBUG_EVENTS;
    r->flags = flags;

    r->spi_freq_hz = spi_master_get_freq();
    r->rst_settle_ms = (uint16_t)mux_rst_get_settle_ms();
    r->sniff_spi_mode = (uint8_t)spi_sniffer_get_spi_mode();
    r->sniff_fmt = (uint8_t)jedec_get_format();
    r->boot_mode = (uint8_t)mux_get_boot_mode();
}

static bool records_equal_payload(const cfg_record_t *a, const cfg_record_t *b)
{
    return a->flags == b->flags
        && a->spi_freq_hz == b->spi_freq_hz
        && a->rst_settle_ms == b->rst_settle_ms
        && a->sniff_spi_mode == b->sniff_spi_mode
        && a->sniff_fmt == b->sniff_fmt
        && a->boot_mode == b->boot_mode;
}

static void apply_record(const cfg_record_t *r)
{
    mux_rst_set_active_high((r->flags & CFG_FLAG_RST_ACTIVE_HI) != 0U);
    mux_rst_set_settle_ms(r->rst_settle_ms);
    mux_set_auto_serprog((r->flags & CFG_FLAG_AUTO_SERPROG) != 0U);
    mux_set_sniff_enabled((r->flags & CFG_FLAG_SNIFF_ENABLED) != 0U);
    mux_set_debug_events((r->flags & CFG_FLAG_DEBUG_EVENTS) != 0U);

    uint8_t bm = r->boot_mode;
    if (bm != (uint8_t)MUX_MODE_OFF && bm != (uint8_t)MUX_MODE_A && bm != (uint8_t)MUX_MODE_B) {
        bm = (uint8_t)MUX_MODE_A;
    }
    mux_set_boot_mode((mux_mode_t)bm);

    uint32_t freq = (r->spi_freq_hz > 0U) ? r->spi_freq_hz : DEFAULT_SPI_FREQ_HZ;
    (void)spi_master_set_freq(freq);

    sniff_spi_mode_t sm = (r->sniff_spi_mode == (uint8_t)SNIFF_SPI_MODE3)
                              ? SNIFF_SPI_MODE3
                              : SNIFF_SPI_MODE0;
    spi_sniffer_set_spi_mode(sm);

    sniff_fmt_t fmt = SNIFF_FMT_DECODE;
    if (r->sniff_fmt == (uint8_t)SNIFF_FMT_RAW) {
        fmt = SNIFF_FMT_RAW;
    } else if (r->sniff_fmt == (uint8_t)SNIFF_FMT_QUIET) {
        fmt = SNIFF_FMT_QUIET;
    }
    jedec_set_format(fmt);
    jedec_set_filter_rdsr((r->flags & CFG_FLAG_FILTER_RDSR) != 0U);
}

static bool scan_latest_record(cfg_record_t *out, uint8_t *out_slot)
{
    bool found = false;
    uint32_t best_seq = 0;
    uint8_t best_slot = 0;

    for (uint8_t slot = 0; slot < CFG_SLOTS_PER_PAGE; slot++) {
        const cfg_record_t *cand =
            (const cfg_record_t *)(CFG_FLASH_PAGE_ADDR + (uint32_t)slot * CFG_RECORD_SIZE);
        if (!record_is_valid(cand)) {
            continue;
        }
        if (!found || cand->seq > best_seq) {
            found = true;
            best_seq = cand->seq;
            best_slot = slot;
            *out = *cand;
        }
    }

    if (found) {
        *out_slot = best_slot;
    }
    return found;
}

static void flash_prepare_write(bool *was_sniffing)
{
    *was_sniffing = spi_sniffer_is_running();
    if (*was_sniffing) {
        spi_sniffer_stop();
    }

    /* STM32F103 PM0075: HSI must be ON for internal Flash erase/program */
    rcc_osc_on(RCC_HSI);
    rcc_wait_for_osc_ready(RCC_HSI);

    flash_unlock();
    flash_clear_status_flags();
}

static void flash_finish_write(bool was_sniffing)
{
    flash_lock();
    if (was_sniffing) {
        spi_sniffer_start();
    }
}

void cfg_store_init(void)
{
    cfg_record_t rec;
    uint8_t slot = 0;

    if (scan_latest_record(&rec, &slot)) {
        s_has_saved = true;
        s_active_slot = slot;
        s_active_seq = rec.seq;
    } else {
        fill_defaults(&rec);
        s_has_saved = false;
        s_active_slot = 0;
        s_active_seq = 0;
    }

    apply_record(&rec);
    capture_live(&s_baseline);
}

bool cfg_store_is_dirty(void)
{
    cfg_record_t live;
    capture_live(&live);
    return !records_equal_payload(&live, &s_baseline);
}

cfg_save_result_t cfg_store_save(void)
{
    cfg_record_t live;
    capture_live(&live);

    if (s_has_saved && records_equal_payload(&live, &s_baseline)) {
        return CFG_SAVE_UNCHANGED;
    }

    /* Find an erased wear-leveling slot (avoid page erase on 31/32 writes) */
    int target_slot = -1;
    uint8_t start = s_has_saved ? (uint8_t)((s_active_slot + 1U) % CFG_SLOTS_PER_PAGE) : 0U;
    for (uint8_t i = 0; i < CFG_SLOTS_PER_PAGE; i++) {
        uint8_t cand = (uint8_t)((start + i) % CFG_SLOTS_PER_PAGE);
        if (slot_is_erased(cand)) {
            target_slot = (int)cand;
            break;
        }
    }

    live.seq = s_active_seq + 1U;
    live.crc32 = crc32_calc((const uint8_t *)&live, offsetof(cfg_record_t, crc32));

    bool was_sniffing = false;
    flash_prepare_write(&was_sniffing);

    bool need_erase = (target_slot < 0);
    if (need_erase) {
        flash_erase_page(CFG_FLASH_PAGE_ADDR);
        target_slot = 0;
    }

    uint32_t dst_addr = CFG_FLASH_PAGE_ADDR + (uint32_t)target_slot * CFG_RECORD_SIZE;
    const uint16_t *words = (const uint16_t *)&live;
    for (size_t i = 0; i < CFG_RECORD_SIZE / sizeof(uint16_t); i++) {
        flash_program_half_word(dst_addr + (uint32_t)(i * 2U), words[i]);
    }

    uint32_t sr = flash_get_status_flags();
    flash_finish_write(was_sniffing);

    if ((sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) != 0U) {
        return CFG_SAVE_ERROR;
    }
    if (memcmp((const void *)dst_addr, &live, sizeof(live)) != 0) {
        return CFG_SAVE_ERROR;
    }

    s_has_saved = true;
    s_active_slot = (uint8_t)target_slot;
    s_active_seq = live.seq;
    s_baseline = live;
    return CFG_SAVE_OK;
}

bool cfg_store_load(void)
{
    cfg_record_t rec;
    uint8_t slot = 0;

    if (scan_latest_record(&rec, &slot)) {
        s_has_saved = true;
        s_active_slot = slot;
        s_active_seq = rec.seq;
        apply_record(&rec);
        capture_live(&s_baseline);
        return true;
    }

    fill_defaults(&rec);
    s_has_saved = false;
    s_active_slot = 0;
    s_active_seq = 0;
    apply_record(&rec);
    capture_live(&s_baseline);
    return false;
}

bool cfg_store_reset(void)
{
    bool was_sniffing = false;
    flash_prepare_write(&was_sniffing);
    flash_erase_page(CFG_FLASH_PAGE_ADDR);
    uint32_t sr = flash_get_status_flags();
    flash_finish_write(was_sniffing);

    cfg_record_t def;
    fill_defaults(&def);
    apply_record(&def);
    capture_live(&s_baseline);

    s_has_saved = false;
    s_active_slot = 0;
    s_active_seq = 0;

    return ((sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0U) && slot_is_erased(0);
}

void cfg_store_get_info(cfg_info_t *out)
{
    out->has_saved = s_has_saved;
    out->dirty = cfg_store_is_dirty();
    out->slot_index = s_active_slot;
    out->total_slots = CFG_SLOTS_PER_PAGE;
    out->seq = s_active_seq;
}
