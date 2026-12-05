#ifndef CFG_STORE_H
#define CFG_STORE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CFG_SAVE_OK        = 0,
    CFG_SAVE_UNCHANGED = 1,
    CFG_SAVE_ERROR     = 2
} cfg_save_result_t;

typedef struct {
    bool     has_saved;     /* True if a valid record exists in Flash */
    bool     dirty;         /* True if live settings differ from saved/defaults */
    uint8_t  slot_index;    /* Active slot (0..31) in the 1 KB Flash page */
    uint8_t  total_slots;   /* Total wear-leveling slots per page (32) */
    uint32_t seq;           /* Monotonic write sequence number */
} cfg_info_t;

/* Call at boot BEFORE mux_init() so persisted polarity/boot_mode apply glitch-free */
void              cfg_store_init(void);

cfg_save_result_t cfg_store_save(void);
bool              cfg_store_load(void);
bool              cfg_store_reset(void);
bool              cfg_store_is_dirty(void);
void              cfg_store_get_info(cfg_info_t *out);

#endif /* CFG_STORE_H */
