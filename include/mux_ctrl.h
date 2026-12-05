#ifndef MUX_CTRL_H
#define MUX_CTRL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MUX_MODE_OFF = 0,   /* SPI Hi-Z, Target held in Reset                 */
    MUX_MODE_A   = 1,   /* Target owns W25X40 (Blue Pill Hi-Z + Sniffer)  */
    MUX_MODE_B   = 2    /* Blue Pill owns W25X40 (serprog / SPI1 Master)  */
} mux_mode_t;

void        mux_init(void);
void        mux_set_mode(mux_mode_t mode);
mux_mode_t  mux_get_mode(void);
const char *mux_mode_name(mux_mode_t mode);

/* Target reset control (PB10) */
void        mux_rst_hold(void);
void        mux_rst_release(void);
void        mux_rst_pulse(uint32_t ms);
bool        mux_rst_is_held(void);

void        mux_rst_set_settle_ms(uint32_t ms);
uint32_t    mux_rst_get_settle_ms(void);
void        mux_rst_set_active_high(bool active_high);
bool        mux_rst_is_active_high(void);

/* Auto-switch to Mode B when flashrom opens serprog (Port 1) */
void        mux_set_auto_serprog(bool enable);
bool        mux_get_auto_serprog(void);

/* Whether sniffer auto-starts whenever entering Mode A */
void        mux_set_sniff_enabled(bool enable);
bool        mux_get_sniff_enabled(void);

/* Startup mode applied on boot (persisted via cfg_store) */
void        mux_set_boot_mode(mux_mode_t mode);
mux_mode_t  mux_get_boot_mode(void);

/* Verbose [SERPROG]/[MUX] event notifications on CLI Port 0 */
void        mux_set_debug_events(bool enable);
bool        mux_get_debug_events(void);

#endif /* MUX_CTRL_H */
