#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    CDC_PORT_CLI = 0,       /* /dev/ttyACM0: Control CLI + Live SPI Sniffer */
    CDC_PORT_SERPROG = 1    /* /dev/ttyACM1: flashrom serprog programmer    */
} cdc_port_t;

void usb_cdc_init(void);
void usb_cdc_poll(void);

bool usb_cdc_is_configured(void);
bool usb_cdc_dtr(cdc_port_t port);

/* Non-blocking RX/TX helpers */
size_t usb_cdc_rx_available(cdc_port_t port);
int    usb_cdc_getc(cdc_port_t port);
size_t usb_cdc_read(cdc_port_t port, uint8_t *dst, size_t max_len);

size_t usb_cdc_tx_free(cdc_port_t port);
size_t usb_cdc_write(cdc_port_t port, const void *src, size_t len);
bool   usb_cdc_write_atomic(cdc_port_t port, const void *src, size_t len);
void   usb_cdc_puts(cdc_port_t port, const char *s);
void   usb_cdc_printf(cdc_port_t port, const char *fmt, ...)
       __attribute__((format(printf, 2, 3)));
bool   usb_cdc_printf_atomic(cdc_port_t port, const char *fmt, ...)
       __attribute__((format(printf, 2, 3)));
void   usb_cdc_flush(cdc_port_t port, uint32_t timeout_ms);

/* Blocking exact read/write for binary serprog protocol (polls USB internally) */
bool   usb_cdc_read_exact(cdc_port_t port, uint8_t *dst, size_t len, uint32_t timeout_ms);
bool   usb_cdc_write_exact(cdc_port_t port, const void *src, size_t len, uint32_t timeout_ms);

uint32_t usb_cdc_tx_drops(cdc_port_t port);

#endif /* USB_CDC_H */
