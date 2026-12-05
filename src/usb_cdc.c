#include "usb_cdc.h"
#include "board_pins.h"
#include "config.h"
#include "systick.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <libopencm3/stm32/desig.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/cdc.h>
#include <libopencm3/usb/usbd.h>

/* Endpoint addresses (PMA total = 64 BDT + 128 EP0 + 144 CDC0 + 144 CDC1 = 480 <= 512 B) */
#define EP_CDC0_OUT     0x01
#define EP_CDC0_IN      0x81
#define EP_CDC0_INT     0x82

#define EP_CDC1_OUT     0x03
#define EP_CDC1_IN      0x83
#define EP_CDC1_INT     0x84

/* Simple power-of-2 ring buffer */
typedef struct {
    uint8_t *buf;
    uint16_t mask;
    uint16_t head;
    uint16_t tail;
} ringbuf_t;

static inline uint16_t rb_count(const ringbuf_t *rb)
{
    return (uint16_t)(rb->head - rb->tail);
}

static inline uint16_t rb_free(const ringbuf_t *rb)
{
    return (uint16_t)((rb->mask + 1U) - rb_count(rb));
}

static inline void rb_clear(ringbuf_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
}

static inline bool rb_push(ringbuf_t *rb, uint8_t b)
{
    if (rb_free(rb) == 0U) {
        return false;
    }
    rb->buf[rb->head & rb->mask] = b;
    rb->head++;
    return true;
}

static inline bool rb_pop(ringbuf_t *rb, uint8_t *out)
{
    if (rb_count(rb) == 0U) {
        return false;
    }
    *out = rb->buf[rb->tail & rb->mask];
    rb->tail++;
    return true;
}

/* Static buffers */
static uint8_t s_cdc0_rx_mem[CDC0_RX_BUF_SIZE];
static uint8_t s_cdc0_tx_mem[CDC0_TX_BUF_SIZE];
static uint8_t s_cdc1_rx_mem[CDC1_RX_BUF_SIZE];
static uint8_t s_cdc1_tx_mem[CDC1_TX_BUF_SIZE];

typedef struct {
    uint8_t ep_out;
    uint8_t ep_in;
    ringbuf_t rx;
    ringbuf_t tx;
    bool tx_in_flight;
    bool tx_zlp_needed;
    bool rx_nak;
    bool dtr;
    uint32_t tx_drops;
    struct usb_cdc_line_coding coding;
} cdc_state_t;

static cdc_state_t s_ports[2] = {
    {
        .ep_out = EP_CDC0_OUT,
        .ep_in = EP_CDC0_IN,
        .rx = { s_cdc0_rx_mem, CDC0_RX_BUF_SIZE - 1U, 0, 0 },
        .tx = { s_cdc0_tx_mem, CDC0_TX_BUF_SIZE - 1U, 0, 0 },
        .coding = { 115200, USB_CDC_1_STOP_BITS, USB_CDC_NO_PARITY, 8 },
    },
    {
        .ep_out = EP_CDC1_OUT,
        .ep_in = EP_CDC1_IN,
        .rx = { s_cdc1_rx_mem, CDC1_RX_BUF_SIZE - 1U, 0, 0 },
        .tx = { s_cdc1_tx_mem, CDC1_TX_BUF_SIZE - 1U, 0, 0 },
        .coding = { 115200, USB_CDC_1_STOP_BITS, USB_CDC_NO_PARITY, 8 },
    },
};

static usbd_device *s_usbd = NULL;
static uint8_t s_usbd_ctrl_buf[256];
static bool s_usb_configured = false;
static char s_serial_str[25];

/* ============================================================================
 * USB Composite (Dual CDC ACM with IAD) Descriptors
 * ============================================================================
 */

static const struct usb_device_descriptor s_dev_desc = {
    .bLength = USB_DT_DEVICE_SIZE,
    .bDescriptorType = USB_DT_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0xEF,       /* Miscellaneous */
    .bDeviceSubClass = 0x02,    /* Common Class */
    .bDeviceProtocol = 0x01,    /* Interface Association Descriptor (IAD) */
    .bMaxPacketSize0 = 64,
    .idVendor = 0x1209,         /* pid.codes shared test/open-hardware VID */
    .idProduct = 0x0001,        /* Test PID (safe for private dev hardware) */
    .bcdDevice = 0x0110,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

/* --- CDC Port 0 (Interfaces 0 & 1): CLI & SPI Sniffer --- */

static const struct usb_endpoint_descriptor s_cdc0_comm_eps[] = {
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC0_INT,
        .bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
        .wMaxPacketSize = 16,
        .bInterval = 255,
    },
};

static const struct usb_endpoint_descriptor s_cdc0_data_eps[] = {
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC0_OUT,
        .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = USB_MAX_PACKET_SIZE,
        .bInterval = 1,
    },
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC0_IN,
        .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = USB_MAX_PACKET_SIZE,
        .bInterval = 1,
    },
};

static const struct {
    struct usb_cdc_header_descriptor header;
    struct usb_cdc_call_management_descriptor call_mgmt;
    struct usb_cdc_acm_descriptor acm;
    struct usb_cdc_union_descriptor cdc_union;
} __attribute__((packed)) s_cdc0_func_descs = {
    .header = {
        .bFunctionLength = sizeof(struct usb_cdc_header_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_HEADER,
        .bcdCDC = 0x0110,
    },
    .call_mgmt = {
        .bFunctionLength = sizeof(struct usb_cdc_call_management_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_CALL_MANAGEMENT,
        .bmCapabilities = 0,
        .bDataInterface = 1,
    },
    .acm = {
        .bFunctionLength = sizeof(struct usb_cdc_acm_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_ACM,
        .bmCapabilities = 0x02, /* Line Coding + Control Line State */
    },
    .cdc_union = {
        .bFunctionLength = sizeof(struct usb_cdc_union_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_UNION,
        .bControlInterface = 0,
        .bSubordinateInterface0 = 1,
    },
};

static const struct usb_iface_assoc_descriptor s_cdc0_iad = {
    .bLength = USB_DT_INTERFACE_ASSOCIATION_SIZE,
    .bDescriptorType = USB_DT_INTERFACE_ASSOCIATION,
    .bFirstInterface = 0,
    .bInterfaceCount = 2,
    .bFunctionClass = USB_CLASS_CDC,
    .bFunctionSubClass = USB_CDC_SUBCLASS_ACM,
    .bFunctionProtocol = USB_CDC_PROTOCOL_AT,
    .iFunction = 4,
};

static const struct usb_interface_descriptor s_cdc0_comm_iface[] = {
    {
        .bLength = USB_DT_INTERFACE_SIZE,
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 0,
        .bAlternateSetting = 0,
        .bNumEndpoints = 1,
        .bInterfaceClass = USB_CLASS_CDC,
        .bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
        .bInterfaceProtocol = USB_CDC_PROTOCOL_AT,
        .iInterface = 4,
        .endpoint = s_cdc0_comm_eps,
        .extra = &s_cdc0_func_descs,
        .extralen = sizeof(s_cdc0_func_descs),
    },
};

static const struct usb_interface_descriptor s_cdc0_data_iface[] = {
    {
        .bLength = USB_DT_INTERFACE_SIZE,
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 1,
        .bAlternateSetting = 0,
        .bNumEndpoints = 2,
        .bInterfaceClass = USB_CLASS_DATA,
        .bInterfaceSubClass = 0,
        .bInterfaceProtocol = 0,
        .iInterface = 4,
        .endpoint = s_cdc0_data_eps,
    },
};

/* --- CDC Port 1 (Interfaces 2 & 3): flashrom serprog --- */

static const struct usb_endpoint_descriptor s_cdc1_comm_eps[] = {
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC1_INT,
        .bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
        .wMaxPacketSize = 16,
        .bInterval = 255,
    },
};

static const struct usb_endpoint_descriptor s_cdc1_data_eps[] = {
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC1_OUT,
        .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = USB_MAX_PACKET_SIZE,
        .bInterval = 1,
    },
    {
        .bLength = USB_DT_ENDPOINT_SIZE,
        .bDescriptorType = USB_DT_ENDPOINT,
        .bEndpointAddress = EP_CDC1_IN,
        .bmAttributes = USB_ENDPOINT_ATTR_BULK,
        .wMaxPacketSize = USB_MAX_PACKET_SIZE,
        .bInterval = 1,
    },
};

static const struct {
    struct usb_cdc_header_descriptor header;
    struct usb_cdc_call_management_descriptor call_mgmt;
    struct usb_cdc_acm_descriptor acm;
    struct usb_cdc_union_descriptor cdc_union;
} __attribute__((packed)) s_cdc1_func_descs = {
    .header = {
        .bFunctionLength = sizeof(struct usb_cdc_header_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_HEADER,
        .bcdCDC = 0x0110,
    },
    .call_mgmt = {
        .bFunctionLength = sizeof(struct usb_cdc_call_management_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_CALL_MANAGEMENT,
        .bmCapabilities = 0,
        .bDataInterface = 3,
    },
    .acm = {
        .bFunctionLength = sizeof(struct usb_cdc_acm_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_ACM,
        .bmCapabilities = 0x02,
    },
    .cdc_union = {
        .bFunctionLength = sizeof(struct usb_cdc_union_descriptor),
        .bDescriptorType = CS_INTERFACE,
        .bDescriptorSubtype = USB_CDC_TYPE_UNION,
        .bControlInterface = 2,
        .bSubordinateInterface0 = 3,
    },
};

static const struct usb_iface_assoc_descriptor s_cdc1_iad = {
    .bLength = USB_DT_INTERFACE_ASSOCIATION_SIZE,
    .bDescriptorType = USB_DT_INTERFACE_ASSOCIATION,
    .bFirstInterface = 2,
    .bInterfaceCount = 2,
    .bFunctionClass = USB_CLASS_CDC,
    .bFunctionSubClass = USB_CDC_SUBCLASS_ACM,
    .bFunctionProtocol = USB_CDC_PROTOCOL_AT,
    .iFunction = 5,
};

static const struct usb_interface_descriptor s_cdc1_comm_iface[] = {
    {
        .bLength = USB_DT_INTERFACE_SIZE,
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 2,
        .bAlternateSetting = 0,
        .bNumEndpoints = 1,
        .bInterfaceClass = USB_CLASS_CDC,
        .bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
        .bInterfaceProtocol = USB_CDC_PROTOCOL_AT,
        .iInterface = 5,
        .endpoint = s_cdc1_comm_eps,
        .extra = &s_cdc1_func_descs,
        .extralen = sizeof(s_cdc1_func_descs),
    },
};

static const struct usb_interface_descriptor s_cdc1_data_iface[] = {
    {
        .bLength = USB_DT_INTERFACE_SIZE,
        .bDescriptorType = USB_DT_INTERFACE,
        .bInterfaceNumber = 3,
        .bAlternateSetting = 0,
        .bNumEndpoints = 2,
        .bInterfaceClass = USB_CLASS_DATA,
        .bInterfaceSubClass = 0,
        .bInterfaceProtocol = 0,
        .iInterface = 5,
        .endpoint = s_cdc1_data_eps,
    },
};

static const struct usb_interface s_ifaces[] = {
    {
        .num_altsetting = 1,
        .iface_assoc = &s_cdc0_iad,
        .altsetting = s_cdc0_comm_iface,
    },
    {
        .num_altsetting = 1,
        .altsetting = s_cdc0_data_iface,
    },
    {
        .num_altsetting = 1,
        .iface_assoc = &s_cdc1_iad,
        .altsetting = s_cdc1_comm_iface,
    },
    {
        .num_altsetting = 1,
        .altsetting = s_cdc1_data_iface,
    },
};

static const struct usb_config_descriptor s_config_desc = {
    .bLength = USB_DT_CONFIGURATION_SIZE,
    .bDescriptorType = USB_DT_CONFIGURATION,
    .wTotalLength = 0,
    .bNumInterfaces = 4,
    .bConfigurationValue = 1,
    .iConfiguration = 0,
    .bmAttributes = USB_CONFIG_ATTR_DEFAULT,
    .bMaxPower = 0x64, /* 200 mA */
    .interface = s_ifaces,
};

static const char *s_usb_strings[] = {
    "RetroFitLab",
    "BluePill SPI-Tap (CLI + Serprog)",
    s_serial_str,
    "SPI-Tap Console & Sniffer",
    "SPI-Tap Flashrom Serprog",
};

/* ============================================================================
 * Internal TX/RX Transfer Helpers
 * ============================================================================
 */

static void cdc_kick_tx(cdc_state_t *p)
{
    if (!s_usb_configured || p->tx_in_flight) {
        return;
    }

    uint16_t avail = rb_count(&p->tx);
    if (avail == 0U) {
        if (p->tx_zlp_needed) {
            p->tx_in_flight = true;
            p->tx_zlp_needed = false;
            usbd_ep_write_packet(s_usbd, p->ep_in, NULL, 0);
        }
        return;
    }

    uint8_t pkt[USB_MAX_PACKET_SIZE];
    uint16_t chunk = (avail > USB_MAX_PACKET_SIZE) ? USB_MAX_PACKET_SIZE : avail;
    for (uint16_t i = 0; i < chunk; i++) {
        rb_pop(&p->tx, &pkt[i]);
    }

    p->tx_in_flight = true;
    p->tx_zlp_needed = (chunk == USB_MAX_PACKET_SIZE);
    usbd_ep_write_packet(s_usbd, p->ep_in, pkt, chunk);
}

static void cdc_handle_rx(cdc_state_t *p)
{
    uint8_t pkt[USB_MAX_PACKET_SIZE];
    uint16_t len = usbd_ep_read_packet(s_usbd, p->ep_out, pkt, sizeof(pkt));
    for (uint16_t i = 0; i < len; i++) {
        rb_push(&p->rx, pkt[i]);
    }

    /* Apply lossless USB OUT NAK backpressure if less than 1 full packet fits */
    if (rb_free(&p->rx) < USB_MAX_PACKET_SIZE) {
        p->rx_nak = true;
        usbd_ep_nak_set(s_usbd, p->ep_out, 1);
    }
}

static void cdc0_rx_cb(usbd_device *dev, uint8_t ep)
{
    (void)dev;
    (void)ep;
    cdc_handle_rx(&s_ports[CDC_PORT_CLI]);
}

static void cdc0_tx_cb(usbd_device *dev, uint8_t ep)
{
    (void)dev;
    (void)ep;
    s_ports[CDC_PORT_CLI].tx_in_flight = false;
    cdc_kick_tx(&s_ports[CDC_PORT_CLI]);
}

static void cdc1_rx_cb(usbd_device *dev, uint8_t ep)
{
    (void)dev;
    (void)ep;
    cdc_handle_rx(&s_ports[CDC_PORT_SERPROG]);
}

static void cdc1_tx_cb(usbd_device *dev, uint8_t ep)
{
    (void)dev;
    (void)ep;
    s_ports[CDC_PORT_SERPROG].tx_in_flight = false;
    cdc_kick_tx(&s_ports[CDC_PORT_SERPROG]);
}

static enum usbd_request_return_codes cdc_control_request(
    usbd_device *dev,
    struct usb_setup_data *req,
    uint8_t **buf,
    uint16_t *len,
    void (**complete)(usbd_device *dev, struct usb_setup_data *req))
{
    (void)dev;
    (void)complete;

    cdc_state_t *p = NULL;
    if (req->wIndex == 0U) {
        p = &s_ports[CDC_PORT_CLI];
    } else if (req->wIndex == 2U) {
        p = &s_ports[CDC_PORT_SERPROG];
    } else {
        return USBD_REQ_NEXT_CALLBACK;
    }

    switch (req->bRequest) {
    case USB_CDC_REQ_SET_CONTROL_LINE_STATE:
        p->dtr = (req->wValue & 0x0001U) != 0U;
        return USBD_REQ_HANDLED;

    case USB_CDC_REQ_SET_LINE_CODING:
        if (*len < sizeof(struct usb_cdc_line_coding)) {
            return USBD_REQ_NOTSUPP;
        }
        memcpy(&p->coding, *buf, sizeof(struct usb_cdc_line_coding));
        return USBD_REQ_HANDLED;

    case USB_CDC_REQ_GET_LINE_CODING:
        *buf = (uint8_t *)&p->coding;
        *len = sizeof(struct usb_cdc_line_coding);
        return USBD_REQ_HANDLED;

    default:
        return USBD_REQ_NOTSUPP;
    }
}

static void cdc_reset_cb(void)
{
    s_usb_configured = false;
    for (int i = 0; i < 2; i++) {
        s_ports[i].tx_in_flight = false;
        s_ports[i].tx_zlp_needed = false;
        s_ports[i].rx_nak = false;
        s_ports[i].dtr = false;
        rb_clear(&s_ports[i].rx);
        rb_clear(&s_ports[i].tx);
    }
}

static void cdc_set_config_cb(usbd_device *dev, uint16_t wValue)
{
    (void)wValue;

    usbd_ep_setup(dev, EP_CDC0_OUT, USB_ENDPOINT_ATTR_BULK, USB_MAX_PACKET_SIZE, cdc0_rx_cb);
    usbd_ep_setup(dev, EP_CDC0_IN,  USB_ENDPOINT_ATTR_BULK, USB_MAX_PACKET_SIZE, cdc0_tx_cb);
    usbd_ep_setup(dev, EP_CDC0_INT, USB_ENDPOINT_ATTR_INTERRUPT, 16, NULL);

    usbd_ep_setup(dev, EP_CDC1_OUT, USB_ENDPOINT_ATTR_BULK, USB_MAX_PACKET_SIZE, cdc1_rx_cb);
    usbd_ep_setup(dev, EP_CDC1_IN,  USB_ENDPOINT_ATTR_BULK, USB_MAX_PACKET_SIZE, cdc1_tx_cb);
    usbd_ep_setup(dev, EP_CDC1_INT, USB_ENDPOINT_ATTR_INTERRUPT, 16, NULL);

    usbd_register_control_callback(
        dev,
        USB_REQ_TYPE_CLASS | USB_REQ_TYPE_INTERFACE,
        USB_REQ_TYPE_TYPE | USB_REQ_TYPE_RECIPIENT,
        cdc_control_request);

    for (int i = 0; i < 2; i++) {
        s_ports[i].tx_in_flight = false;
        s_ports[i].tx_zlp_needed = false;
        s_ports[i].rx_nak = false;
    }
    s_usb_configured = true;
}

/* ============================================================================
 * Public API
 * ============================================================================
 */

void usb_cdc_init(void)
{
    rcc_periph_clock_enable(RCC_GPIOA);
    rcc_periph_clock_enable(RCC_USB);

    /* Pull USB D+ (PA12) LOW briefly so the host always re-enumerates after reset */
    gpio_set_mode(USB_DP_PORT, GPIO_MODE_OUTPUT_2_MHZ,
                  GPIO_CNF_OUTPUT_PUSHPULL, USB_DP_PIN);
    gpio_clear(USB_DP_PORT, USB_DP_PIN);
    delay_ms(20);
    gpio_set_mode(USB_DP_PORT, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_FLOAT, USB_DP_PIN);

    desig_get_unique_id_as_string(s_serial_str, sizeof(s_serial_str));

    s_usbd = usbd_init(&st_usbfs_v1_usb_driver,
                       &s_dev_desc,
                       &s_config_desc,
                       s_usb_strings,
                       sizeof(s_usb_strings) / sizeof(s_usb_strings[0]),
                       s_usbd_ctrl_buf,
                       sizeof(s_usbd_ctrl_buf));

    usbd_register_reset_callback(s_usbd, cdc_reset_cb);
    usbd_register_set_config_callback(s_usbd, cdc_set_config_cb);
}

void usb_cdc_poll(void)
{
    if (!s_usbd) {
        return;
    }
    usbd_poll(s_usbd);
    cdc_kick_tx(&s_ports[CDC_PORT_CLI]);
    cdc_kick_tx(&s_ports[CDC_PORT_SERPROG]);
}

bool usb_cdc_is_configured(void)
{
    return s_usb_configured;
}

bool usb_cdc_dtr(cdc_port_t port)
{
    return s_ports[port].dtr;
}

size_t usb_cdc_rx_available(cdc_port_t port)
{
    return rb_count(&s_ports[port].rx);
}

static void cdc_release_nak_if_ready(cdc_state_t *p)
{
    if (p->rx_nak && rb_free(&p->rx) >= USB_MAX_PACKET_SIZE) {
        p->rx_nak = false;
        usbd_ep_nak_set(s_usbd, p->ep_out, 0);
    }
}

int usb_cdc_getc(cdc_port_t port)
{
    cdc_state_t *p = &s_ports[port];
    uint8_t b;
    if (!rb_pop(&p->rx, &b)) {
        return -1;
    }
    cdc_release_nak_if_ready(p);
    return (int)b;
}

size_t usb_cdc_read(cdc_port_t port, uint8_t *dst, size_t max_len)
{
    cdc_state_t *p = &s_ports[port];
    size_t n = 0;
    while (n < max_len && rb_pop(&p->rx, &dst[n])) {
        n++;
    }
    if (n > 0) {
        cdc_release_nak_if_ready(p);
    }
    return n;
}

size_t usb_cdc_tx_free(cdc_port_t port)
{
    return rb_free(&s_ports[port].tx);
}

size_t usb_cdc_write(cdc_port_t port, const void *src, size_t len)
{
    cdc_state_t *p = &s_ports[port];
    if (!s_usb_configured) {
        return 0;
    }

    const uint8_t *data = (const uint8_t *)src;
    size_t written = 0;
    for (size_t i = 0; i < len; i++) {
        if (!rb_push(&p->tx, data[i])) {
            p->tx_drops += (uint32_t)(len - i);
            break;
        }
        written++;
    }
    cdc_kick_tx(p);
    return written;
}

bool usb_cdc_write_atomic(cdc_port_t port, const void *src, size_t len)
{
    cdc_state_t *p = &s_ports[port];
    if (!s_usb_configured) {
        return false;
    }
    if (rb_free(&p->tx) < len) {
        p->tx_drops += (uint32_t)len;
        cdc_kick_tx(p);
        return false;
    }
    const uint8_t *data = (const uint8_t *)src;
    for (size_t i = 0; i < len; i++) {
        rb_push(&p->tx, data[i]);
    }
    cdc_kick_tx(p);
    return true;
}

void usb_cdc_puts(cdc_port_t port, const char *s)
{
    usb_cdc_write(port, s, strlen(s));
}

void usb_cdc_printf(cdc_port_t port, const char *fmt, ...)
{
    char tmp[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    size_t len = (size_t)n;
    if (len >= sizeof(tmp)) {
        len = sizeof(tmp) - 1U;
    }
    usb_cdc_write(port, tmp, len);
}

bool usb_cdc_printf_atomic(cdc_port_t port, const char *fmt, ...)
{
    char tmp[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return true;
    }
    size_t len = (size_t)n;
    if (len >= sizeof(tmp)) {
        len = sizeof(tmp) - 1U;
    }
    return usb_cdc_write_atomic(port, tmp, len);
}

void usb_cdc_flush(cdc_port_t port, uint32_t timeout_ms)
{
    cdc_state_t *p = &s_ports[port];
    uint32_t start = millis();
    while (s_usb_configured && (rb_count(&p->tx) > 0U || p->tx_in_flight || p->tx_zlp_needed)) {
        usb_cdc_poll();
        if ((uint32_t)(millis() - start) >= timeout_ms) {
            break;
        }
    }
}

bool usb_cdc_read_exact(cdc_port_t port, uint8_t *dst, size_t len, uint32_t timeout_ms)
{
    size_t got = 0;
    uint32_t last_activity = millis();
    while (got < len) {
        usb_cdc_poll();
        size_t n = usb_cdc_read(port, dst + got, len - got);
        if (n > 0U) {
            got += n;
            last_activity = millis();
        } else if ((uint32_t)(millis() - last_activity) >= timeout_ms) {
            return false;
        }
    }
    return true;
}

bool usb_cdc_write_exact(cdc_port_t port, const void *src, size_t len, uint32_t timeout_ms)
{
    cdc_state_t *p = &s_ports[port];
    const uint8_t *data = (const uint8_t *)src;
    size_t sent = 0;
    uint32_t last_activity = millis();

    while (sent < len) {
        if (!s_usb_configured) {
            return false;
        }
        usb_cdc_poll();
        uint16_t space = rb_free(&p->tx);
        if (space > 0U) {
            size_t chunk = len - sent;
            if (chunk > space) {
                chunk = space;
            }
            for (size_t i = 0; i < chunk; i++) {
                rb_push(&p->tx, data[sent + i]);
            }
            sent += chunk;
            last_activity = millis();
            cdc_kick_tx(p);
        } else if ((uint32_t)(millis() - last_activity) >= timeout_ms) {
            return false;
        }
    }
    return true;
}

uint32_t usb_cdc_tx_drops(cdc_port_t port)
{
    return s_ports[port].tx_drops;
}
