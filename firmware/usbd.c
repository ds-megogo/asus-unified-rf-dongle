#include "usbd.h"
#include "esb_omni.h"

/* =========================================================================
 * USB Descriptors: Composite Device (VID 0x2FE3, PID 0x0005)
 *   IF 0: HID Mouse        (EP1 IN 0x81, 1000 Hz, 6-byte report)
 *   IF 1: HID Keyboard     (EP2 IN 0x82, 1000 Hz, 20-byte NKRO+mod report)
 *   IF 2: Vendor Bulk      (EP3 OUT 0x03 / EP3 IN 0x83, 64 B, Audio+Ctrl)
 *   IF 3+4: CDC-ACM        (EP4 IN 0x84, EP5 OUT 0x05 / EP5 IN 0x85, 1200-baud bootloader!)
 * ========================================================================= */

/* HID Mouse Report Descriptor (6 bytes: s16 X, s16 Y, u8 buttons(5+3pad), s8 wheel) */
static const uint8_t hid_mouse_report_desc[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x02,       /* Usage (Mouse) */
    0xA1, 0x01,       /* Collection (Application) */
    0x09, 0x01,       /*   Usage (Pointer) */
    0xA1, 0x00,       /*   Collection (Physical) */
    0x05, 0x01,       /*     Usage Page (Generic Desktop) */
    0x09, 0x30,       /*     Usage (X) */
    0x09, 0x31,       /*     Usage (Y) */
    0x16, 0x00, 0x80, /*     Logical Minimum (-32768) */
    0x26, 0xFF, 0x7F, /*     Logical Maximum (32767) */
    0x75, 0x10,       /*     Report Size (16) */
    0x95, 0x02,       /*     Report Count (2) */
    0x81, 0x06,       /*     Input (Data, Var, Rel) */
    0x05, 0x09,       /*     Usage Page (Button) */
    0x19, 0x01,       /*     Usage Minimum (1) */
    0x29, 0x05,       /*     Usage Maximum (5) */
    0x15, 0x00,       /*     Logical Minimum (0) */
    0x25, 0x01,       /*     Logical Maximum (1) */
    0x75, 0x01,       /*     Report Size (1) */
    0x95, 0x05,       /*     Report Count (5) */
    0x81, 0x02,       /*     Input (Data, Var, Abs) */
    0x75, 0x03,       /*     Report Size (3) */
    0x95, 0x01,       /*     Report Count (1) */
    0x81, 0x01,       /*     Input (Const) */
    0x05, 0x01,       /*     Usage Page (Generic Desktop) */
    0x09, 0x38,       /*     Usage (Wheel) */
    0x15, 0x81,       /*     Logical Minimum (-127) */
    0x25, 0x7F,       /*     Logical Maximum (127) */
    0x75, 0x08,       /*     Report Size (8) */
    0x95, 0x01,       /*     Report Count (1) */
    0x81, 0x06,       /*     Input (Data, Var, Rel) */
    0xC0,             /*   End Collection */
    0xC0,             /* End Collection */
};

/* HID Keyboard Report Descriptor (20 bytes: u8 modifiers + 19-byte 152-key NKRO bitmap) */
static const uint8_t hid_kbd_report_desc[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x06,       /* Usage (Keyboard) */
    0xA1, 0x01,       /* Collection (Application) */
    0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
    0x19, 0xE0,       /*   Usage Minimum (Left Control) */
    0x29, 0xE7,       /*   Usage Maximum (Right GUI) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x25, 0x01,       /*   Logical Maximum (1) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x08,       /*   Report Count (8) */
    0x81, 0x02,       /*   Input (Data, Var, Abs) - Modifiers */
    0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
    0x19, 0x00,       /*   Usage Minimum (0x00) */
    0x29, 0x97,       /*   Usage Maximum (0x97 = 151 -> 152 bits = 19 bytes) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x25, 0x01,       /*   Logical Maximum (1) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x98,       /*   Report Count (152) */
    0x81, 0x02,       /*   Input (Data, Var, Abs) - NKRO bitmap */
    0xC0,             /* End Collection */
};

static const uint8_t dev_desc[18] = {
    18, 0x01,           /* bLength, DEVICE */
    0x00, 0x02,         /* USB 2.0 */
    0xEF, 0x02, 0x01,   /* Misc / Common / IAD */
    64,                 /* bMaxPacketSize0 */
    0xE3, 0x2F,         /* idVendor  = 0x2FE3 */
    0x05, 0x00,         /* idProduct = 0x0005 */
    0x00, 0x01,         /* bcdDevice = 1.00 */
    1, 2, 3,            /* iManufacturer, iProduct, iSerial */
    1,                  /* bNumConfigurations */
};

#define CFG_TOTAL_LEN (9 + (9+9+7) + (9+9+7) + (9+7+7) + (8+9+5+5+4+5+7+9+7+7))

static const uint8_t cfg_desc[CFG_TOTAL_LEN] = {
    /* Configuration Descriptor (9) */
    9, 0x02, (CFG_TOTAL_LEN & 0xFF), (CFG_TOTAL_LEN >> 8),
    5,                  /* bNumInterfaces (0..4) */
    1,                  /* bConfigurationValue */
    0,                  /* iConfiguration */
    0xA0,               /* bmAttributes (Bus powered, Remote Wakeup) */
    250,                /* bMaxPower (500 mA) */

    /* ---- Interface 0: HID Mouse (9+9+7 = 25) ---- */
    9, 0x04, 0, 0, 1, 0x03, 0x00, 0x02, 0,
    9, 0x21, 0x11, 0x01, 0x00, 1, 0x22, sizeof(hid_mouse_report_desc), 0,
    7, 0x05, 0x81, 0x03, 64, 0, 1, /* EP1 IN, Interrupt, 1 ms (1000 Hz) */

    /* ---- Interface 1: HID Keyboard (9+9+7 = 25) ---- */
    9, 0x04, 1, 0, 1, 0x03, 0x00, 0x01, 0,
    9, 0x21, 0x11, 0x01, 0x00, 1, 0x22, sizeof(hid_kbd_report_desc), 0,
    7, 0x05, 0x82, 0x03, 64, 0, 1, /* EP2 IN, Interrupt, 1 ms (1000 Hz) */

    /* ---- Interface 2: Vendor Bulk Audio+Control (9+7+7 = 23) ---- */
    9, 0x04, 2, 0, 2, 0xFF, 0x00, 0x00, 0,
    7, 0x05, 0x03, 0x02, 64, 0, 0, /* EP3 OUT, Bulk 64B */
    7, 0x05, 0x83, 0x02, 64, 0, 0, /* EP3 IN,  Bulk 64B */

    /* ---- Interface 3+4: CDC-ACM for 1200-baud bootloader & logs (8+9+5+5+4+5+7+9+7+7 = 66) ---- */
    8, 0x0B, 3, 2, 0x02, 0x02, 0x01, 0, /* IAD: IF 3..4, CDC ACM */
    9, 0x04, 3, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,          /* CDC Header 1.10 */
    5, 0x24, 0x01, 0x00, 4,             /* Call Management: data IF 4 */
    4, 0x24, 0x02, 0x02,                /* ACM: line coding + line state */
    5, 0x24, 0x06, 3, 4,                /* Union: master 3, slave 4 */
    7, 0x05, 0x84, 0x03, 8, 0, 16,      /* EP4 IN, Interrupt 8B */
    9, 0x04, 4, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 0x05, 0x05, 0x02, 64, 0, 0,      /* EP5 OUT, Bulk 64B */
    7, 0x05, 0x85, 0x02, 64, 0, 0,      /* EP5 IN,  Bulk 64B */
};

static const uint8_t str0[] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t str1[] = { 16, 0x03, 'A',0,'S',0,'U',0,'S',0,'T',0,'e',0,'K',0 };
static const uint8_t str2[] = { 38, 0x03, 'O',0,'m',0,'n',0,'i',0,' ',0,'U',0,'n',0,'i',0,'f',0,'i',0,'e',0,'d',0,' ',0,'3',0,'-',0,'i',0,'n',0,'-',0,'1',0 };
static uint8_t str3[2 + 16*2];

/* DMA buffers (4-byte aligned in RAM) */
static uint8_t ep0_buf[64]  __attribute__((aligned(4)));
static uint8_t ep1_buf[8]   __attribute__((aligned(4)));
static uint8_t ep2_buf[24]  __attribute__((aligned(4)));
static uint8_t ep3_in[64]   __attribute__((aligned(4)));
static uint8_t ep3_out[64]  __attribute__((aligned(4)));
static uint8_t ep5_in[64]   __attribute__((aligned(4)));
static uint8_t ep5_out[64]  __attribute__((aligned(4)));

static uint8_t cdc_line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 }; /* 115200 8N1 */
static volatile bool g_configured = false;
static volatile bool g_ep_busy[8];
static volatile bool g_reboot_pending = false;
static uint32_t g_reboot_at_us = 0;
static usbd_bulk_rx_cb_t g_bulk_cb = NULL;

/* EP0 multi-packet TX state */
static const uint8_t *ep0_tx_ptr = NULL;
static uint16_t ep0_tx_rem = 0;
static bool ep0_tx_zlp = false;
static bool ep0_rx_line_coding = false;
static bool ep0_rx_kbd_leds = false;

static void build_serial_str(void) {
    static const char hex[] = "0123456789ABCDEF";
    uint32_t id[2] = { FICR_DEVICEID0, FICR_DEVICEID1 };
    str3[0] = sizeof(str3);
    str3[1] = 0x03;
    for (int i = 0; i < 16; i++) {
        uint8_t nib = (id[i >> 3] >> (28 - 4*(i & 7))) & 0xF;
        str3[2 + 2*i] = (uint8_t)hex[nib];
        str3[2 + 2*i + 1] = 0;
    }
}

static void ep0_tx_next(void) {
    if (ep0_tx_rem > 0) {
        uint16_t n = ep0_tx_rem > 64 ? 64 : ep0_tx_rem;
        my_memcpy(ep0_buf, ep0_tx_ptr, n);
        ep0_tx_ptr += n;
        ep0_tx_rem -= n;
        USBD_EVENTS_ENDEPIN(0) = 0;
        USBD_EVENTS_EP0DATADONE = 0;
        USBD_EPIN_PTR(0) = (uint32_t)ep0_buf;
        USBD_EPIN_MAXCNT(0) = n;
        USBD_TASKS_STARTEPIN(0) = 1;
        while (!USBD_EVENTS_ENDEPIN(0)) {}
        USBD_EVENTS_ENDEPIN(0) = 0;
    } else if (ep0_tx_zlp) {
        ep0_tx_zlp = false;
        USBD_EVENTS_ENDEPIN(0) = 0;
        USBD_EVENTS_EP0DATADONE = 0;
        USBD_EPIN_PTR(0) = (uint32_t)ep0_buf;
        USBD_EPIN_MAXCNT(0) = 0;
        USBD_TASKS_STARTEPIN(0) = 1;
        while (!USBD_EVENTS_ENDEPIN(0)) {}
        USBD_EVENTS_ENDEPIN(0) = 0;
    } else {
        USBD_TASKS_EP0STATUS = 1;
    }
}

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wLength) {
    if (len > wLength) len = wLength;
    ep0_tx_ptr = data;
    ep0_tx_rem = len;
    ep0_tx_zlp = (len < wLength) && ((len & 63) == 0) && (len > 0);
    ep0_tx_next();
}

static void handle_setup(void) {
    uint8_t  bmReq = (uint8_t)USBD_BMREQUESTTYPE;
    uint8_t  bReq  = (uint8_t)USBD_BREQUEST;
    uint16_t wVal  = (uint16_t)(USBD_WVALUEL | (USBD_WVALUEH << 8));
    uint16_t wIdx  = (uint16_t)(USBD_WINDEXL | (USBD_WINDEXH << 8));
    uint16_t wLen  = (uint16_t)(USBD_WLENGTHL | (USBD_WLENGTHH << 8));

    ep0_rx_line_coding = false;
    ep0_rx_kbd_leds = false;
    ep0_tx_rem = 0;
    ep0_tx_zlp = false;

    /* Standard requests */
    if ((bmReq & 0x60) == 0x00) {
        if (bReq == 0x06) { /* GET_DESCRIPTOR */
            uint8_t dtype = wVal >> 8;
            uint8_t didx  = wVal & 0xFF;
            if (dtype == 0x01) { ep0_send(dev_desc, sizeof(dev_desc), wLen); return; }
            if (dtype == 0x02) { ep0_send(cfg_desc, sizeof(cfg_desc), wLen); return; }
            if (dtype == 0x03) {
                if (didx == 0) { ep0_send(str0, sizeof(str0), wLen); return; }
                if (didx == 1) { ep0_send(str1, sizeof(str1), wLen); return; }
                if (didx == 2) { ep0_send(str2, sizeof(str2), wLen); return; }
                if (didx == 3) { ep0_send(str3, sizeof(str3), wLen); return; }
            }
            if (dtype == 0x22) { /* HID Report Descriptor */
                if (wIdx == 0) { ep0_send(hid_mouse_report_desc, sizeof(hid_mouse_report_desc), wLen); return; }
                if (wIdx == 1) { ep0_send(hid_kbd_report_desc, sizeof(hid_kbd_report_desc), wLen); return; }
            }
            USBD_TASKS_EP0STALL = 1;
            return;
        }
        if (bReq == 0x09) { /* SET_CONFIGURATION */
            g_configured = (wVal != 0);
            for (int i = 0; i < 8; i++) g_ep_busy[i] = false;
            if (g_configured) {
                /* Enable EP1..EP5 IN and EP3, EP5 OUT */
                USBD_EPINEN  = BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(5);
                USBD_EPOUTEN = BIT(0) | BIT(3) | BIT(5);
                /* Arm OUT endpoints */
                USBD_SIZE_EPOUT(3) = 0;
                USBD_SIZE_EPOUT(5) = 0;
            }
            USBD_TASKS_EP0STATUS = 1;
            return;
        }
        if (bReq == 0x08) { /* GET_CONFIGURATION */
            static uint8_t cfg_val;
            cfg_val = g_configured ? 1 : 0;
            ep0_send(&cfg_val, 1, wLen);
            return;
        }
        if (bReq == 0x00) { /* GET_STATUS */
            static const uint8_t z[2] = { 0, 0 };
            ep0_send(z, 2, wLen);
            return;
        }
        if (bReq == 0x01 || bReq == 0x03 || bReq == 0x0B) { /* CLEAR/SET_FEATURE, SET_INTERFACE */
            USBD_TASKS_EP0STATUS = 1;
            return;
        }
        if (bReq == 0x0A) { /* GET_INTERFACE */
            static const uint8_t z = 0;
            ep0_send(&z, 1, wLen);
            return;
        }
    }

    /* Class requests (HID + CDC-ACM) */
    if ((bmReq & 0x60) == 0x20) {
        if (wIdx == 0 || wIdx == 1) { /* HID */
            if (bReq == 0x0A || bReq == 0x0B) { /* SET_IDLE / SET_PROTOCOL */
                USBD_TASKS_EP0STATUS = 1;
                return;
            }
            if (bReq == 0x01) { /* GET_REPORT */
                static const uint8_t z[20] = {0};
                ep0_send(z, (wIdx == 0) ? 6 : 20, wLen);
                return;
            }
            if (bReq == 0x09) { /* SET_REPORT (e.g. keyboard LEDs) */
                if (wLen > 0) {
                    if (wIdx == 1) ep0_rx_kbd_leds = true;
                    USBD_EVENTS_EP0DATADONE = 0;
                    USBD_TASKS_EP0RCVOUT = 1;
                } else {
                    USBD_TASKS_EP0STATUS = 1;
                }
                return;
            }
        }
        if (wIdx == 3 || wIdx == 4) { /* CDC-ACM */
            if (bReq == 0x20 && wLen == 7) { /* SET_LINE_CODING */
                ep0_rx_line_coding = true;
                USBD_EVENTS_EP0DATADONE = 0;
                USBD_TASKS_EP0RCVOUT = 1;
                return;
            }
            if (bReq == 0x21) { /* GET_LINE_CODING */
                ep0_send(cdc_line_coding, 7, wLen);
                return;
            }
            if (bReq == 0x22) { /* SET_CONTROL_LINE_STATE */
                USBD_TASKS_EP0STATUS = 1;
                return;
            }
        }
    }

    /* Vendor request 0xB0: reboot straight to bootloader */
    if ((bmReq & 0x60) == 0x40 && bReq == 0xB0) {
        USBD_TASKS_EP0STATUS = 1;
        g_reboot_pending = true;
        g_reboot_at_us = micros() + 5000;
        return;
    }

    USBD_TASKS_EP0STALL = 1;
}

void usbd_init(usbd_bulk_rx_cb_t bulk_rx_cb) {
    g_bulk_cb = bulk_rx_cb;
    build_serial_str();

    /* Errata 223 power-up sequence for nRF52820 */
    while (!(POWER_USBREGSTATUS & BIT(0))) { wdt_feed(); }
    USBD_ENABLE = 0;
    for (int pass = 0; pass < 2; pass++) {
        USBD_EVENTS_USBEVENT = 0;
        USBD_EVENTCAUSE = 0xFFFFFFFFUL;
        USBD_ENABLE = 1;
        while (!(USBD_EVENTCAUSE & BIT(11))) { wdt_feed(); }
        USBD_EVENTS_USBEVENT = 0;
        USBD_EVENTCAUSE = BIT(11);
        if (pass == 0) USBD_ENABLE = 0;
    }

    USBD_INTENCLR = 0xFFFFFFFFUL;
    USBD_EPINEN = BIT(0);
    USBD_EPOUTEN = BIT(0);
    USBD_USBPULLUP = 1;
}

void usbd_poll(void) {
    if (g_reboot_pending && (int32_t)(micros() - g_reboot_at_us) >= 0) {
        reboot_to_bootloader();
    }

    if (USBD_EVENTS_USBRESET) {
        USBD_EVENTS_USBRESET = 0;
        g_configured = false;
        for (int i = 0; i < 8; i++) g_ep_busy[i] = false;
        USBD_EPINEN = BIT(0);
        USBD_EPOUTEN = BIT(0);
    }

    if (USBD_EVENTS_USBEVENT) {
        USBD_EVENTS_USBEVENT = 0;
        USBD_EVENTCAUSE = USBD_EVENTCAUSE;
    }

    if (USBD_EVENTS_EP0SETUP) {
        USBD_EVENTS_EP0SETUP = 0;
        handle_setup();
    }

    if (USBD_EVENTS_EP0DATADONE) {
        USBD_EVENTS_EP0DATADONE = 0;
        if (ep0_rx_line_coding) {
            ep0_rx_line_coding = false;
            uint32_t sz = USBD_SIZE_EPOUT(0);
            if (sz > 64) sz = 64;
            USBD_EVENTS_ENDEPOUT(0) = 0;
            USBD_EPOUT_PTR(0) = (uint32_t)ep0_buf;
            USBD_EPOUT_MAXCNT(0) = sz;
            USBD_TASKS_STARTEPOUT(0) = 1;
            while (!USBD_EVENTS_ENDEPOUT(0)) {}
            USBD_EVENTS_ENDEPOUT(0) = 0;
            if (sz >= 7) {
                my_memcpy(cdc_line_coding, ep0_buf, 7);
                uint32_t baud = (uint32_t)ep0_buf[0] | ((uint32_t)ep0_buf[1] << 8) |
                                ((uint32_t)ep0_buf[2] << 16) | ((uint32_t)ep0_buf[3] << 24);
                if (baud == 1200UL) {
                    g_reboot_pending = true;
                    g_reboot_at_us = micros() + 10000;
                }
            }
            USBD_TASKS_EP0STATUS = 1;
        } else if (ep0_tx_ptr != NULL) {
            ep0_tx_next();
        } else {
            /* Other OUT data stage (e.g. HID SET_REPORT) */
            uint32_t sz = USBD_SIZE_EPOUT(0);
            if (sz > 64) sz = 64;
            if (sz > 0) {
                USBD_EVENTS_ENDEPOUT(0) = 0;
                USBD_EPOUT_PTR(0) = (uint32_t)ep0_buf;
                USBD_EPOUT_MAXCNT(0) = sz;
                USBD_TASKS_STARTEPOUT(0) = 1;
                while (!USBD_EVENTS_ENDEPOUT(0)) {}
                USBD_EVENTS_ENDEPOUT(0) = 0;
                if (ep0_rx_kbd_leds) {
                    ep0_rx_kbd_leds = false;
                    esb_omni_set_kbd_leds(ep0_buf[0]);
                }
            }
            ep0_rx_kbd_leds = false;
            USBD_TASKS_EP0STATUS = 1;
        }
    }

    if (USBD_EVENTS_EPDATA) {
        USBD_EVENTS_EPDATA = 0;
        uint32_t st = USBD_EPDATASTATUS;
        USBD_EPDATASTATUS = st;

        /* Mark completed IN endpoints ready */
        for (int ep = 1; ep <= 5; ep++) {
            if (st & BIT(ep)) g_ep_busy[ep] = false;
        }

        /* Handle EP3 OUT (Vendor Bulk Audio+Control) */
        if (st & BIT(16 + 3)) {
            uint32_t n = USBD_SIZE_EPOUT(3);
            if (n > 64) n = 64;
            USBD_EVENTS_ENDEPOUT(3) = 0;
            USBD_EPOUT_PTR(3) = (uint32_t)ep3_out;
            USBD_EPOUT_MAXCNT(3) = n;
            USBD_TASKS_STARTEPOUT(3) = 1;
            while (!USBD_EVENTS_ENDEPOUT(3)) {}
            USBD_EVENTS_ENDEPOUT(3) = 0;
            USBD_SIZE_EPOUT(3) = 0; /* Re-arm */
            if (g_bulk_cb && n > 0) {
                g_bulk_cb(ep3_out, (uint8_t)n);
            }
        }

        /* Handle EP5 OUT (CDC Data) */
        if (st & BIT(16 + 5)) {
            uint32_t n = USBD_SIZE_EPOUT(5);
            if (n > 64) n = 64;
            USBD_EVENTS_ENDEPOUT(5) = 0;
            USBD_EPOUT_PTR(5) = (uint32_t)ep5_out;
            USBD_EPOUT_MAXCNT(5) = n;
            USBD_TASKS_STARTEPOUT(5) = 1;
            while (!USBD_EVENTS_ENDEPOUT(5)) {}
            USBD_EVENTS_ENDEPOUT(5) = 0;
            USBD_SIZE_EPOUT(5) = 0; /* Re-arm */
            if (n >= 1 && ep5_out[0] == 'B') {
                g_reboot_pending = true;
                g_reboot_at_us = micros() + 5000;
            }
        }
    }
}

bool usbd_is_configured(void) {
    return g_configured;
}

bool usbd_ep_is_busy(int ep) {
    return (ep >= 0 && ep < 8) ? g_ep_busy[ep] : false;
}

static bool ep_in_send(int ep, uint8_t *dma_buf, const uint8_t *data, uint8_t len) {
    if (!g_configured || g_ep_busy[ep]) return false;
    my_memcpy(dma_buf, data, len);
    g_ep_busy[ep] = true;
    USBD_EVENTS_ENDEPIN(ep) = 0;
    USBD_EPIN_PTR(ep) = (uint32_t)dma_buf;
    USBD_EPIN_MAXCNT(ep) = len;
    USBD_TASKS_STARTEPIN(ep) = 1;
    while (!USBD_EVENTS_ENDEPIN(ep)) {}
    USBD_EVENTS_ENDEPIN(ep) = 0;
    return true;
}

bool usbd_send_mouse(int16_t dx, int16_t dy, uint8_t buttons, int8_t wheel) {
    uint8_t rpt[6];
    rpt[0] = (uint8_t)(dx & 0xFF);
    rpt[1] = (uint8_t)((dx >> 8) & 0xFF);
    rpt[2] = (uint8_t)(dy & 0xFF);
    rpt[3] = (uint8_t)((dy >> 8) & 0xFF);
    rpt[4] = buttons & 0x1F;
    rpt[5] = (uint8_t)wheel;
    return ep_in_send(1, ep1_buf, rpt, 6);
}

bool usbd_send_keyboard(uint8_t modifiers, const uint8_t bitmap19[19]) {
    uint8_t rpt[20];
    rpt[0] = modifiers;
    my_memcpy(&rpt[1], bitmap19, 19);
    return ep_in_send(2, ep2_buf, rpt, 20);
}

bool usbd_send_bulk(const uint8_t *data, uint8_t len) {
    if (len > 64) len = 64;
    return ep_in_send(3, ep3_in, data, len);
}

bool usbd_send_cdc(const uint8_t *data, uint8_t len) {
    if (len > 64) len = 64;
    return ep_in_send(5, ep5_in, data, len);
}
