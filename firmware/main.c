#include "nrf52820.h"
#include "usbd.h"
#include "esb_omni.h"
#include "ble_aircis.h"

/* Vendor Bulk EP3 protocol:
 *   0x01: GET_STATUS -> returns [0x81, 'O','M','N','I', 0x01, esb_stats_t]
 *   0x02: READ_FLASH_3F000 -> returns [0x82, 48 bytes from 0x3F000]
 *   0x03: ENTER_ESB_PAIRING
 *   0x04: SET_ESB_ADDR [ch_group, base1(4), prefix(4)]
 *   0xB0: REBOOT_BOOTLOADER
 */
static void on_bulk_rx(const uint8_t *data, uint8_t len) {
    if (len == 0) return;
    uint8_t cmd = data[0];
    uint8_t rsp[64];

    if (cmd == 0x01) {
        esb_stats_t st;
        esb_omni_get_stats(&st);
        rsp[0] = 0x81;
        rsp[1] = 'O'; rsp[2] = 'M'; rsp[3] = 'N'; rsp[4] = 'I';
        rsp[5] = 0x02; /* Stage 2: USB Composite + ESB PRX + BLE 2-Conn + Shared Stereo Air-CIS */
        my_memcpy(&rsp[6], &st, sizeof(st));
        usbd_send_bulk(rsp, (uint8_t)(6 + sizeof(st)));
    } else if (cmd == 0x02) {
        rsp[0] = 0x82;
        esb_omni_read_flash_rec(&rsp[1]);
        usbd_send_bulk(rsp, 49);
    } else if (cmd == 0x03) {
        esb_omni_enter_pairing();
        rsp[0] = 0x83; rsp[1] = 0;
        usbd_send_bulk(rsp, 2);
    } else if (cmd == 0x04 && len >= 10) {
        esb_omni_set_addr(data[1], &data[2], &data[6]);
        rsp[0] = 0x84; rsp[1] = 0;
        usbd_send_bulk(rsp, 2);
    } else if (cmd == 0x05 && len >= 2) {
        esb_omni_set_mode(data[1]);
        rsp[0] = 0x85; rsp[1] = data[1];
        usbd_send_bulk(rsp, 2);
    } else if (cmd == 0x06) {
        rsp[0] = 0x86;
        esb_omni_get_last_pkts(&rsp[1]);
        rsp[35] = (uint8_t)usbd_ep_is_busy(1);
        rsp[36] = (uint8_t)usbd_ep_is_busy(2);
        rsp[37] = esb_omni_get_mode();
        usbd_send_bulk(rsp, 38);
    } else if (cmd == 0x07) {
        rsp[0] = 0x87;
        esb_omni_get_gap_trace(&rsp[1]);
        usbd_send_bulk(rsp, 63);
    } else if (cmd == 0x08 && len >= 49) {
        bool ok = esb_omni_write_flash_rec(&data[1]);
        rsp[0] = 0x88; rsp[1] = ok ? 0 : 1;
        usbd_send_bulk(rsp, 2);
    } else if (cmd == 0xB0) {
        reboot_to_bootloader();
    } else if (cmd >= 0x10 && cmd <= 0x2F) {
        ble_aircis_handle_cmd(data, len);
    }
}

int main(void) {
    usbd_init(on_bulk_rx);
    esb_omni_init();
    ble_aircis_init();

    uint32_t boot_us = micros();
    bool ever_configured = false;

    while (1) {
        wdt_feed();
        usbd_poll();
        ble_aircis_poll();
        esb_omni_poll();
        if (usbd_is_configured()) {
            ever_configured = true;
        } else if (!ever_configured && (micros() - boot_us) > 15000000UL) {
            /* Brick-proof guard: if USB never enumerates within 15s, return to bootloader */
            reboot_to_bootloader();
        }
    }
    return 0;
}
