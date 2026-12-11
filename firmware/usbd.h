#ifndef USBD_H
#define USBD_H

#include "nrf52820.h"

typedef void (*usbd_bulk_rx_cb_t)(const uint8_t *data, uint8_t len);

void usbd_init(usbd_bulk_rx_cb_t bulk_rx_cb);
void usbd_poll(void);
bool usbd_is_configured(void);
bool usbd_ep_is_busy(int ep);

/* Non-blocking HID & Bulk IN senders (returns true if queued to USB hardware) */
bool usbd_send_mouse(int16_t dx, int16_t dy, uint8_t buttons, int8_t wheel);
bool usbd_send_keyboard(uint8_t modifiers, const uint8_t bitmap19[19]);
bool usbd_send_bulk(const uint8_t *data, uint8_t len);
bool usbd_send_cdc(const uint8_t *data, uint8_t len);

#endif
