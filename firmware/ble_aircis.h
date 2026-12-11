#ifndef BLE_AIRCIS_H
#define BLE_AIRCIS_H

#include "nrf52820.h"

#define BLE_MAX_CONN 2

void ble_aircis_init(void);
void ble_aircis_poll(void);

/* Bulk EP3 commands forwarded from main.c */
void ble_aircis_handle_cmd(const uint8_t *data, uint8_t len);

/* True when BLE or Air-CIS owns the RADIO (ESB must stay paused) */
bool ble_aircis_owns_radio(void);

/* True if the next Air-CIS TX anchor is within margin_us (prevents stacking kbd dwell onto Air-CIS!) */
bool ble_aircis_soon_us(uint32_t margin_us);

/* Called from RADIO_IRQHandler if ble_aircis_owns_radio() is true */
void ble_aircis_radio_irq(void);

#endif
