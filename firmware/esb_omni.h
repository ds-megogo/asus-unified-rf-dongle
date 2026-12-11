#ifndef ESB_OMNI_H
#define ESB_OMNI_H

#include "nrf52820.h"

#define OMNI_FLASH_PAIR_ADDR 0x0003F000UL

typedef struct {
    uint8_t  paired;
    uint8_t  ch_group;
    uint8_t  cur_ch;
    uint8_t  pairing_mode;
    uint8_t  base1[4];
    uint8_t  prefix[4];
    uint32_t rx_ok;
    uint32_t rx_crc_err;
    uint32_t rx_mouse;
    uint32_t rx_kbd;
    uint32_t tx_ack;
    uint32_t hid_mouse_tx;
    uint32_t hid_kbd_tx;
    uint8_t  mouse_ch;
    uint8_t  kbd_ch;
    uint16_t mouse_hops;
    uint16_t kbd_hops;
    uint16_t ep1_busy_skips;
    uint16_t mouse_nodelta;
    uint16_t rxq_ovf;
} esb_stats_t;

void esb_omni_init(void);
void esb_omni_poll(void);
void esb_omni_pause(void);
void esb_omni_resume(void);
void esb_omni_resume_mouse_slice(void);
void esb_omni_set_mode(uint8_t mode); /* 0=off, 1=normal split-slot, 2=no-interslot */
uint8_t esb_omni_get_mode(void);
void esb_omni_enter_pairing(void);
void esb_omni_set_addr(uint8_t ch_group, const uint8_t base1[4], const uint8_t prefix[4]);
void esb_omni_get_stats(esb_stats_t *out);
void esb_omni_get_last_pkts(uint8_t out34[34]);
void esb_omni_get_gap_trace(uint8_t out62[62]);
void esb_omni_read_flash_rec(uint8_t out48[48]);
bool esb_omni_write_flash_rec(const uint8_t rec48[48]);
void esb_omni_set_kbd_leds(uint8_t leds);

#endif
