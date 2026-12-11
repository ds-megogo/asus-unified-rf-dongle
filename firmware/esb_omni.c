#include "esb_omni.h"
#include "ble_aircis.h"
#include "usbd.h"

/* =========================================================================
 * Bare-Metal ASUS Omni ESB_DPL PRX Engine
 *   Exact match to stock-7.00.02-slot.bin:
 *   - MODE    = 4 (Ble_2Mbit)
 *   - PCNF0   = 0x00030008 (LFLEN=8, S0LEN=0, S1LEN=3: 2b PID + 1b NO_ACK)
 *   - PCNF1   = 0x01040055 (MAXLEN=85, BALEN=4, ENDIAN=BIG, WHITEEN=0)
 *   - CRCCNF  = 3 (24-bit), CRCPOLY = 0x0010065B, CRCINIT = 0x00FFFFFF
 *   - TIFS    = 150 us, TXPOWER = +8 dBm
 *   - Channels (g = rec[1] % 18):
 *       Pipe 2 (Keyboard): { 3, 5 + 2*g }
 *       Pipe 3 (Mouse):    { 41 + 2*g, 80 }
 * ========================================================================= */

static inline uint32_t rbit32(uint32_t x) {
    uint32_t r;
    __asm__("rbit %0, %1" : "=r"(r) : "r"(x));
    return r;
}

static inline uint32_t rev32(uint32_t x) {
    uint32_t r;
    __asm__("rev %0, %1" : "=r"(r) : "r"(x));
    return r;
}

/* nrf_esb BASE address conversion: full 32-bit bit reversal = byte-rev + bytewise bit-rev */
static uint32_t esb_base_conv(const uint8_t b[4]) {
    uint32_t w = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return rbit32(w);
}

/* nrf_esb PREFIX conversion: bytewise bit-reverse */
static uint32_t esb_prefix_conv(const uint8_t p[4]) {
    uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return rev32(rbit32(w));
}

/* Radio packet buffers (RAM, 4-byte aligned): [len, s1(pid<<1|noack), payload[0..84]] */
static uint8_t rx_buf[96] __attribute__((aligned(4)));
static uint8_t tx_ack_buf[96] __attribute__((aligned(4)));

/* Decoded RX ring buffer (filled in RADIO IRQ, drained in main loop) */
#define RXQ_SZ 16
typedef struct {
    uint8_t pipe;
    uint8_t len;
    uint8_t data[86];
} rx_item_t;

static volatile rx_item_t rxq[RXQ_SZ];
static volatile uint8_t rxq_head = 0, rxq_tail = 0;

/* State */
static volatile bool g_paused = false;
static volatile uint8_t g_esb_mode = 1; /* 0=off, 1=normal split-slot, 2=no-interslot */
static volatile bool g_sending_ack = false;
static volatile uint8_t g_pending_ch = 0;
static volatile uint8_t g_last_ack_pipe = 0xFF;
static uint8_t g_paired = 0;
static uint8_t g_pairing_mode = 0;
static uint8_t g_pair_seq = 0;
static uint8_t g_pair_verify = 0;
static uint8_t g_pair_verify_pipe = 3;
static uint8_t g_pair_old_pfx = 0;
static volatile uint8_t g_pair_verify_cnt = 0;
static volatile uint8_t g_pair_verify_hit_pipe = 0;
static uint32_t g_pair_verify_start_us = 0;
static uint8_t g_pair_rec[48];
static uint8_t g_pair_ack_len = 0;
static uint8_t g_pair_ack_data[60];
static uint8_t g_ch_group = 0;
static uint8_t g_ch_table[4] = { 3, 5, 41, 80 };
static uint8_t g_kbd_ch_idx = 0;   /* 0 or 1 */
static uint8_t g_mouse_ch_idx = 2; /* 2 or 3 */
static uint8_t g_cur_ch = 82;
static uint8_t g_base0[4] = { 0x08, 0x10, 0x03, 0x04 };
static uint8_t g_base1[4] = { 0xE7, 0xE7, 0xE7, 0xE7 };
static uint8_t g_prefix[4] = { 0xF3, 0xC2, 0xC3, 0xC4 };
static uint8_t g_last_pid[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
static uint32_t g_last_crc[4] = { 0 };
static uint16_t g_tdm_cnt[4] = { 0 };
static volatile uint16_t g_last_slot_us[4] = { 0 };
static volatile uint8_t  g_slot_pipe = 3U; /* 3 = Mouse (500..999 us), 2 = Keyboard (0..499 us) */
static volatile uint32_t g_mouse_idle = 0, g_mouse_move_idle = 0, g_kbd_idle = 0;
static volatile uint16_t g_mouse_miss_ticks = 0, g_kbd_miss_ticks = 0;
static volatile bool g_want_kbd = false;
static volatile uint8_t g_kbd_dwell = 0;
static volatile uint32_t g_last_kbd_visit_us = 0;
static volatile uint32_t g_last_resume_us = 0;
static volatile bool g_mouse_only_slice = false;

/* Stock ASUS Omni per-pipe PRX ACK payload FIFO (0x18f90 / 0x1a054 / 0x15ecc):
 * Delivers 'IN' replies (0xC1 awake, 0xD2 PM_Rn, 0xFD, and 300 ms 0xD5 LED/keepawake)
 * on the NEXT packet from that pipe, matching Nordic nrf_esb PRX semantics 100%! */
typedef struct {
    uint8_t len;
    uint8_t data[8];
} ack_pkt_t;
#define ACKQ_SZ 4
static volatile ack_pkt_t g_ackq[4][ACKQ_SZ];
static volatile uint8_t   g_ackq_head[4] = { 0 };
static volatile uint8_t   g_ackq_tail[4] = { 0 };
static volatile bool      g_ack_inflight[4] = { false };
static volatile bool      g_dev_conn[4] = { false };
static volatile uint32_t  g_dev_last_us[4] = { 0 };
static volatile uint8_t   g_kbd_leds = 0;
static uint32_t           g_last_d5_us = 0;

static inline void ackq_push(uint8_t pipe, const uint8_t *data, uint8_t len) {
    if (pipe >= 4 || len > 8) return;
    uint8_t next = (uint8_t)((g_ackq_head[pipe] + 1U) & (ACKQ_SZ - 1U));
    if (next == g_ackq_tail[pipe]) return;
    g_ackq[pipe][g_ackq_head[pipe]].len = len;
    for (uint8_t i = 0; i < len; i++) g_ackq[pipe][g_ackq_head[pipe]].data[i] = data[i];
    g_ackq_head[pipe] = next;
}

static inline void ackq_push_in5(uint8_t pipe, uint8_t cmd) {
    uint8_t p[5] = { 'I', 'N', 5U, cmd, (uint8_t)(('I' + 'N' + 5U + cmd) & 0xFFU) };
    ackq_push(pipe, p, 5U);
}

static inline void ackq_push_d5(void) {
    uint8_t leds = g_kbd_leds;
    uint8_t p[7] = { 'I', 'N', 7U, 0xD5U, 1U, leds, (uint8_t)(('I' + 'N' + 7U + 0xD5U + 1U + leds) & 0xFFU) };
    ackq_push(2U, p, 7U);
}

/* Accumulator for mouse & keyboard USB HID reports */
static int32_t acc_dx = 0, acc_dy = 0;
static int32_t acc_wheel = 0;
static uint8_t cur_buttons = 0;
static bool    mouse_dirty = false;

static uint8_t cur_kbd_mod = 0;
static uint8_t cur_kbd_bmp[19];
static uint8_t mouse_kbd_mod = 0;
static uint8_t mouse_kbd_bmp[19];
static bool    kbd_dirty = false;

static volatile esb_stats_t g_stats;
static uint8_t g_last_m_len = 0, g_last_m_pkt[16];
static uint8_t g_last_k_len = 0, g_last_k_pkt[16];

/* Oscilloscope gap & CRC trace (freezes on first >10ms RF mouse gap while moving!) */
typedef struct {
    uint8_t dt_100us; /* time since prev event in 100us units (sat 255) */
    uint8_t ev;       /* 1=RX_M, 2=RX_K, 3=CRC_M, 4=CRC_K, 5=SW_M, 6=SW_K, 7=GAP! */
    uint8_t ch;
    uint8_t info;     /* len or pipe/state */
} esb_tr_t;
#define TR_SZ 12
static esb_tr_t g_tr[TR_SZ];
static uint8_t  g_tr_head = 0;
static bool     g_tr_frozen = false;
static uint32_t g_tr_last_us = 0;
static uint32_t g_last_m_rx_us = 0, g_last_m_hid_us = 0;
static uint16_t g_max_rf_gap_ms = 0, g_max_hid_gap_ms = 0;
static uint8_t  g_crc_m_info[4], g_crc_k_info[4]; /* [ch, match, len, b0] */

static inline void tr_log(uint8_t ev, uint8_t ch, uint8_t info) {
    if (g_tr_frozen) return;
    uint32_t now = micros();
    uint32_t dt = (now - g_tr_last_us) / 100U;
    g_tr_last_us = now;
    g_tr[g_tr_head].dt_100us = (dt > 255U) ? 255U : (uint8_t)dt;
    g_tr[g_tr_head].ev = ev;
    g_tr[g_tr_head].ch = ch;
    g_tr[g_tr_head].info = info;
    g_tr_head = (uint8_t)((g_tr_head + 1U) % TR_SZ);
}

static inline void esb_apply_ch(uint8_t ch) {
    g_cur_ch = ch;
    g_stats.cur_ch = ch;
    RADIO_FREQUENCY = ch;
    if (g_paired && !g_pairing_mode) {
        if (g_pair_verify) {
            /* Listen simultaneously on BOTH Pipe 1 (old seq=0 prefix) AND Pipe 2/3 (new seq=1 prefix)! */
            RADIO_RXADDRESSES = BIT(1) | BIT(2) | BIT(3);
        } else {
            /* Exact stock Omni UNIFY_C pipe isolation:
             *   g_slot_pipe == 2 (0..499 us):   Keyboard ONLY (Pipe 2, locked to ch 3 once connected)
             *   g_slot_pipe == 3 (500..999 us): Mouse ONLY    (Pipe 3, locked to ch 80 once connected) */
            RADIO_RXADDRESSES = (g_slot_pipe == 2U) ? BIT(2) : BIT(3);
        }
        g_stats.kbd_ch   = g_ch_table[g_kbd_ch_idx];
        g_stats.mouse_ch = g_ch_table[g_mouse_ch_idx];
    } else {
        RADIO_RXADDRESSES = BIT(0);
    }
}

static void esb_configure_radio_hw(void) {
    RADIO_INTENCLR = 0xFFFFFFFFUL;
    RADIO_SHORTS = 0;
    RADIO_TASKS_DISABLE = 1;
    while (RADIO_STATE != 0) {}

    RADIO_MODE = 4;            /* Ble_2Mbit */
    RADIO_TXPOWER = 0x08;      /* +8 dBm */
    RADIO_MODECNF0 = 0x00000201UL; /* Fast ramp-up (40 us) */
    RADIO_PCNF0 = 0x00030008UL;/* LFLEN=8, S0LEN=0, S1LEN=3 */
    RADIO_PCNF1 = 0x01040055UL;/* MAXLEN=85, BALEN=4, BIG-ENDIAN, WHITEEN=0 */
    RADIO_CRCCNF = 3;          /* 24-bit CRC */
    RADIO_CRCPOLY = 0x0010065BUL;
    RADIO_CRCINIT = 0x00FFFFFFUL;
    RADIO_TIFS = 150;

    RADIO_BASE0 = esb_base_conv(g_base0);
    RADIO_BASE1 = esb_base_conv(g_base1);
    RADIO_PREFIX0 = esb_prefix_conv(g_prefix);
    RADIO_PREFIX1 = 0;

    esb_apply_ch(g_cur_ch);
}

static void esb_start_rx(void) {
    if (g_paused) return;
    g_sending_ack = false;
    RADIO_MODECNF0 = 0x00000201UL; /* Fast ramp-up (40 us), exact match to stock 0x15af8 */
    RADIO_TIFS = 150U;             /* Exact 150 us hardware TIFS turnaround for ESB ACK */
    RADIO_PACKETPTR = (uint32_t)rx_buf;
    RADIO_EVENTS_READY = 0;
    RADIO_EVENTS_ADDRESS = 0;
    RADIO_EVENTS_END = 0;
    RADIO_EVENTS_DISABLED = 0;
    /* Exact match to stock nrf_esb (0x15e1e): hardware DISABLED_TXEN fires ACK at EXACTLY 150 us TIFS! */
    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE | RADIO_SHORTS_DISABLED_TXEN;
    RADIO_INTENSET = BIT(4); /* DISABLED */
    RADIO_TASKS_RXEN = 1;
}

void RADIO_IRQHandler(void) {
    if (ble_aircis_owns_radio()) {
        ble_aircis_radio_irq();
        return;
    }
    if (RADIO_EVENTS_DISABLED) {
        RADIO_EVENTS_DISABLED = 0;
        if (g_paused) {
            RADIO_INTENCLR = 0xFFFFFFFFUL;
            return;
        }
        if (g_sending_ack) {
            /* ACK TX finished -> immediately resume single-channel dual-pipe RX (ZERO channel switch!) */
            g_stats.tx_ack++;
            if (g_pending_ch) {
                uint8_t pch = g_pending_ch;
                g_pending_ch = 0;
                esb_apply_ch(pch);
            }
            esb_start_rx();
            return;
        }
        /* RX finished */
        if (RADIO_CRCSTATUS & 1) {
            uint8_t pipe = (uint8_t)(RADIO_RXMATCH & 0x07);
            uint8_t len  = rx_buf[0];
            uint8_t s1   = rx_buf[1];
            uint8_t pid  = (s1 >> 1) & 0x03;
            uint8_t noack = s1 & 0x01;
            uint32_t crc = RADIO_RXCRC;

            if (len > 85) len = 85;
            g_stats.rx_ok++;
            /* Duplicate filter (same PID + same CRC on same pipe) */
            bool dup = (pipe < 4) && (pid == g_last_pid[pipe]) && (crc == g_last_crc[pipe]);
            if (pipe < 4) {
                g_last_pid[pipe] = pid;
                g_last_crc[pipe] = crc;
                /* Non-duplicate packet confirms peripheral received the previous ACK payload! */
                if (!dup && g_ack_inflight[pipe]) {
                    g_ackq_tail[pipe] = (uint8_t)((g_ackq_tail[pipe] + 1U) & (ACKQ_SZ - 1U));
                    g_ack_inflight[pipe] = false;
                }
            }

            /* Reset idle & per-channel miss counters immediately in IRQ (even on duplicates!) */
            if (pipe < 4) g_dev_last_us[pipe] = micros();
            if (g_pair_verify && (pipe == g_pair_verify_pipe || pipe == 1U) && g_pair_verify_cnt < 250U) {
                g_pair_verify_hit_pipe = pipe;
                g_pair_verify_cnt++;
            }
            if (pipe == 3) {
                if (!dup && len > 1) {
                    uint32_t now_m = micros();
                    if (g_last_m_rx_us && g_mouse_move_idle < 50U) {
                        uint32_t gap_ms = (now_m - g_last_m_rx_us) / 1000U;
                        if (gap_ms < 200U && gap_ms > g_max_rf_gap_ms) g_max_rf_gap_ms = (uint16_t)gap_ms;
                        if (gap_ms >= 10U && gap_ms < 200U && !g_tr_frozen) {
                            tr_log(7, g_cur_ch, (uint8_t)(gap_ms > 255U ? 255U : gap_ms));
                            g_tr_frozen = true;
                        }
                    }
                    g_last_m_rx_us = now_m;
                }
                tr_log(1, g_cur_ch, dup ? (uint8_t)(len | 0x80U) : len);
                g_mouse_idle = 0;
                g_mouse_miss_ticks = 0;
            } else if (pipe == 2) {
                tr_log(2, g_cur_ch, dup ? (uint8_t)(len | 0x80U) : len);
                g_kbd_idle = 0;
                g_kbd_miss_ticks = 0;
            }

            if (!dup && len > 0) {
                uint8_t next = (uint8_t)((rxq_head + 1) & (RXQ_SZ - 1));
                if (next != rxq_tail) {
                    rxq[rxq_head].pipe = pipe;
                    rxq[rxq_head].len = len;
                    my_memcpy((void *)rxq[rxq_head].data, &rx_buf[2], len);
                    rxq_head = next;
                } else {
                    g_stats.rxq_ovf++;
                }
            }

            /* Send hardware ESB ACK:
             * 1) Pairing mode HKPR payload (pipe 0)
             * 2) Queued stock 'IN' ACK payload when (rx_buf[2] & 0x04) == 0 (exact match to stock 0x17e98)
             * 3) Exact stock ASUS Omni UNIFY_C 0x55 0xD5 0x02 TDM slot-sync (0x18022..0x180bc & 0x18b24):
             *    - Pipe 2 (Keyboard): r1=0 (locks strictly to {ch 3, ch 9}!), r2=min(t_slot, 400)/10
             *    - Pipe 3 (Mouse):    r1=3 (locks strictly to {ch 45, ch 80}!), r2=min(t_slot+100, 600)/10
             *    - r3 = (TIMER3->CC[0] % 1000) / 5 (exact USB SOF phase in 5 us ticks)
             *    -> Neither peripheral EVER sweeps onto the other's channel -> 0% RF collisions! */
            (void)noack;
            bool sync_req = (len > 0) && ((rx_buf[2] & 0x04U) != 0);
            bool allow_in_ack = !sync_req;
            if (g_pairing_mode && pipe == 0 && g_pair_ack_len > 0) {
                tx_ack_buf[0] = g_pair_ack_len;
                tx_ack_buf[1] = (uint8_t)(pid << 1);
                my_memcpy(&tx_ack_buf[2], g_pair_ack_data, g_pair_ack_len);
            } else if (!g_pairing_mode && allow_in_ack && (pipe == 2 || pipe == 3) && g_ackq_tail[pipe] != g_ackq_head[pipe]) {
                const volatile ack_pkt_t *ap = &g_ackq[pipe][g_ackq_tail[pipe]];
                tx_ack_buf[0] = ap->len;
                tx_ack_buf[1] = (uint8_t)(pid << 1);
                for (uint8_t i = 0; i < ap->len; i++) tx_ack_buf[2 + i] = ap->data[i];
                g_ack_inflight[pipe] = true;
            } else if (!g_pairing_mode && (pipe == 2 || pipe == 3)) {
                /* Hardware PPI CH[14] captured TIMER3->CC[3] on RADIO->EVENTS_CRCOK (exact us since USB SOF)!
                 * 0..499 us = Keyboard slot (Pipe 2); 500..999 us = Mouse slot (Pipe 3) -> 0.000 ppm drift! */
                uint32_t t_sof = TMR_CC(TIMER3_BASE, 3);
                if (t_sof >= 1000U) t_sof %= 1000U;
                uint32_t t_slot = (pipe == 2U)
                    ? ((t_sof < 500U) ? t_sof : 400U)
                    : ((t_sof >= 500U) ? (t_sof - 500U) : 0U);
                g_last_slot_us[pipe] = (uint16_t)t_slot;
                if (sync_req || (++g_tdm_cnt[pipe] >= 50U)) {
                    g_tdm_cnt[pipe] = 0;
                    uint8_t r1, r2;
                    if (pipe == 2U) {
                        uint32_t off = (t_slot > 400U) ? 400U : t_slot;
                        r1 = 0U; /* Always command Keyboard to clean ch 3 (idx 0)! */
                        r2 = (uint8_t)(off / 10U);
                        g_kbd_ch_idx = 0U;
                    } else {
                        uint32_t off = t_slot + 100U; /* exact stock 0x180b0 */
                        if (off > 600U) off = 600U;
                        r1 = 3U; /* Always command Mouse to clean ch 80 (idx 3)! */
                        r2 = (uint8_t)(off / 10U);
                        g_mouse_ch_idx = 3U;
                    }
                    uint8_t phase5 = (uint8_t)(t_sof / 5U);
                    tx_ack_buf[0] = 7U;
                    tx_ack_buf[1] = (uint8_t)(pid << 1);
                    tx_ack_buf[2] = 0x55U;
                    tx_ack_buf[3] = 0xD5U;
                    tx_ack_buf[4] = 0x02U;
                    tx_ack_buf[5] = r1;
                    tx_ack_buf[6] = r2;
                    tx_ack_buf[7] = phase5;
                    tx_ack_buf[8] = (uint8_t)((0x55U + 0xD5U + 0x02U + r1 + r2 + phase5) & 0xFFU);
                } else {
                    tx_ack_buf[0] = 0;
                    tx_ack_buf[1] = (uint8_t)(pid << 1);
                }
            } else {
                tx_ack_buf[0] = 0;         /* Empty ACK payload */
                tx_ack_buf[1] = (uint8_t)(pid << 1);
            }

            /* Queue stock ASUS Omni PRX replies for the NEXT packet on this pipe (exact nrf_esb timing!) */
            if (!dup && !g_pairing_mode && (pipe == 2 || pipe == 3)) {
                if (!g_dev_conn[pipe]) {
                    g_dev_conn[pipe] = true;
                    ackq_push_in5(pipe, 0xC1U); /* 0x1045c: USB awake normal mode (=RF_C) */
                    if (pipe == 2) ackq_push_d5();
                }
                if (len >= 6 && rx_buf[2] == 0x02 && rx_buf[3] == 'I' && rx_buf[4] == 'N') {
                    uint8_t cmd = rx_buf[6];
                    if (cmd == 0xFFU) {
                        ackq_push_in5(pipe, 0xD2U); /* 0x1043a: PM_Rn (host running/awake) */
                    } else if (cmd == 0xFDU) {
                        if (pipe == 2) ackq_push_d5(); /* 0x103e6: keyboard LED/keepawake sync */
                        ackq_push_in5(pipe, 0xFDU);    /* 0x103ea: echo 0xFD */
                    }
                }
            }
            RADIO_TXADDRESS = pipe;
            RADIO_PACKETPTR = (uint32_t)tx_ack_buf;
            RADIO_MODECNF0 = 0x00000201UL; /* Fast 40 us ramp-up; hardware TIFS=150 us fires TX at exact 150 us! */
            g_last_ack_pipe = pipe;
            g_sending_ack = true;
            RADIO_EVENTS_DISABLED = 0;
            /* Clear DISABLED_TXEN so radio disables cleanly after ACK TX finishes (no manual TXEN needed!) */
            RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE;
            return;
        } else {
            /* CRC error: cancel hardware TIFS DISABLED_TXEN turnaround immediately! */
            RADIO_SHORTS = 0;
            RADIO_TASKS_DISABLE = 1;
            while (RADIO_STATE != 0) {}
            RADIO_EVENTS_DISABLED = 0;
            g_stats.rx_crc_err++;
            uint8_t rm = (uint8_t)(RADIO_RXMATCH & 0x07);
            if (g_cur_ch == g_ch_table[0] || g_cur_ch == g_ch_table[1]) {
                g_stats.mouse_nodelta++; /* repurposed X-ray: crc_kch */
                g_crc_k_info[0] = g_cur_ch; g_crc_k_info[1] = rm; g_crc_k_info[2] = rx_buf[0]; g_crc_k_info[3] = rx_buf[2];
                tr_log(4, g_cur_ch, rx_buf[0]);
            } else {
                g_stats.ep1_busy_skips++; /* repurposed X-ray: crc_mch */
                g_crc_m_info[0] = g_cur_ch; g_crc_m_info[1] = rm; g_crc_m_info[2] = rx_buf[0]; g_crc_m_info[3] = rx_buf[2];
                tr_log(3, g_cur_ch, rx_buf[0]);
            }
            esb_start_rx();
        }
    }
}

static inline void esb_switch_ch_now(uint8_t ch) {
    if (g_cur_ch == ch) return;
    RADIO_INTENCLR = 0xFFFFFFFFUL;
    RADIO_SHORTS = 0;
    RADIO_TASKS_DISABLE = 1;
    while (RADIO_STATE != 0) {}
    RADIO_EVENTS_DISABLED = 0;
    esb_apply_ch(ch);
    esb_start_rx();
}

/* USB-SOF-Locked UNIFY_C 500 us TDM Scheduler on TIMER3 (0.000 ppm drift vs USB SOF!):
 *   - PPI CH[15]: USBD->EVENTS_SOF clears TIMER3 every 1.000 ms (CC[0]=1050 us fallback only if SOF stops)
 *   - CC[1] =   5 us -> Keyboard slot (0..499 us, {ch 3, ch 9}, Pipe 2)
 *   - CC[2] = 500 us -> Mouse slot    (500..999 us, {ch 45, ch 80}, Pipe 3)
 *   - PPI CH[14]: RADIO->EVENTS_CRCOK -> TIMER3->CC[3] captures exact arrival time inside USB frame! */
void TIMER3_IRQHandler(void) {
    bool ev1 = (TMR_EV_CMP(TIMER3_BASE, 1) != 0);
    bool ev2 = (TMR_EV_CMP(TIMER3_BASE, 2) != 0);
    if (ev1) TMR_EV_CMP(TIMER3_BASE, 1) = 0;
    if (ev2) TMR_EV_CMP(TIMER3_BASE, 2) = 0;

    if (g_paused || g_mouse_only_slice || g_esb_mode == 0 || !g_paired || g_pairing_mode || g_pair_verify) return;

    __disable_irq();
    if (ev1 && !g_paused) {
        /* Keyboard 500 us slot (0..499 us) — skip only if Air-CIS TX is imminent (<420 us) */
        if (!ble_aircis_soon_us(420U)) {
            g_slot_pipe = 2U;
            uint8_t kch = g_ch_table[g_kbd_ch_idx];
            if (g_cur_ch != kch) {
                if (g_sending_ack || RADIO_EVENTS_ADDRESS) {
                    g_pending_ch = kch;
                } else {
                    esb_switch_ch_now(kch);
                    tr_log(6U, kch, 0);
                }
            } else if (!g_sending_ack && !RADIO_EVENTS_ADDRESS) {
                RADIO_RXADDRESSES = BIT(2);
            }
        }
    }
    if (ev2 && !g_paused) {
        /* Mouse 500 us slot (500..999 us) */
        g_slot_pipe = 3U;
        uint8_t mch = g_ch_table[g_mouse_ch_idx];
        if (g_cur_ch != mch) {
            if (g_sending_ack || RADIO_EVENTS_ADDRESS) {
                g_pending_ch = mch;
            } else {
                esb_switch_ch_now(mch);
                tr_log(5U, mch, 0);
            }
        } else if (!g_sending_ack && !RADIO_EVENTS_ADDRESS) {
            RADIO_RXADDRESSES = BIT(3);
        }
    }
    __enable_irq();
}

/* TIMER1 1 ms housekeeping:
 * - While a device is NOT yet connected (!g_dev_conn[p]), sweep all 4 channels every 20 ms to catch
 *   freshly-paired devices on whichever initial channel they start on; on first packet, 0x55 0xD5 0x02
 *   immediately moves & locks Mouse permanently to clean ch 80 and Keyboard permanently to clean ch 3! */
void TIMER1_IRQHandler(void) {
    if (TMR_EV_CMP(TIMER1_BASE, 0)) {
        TMR_EV_CMP(TIMER1_BASE, 0) = 0;
        if (g_paused || g_esb_mode == 0 || !g_paired || g_pairing_mode) return;

        if (g_pair_verify) {
            /* Fast 4 ms 4-channel sweep dedicated to newly paired pipe (exact stock 0x100ce state 3!) */
            if (g_pair_verify_cnt == 0 && ++g_mouse_miss_ticks >= 4U) {
                g_mouse_miss_ticks = 0;
                if (g_pair_verify_pipe == 3U) {
                    g_mouse_ch_idx = (uint8_t)((g_mouse_ch_idx + 1U) & 3U);
                    uint8_t ch = g_ch_table[g_mouse_ch_idx];
                    if (!g_sending_ack && !RADIO_EVENTS_ADDRESS) esb_switch_ch_now(ch);
                    else g_pending_ch = ch;
                } else {
                    g_kbd_ch_idx = (uint8_t)((g_kbd_ch_idx + 1U) & 3U);
                    uint8_t ch = g_ch_table[g_kbd_ch_idx];
                    if (!g_sending_ack && !RADIO_EVENTS_ADDRESS) esb_switch_ch_now(ch);
                    else g_pending_ch = ch;
                }
            }
            TMR_CC(TIMER1_BASE, 0) = 1000U;
            return;
        }

        if (g_mouse_idle < 4000) g_mouse_idle++;
        if (g_mouse_move_idle < 4000) g_mouse_move_idle++;
        if (g_kbd_idle < 4000) g_kbd_idle++;
        if (!g_dev_conn[3] && ++g_mouse_miss_ticks >= 20U) {
            g_mouse_miss_ticks = 0;
            g_mouse_ch_idx = (uint8_t)((g_mouse_ch_idx + 1U) & 3U);
        }
        if (!g_dev_conn[2] && ++g_kbd_miss_ticks >= 20U) {
            g_kbd_miss_ticks = 0;
            g_kbd_ch_idx = (uint8_t)((g_kbd_ch_idx + 1U) & 3U);
        }
        TMR_CC(TIMER1_BASE, 0) = 1000U;
    }
}

static void update_ch_table(uint8_t seed) {
    uint8_t g = (uint8_t)(seed % 18U);
    g_ch_group = g;
    g_ch_table[0] = 3;
    g_ch_table[1] = (uint8_t)(5 + 2 * g);
    g_ch_table[2] = (uint8_t)(41 + 2 * g);
    g_ch_table[3] = 80;
}

void esb_omni_read_flash_rec(uint8_t out48[48]) {
    my_memcpy(out48, (const void *)OMNI_FLASH_PAIR_ADDR, 48);
}

void esb_omni_init(void) {
    my_memset((void *)&g_stats, 0, sizeof(g_stats));
    my_memset(cur_kbd_bmp, 0, sizeof(cur_kbd_bmp));
    my_memset(mouse_kbd_bmp, 0, sizeof(mouse_kbd_bmp));

    uint8_t rec[48];
    esb_omni_read_flash_rec(rec);
    if (rec[0] == 0x01) {
        g_paired = 1;
        g_pairing_mode = 0;
        update_ch_table(rec[1]);
        my_memcpy(g_base1, &rec[4], 4);
        my_memcpy(g_prefix, &rec[8], 4);
        g_mouse_ch_idx = 3; /* Start on ch 80 (2480 MHz, 100% clear of Wi-Fi ch 6!) */
        g_cur_ch = g_ch_table[3];
    } else {
        g_paired = 0;
        g_pairing_mode = 0;
        g_cur_ch = 82;
    }

    g_stats.paired = g_paired;
    g_stats.ch_group = g_ch_group;
    g_stats.cur_ch = g_cur_ch;
    g_stats.mouse_ch = g_ch_table[g_mouse_ch_idx];
    g_stats.kbd_ch = g_ch_table[g_kbd_ch_idx];
    my_memcpy((void *)g_stats.base1, g_base1, 4);
    my_memcpy((void *)g_stats.prefix, g_prefix, 4);

    esb_configure_radio_hw();
    nvic_enable_irq(IRQ_RADIO, 1);
    esb_start_rx();

    /* TIMER3 + PPI CH[14..15]: USB-SOF-locked 500 us UNIFY_C TDM scheduler (0.000 ppm drift!):
     *   - PPI CH[15]: USBD->EVENTS_SOF clears TIMER3 every 1.000 ms (CC[0]=1050 us fallback only)
     *   - PPI CH[14]: RADIO->EVENTS_CRCOK -> TIMER3->TASKS_CAPTURE[3] (exact packet SOF arrival!)
     *   - CC[1] =   5 us -> Keyboard slot (0..499 us, {ch 3, ch 9}, Pipe 2)
     *   - CC[2] = 500 us -> Mouse slot    (500..999 us, {ch 45, ch 80}, Pipe 3) */
    TMR_STOP(TIMER3_BASE) = 1;
    TMR_MODE(TIMER3_BASE) = 0;
    TMR_BITMODE(TIMER3_BASE) = 3;
    TMR_PRESCALER(TIMER3_BASE) = 4; /* 1 MHz = 1 us */
    TMR_CC(TIMER3_BASE, 0) = 1050U; /* Fallback wrap only if USB SOF stops */
    TMR_CC(TIMER3_BASE, 1) = 5U;    /* Keyboard slot start */
    TMR_CC(TIMER3_BASE, 2) = 500U;  /* Mouse slot start */
    TMR_SHORTS(TIMER3_BASE) = BIT(0); /* COMPARE0_CLEAR fallback */
    TMR_EV_CMP(TIMER3_BASE, 0) = 0;
    TMR_EV_CMP(TIMER3_BASE, 1) = 0;
    TMR_EV_CMP(TIMER3_BASE, 2) = 0;
    TMR_INTENSET(TIMER3_BASE) = BIT(17) | BIT(18); /* COMPARE1 | COMPARE2 */
    nvic_enable_irq(IRQ_TIMER3, 2);
    TMR_CLEAR(TIMER3_BASE) = 1;
    TMR_START(TIMER3_BASE) = 1;
    PPI_CH_EEP(14) = (uint32_t)&RADIO_EVENTS_CRCOK;
    PPI_CH_TEP(14) = (uint32_t)&TMR_CAPTURE(TIMER3_BASE, 3);
    PPI_CH_EEP(15) = (uint32_t)&USBD_EVENTS_SOF;
    PPI_CH_TEP(15) = (uint32_t)&TMR_CLEAR(TIMER3_BASE);
    PPI_CHENSET = BIT(14) | BIT(15);

    /* TIMER1: 1 ms housekeeping + backup channel hop timer */
    TMR_STOP(TIMER1_BASE) = 1;
    TMR_MODE(TIMER1_BASE) = 0;
    TMR_BITMODE(TIMER1_BASE) = 3;
    TMR_PRESCALER(TIMER1_BASE) = 4; /* 1 MHz */
    TMR_CC(TIMER1_BASE, 0) = 1000U;
    TMR_SHORTS(TIMER1_BASE) = BIT(0); /* COMPARE0_CLEAR */
    TMR_EV_CMP(TIMER1_BASE, 0) = 0;
    TMR_INTENSET(TIMER1_BASE) = BIT(16); /* COMPARE0 */
    nvic_enable_irq(IRQ_TIMER1, 2);
    TMR_CLEAR(TIMER1_BASE) = 1;
    TMR_START(TIMER1_BASE) = 1;
}

void esb_omni_pause(void) {
    __disable_irq();
    g_paused = true;
    RADIO_INTENCLR = 0xFFFFFFFFUL;
    RADIO_SHORTS = 0;
    RADIO_TASKS_DISABLE = 1;
    while (RADIO_STATE != 0) {}
    RADIO_EVENTS_DISABLED = 0;
    __enable_irq();
}

void esb_omni_resume(void) {
    __disable_irq();
    if (g_esb_mode == 0) {
        g_paused = true;
        __enable_irq();
        return;
    }
    g_paused = false;
    g_mouse_only_slice = false;
    g_pending_ch = 0;
    g_last_resume_us = micros();
    /* Resume directly into whichever USB-SOF 500 us slot TIMER3 is currently in (ZERO phase reset across Air-CIS!) */
    if (g_paired && !g_pairing_mode) {
        if (g_pair_verify) {
            g_slot_pipe = g_pair_verify_pipe;
            g_cur_ch = (g_pair_verify_pipe == 3U) ? g_ch_table[g_mouse_ch_idx] : g_ch_table[g_kbd_ch_idx];
        } else {
            TMR_CAPTURE(TIMER3_BASE, 4) = 1;
            uint32_t t_now = TMR_CC(TIMER3_BASE, 4);
            if (t_now < 500U && !ble_aircis_soon_us(420U)) {
                g_slot_pipe = 2U;
                g_cur_ch = g_ch_table[g_kbd_ch_idx];
            } else {
                g_slot_pipe = 3U;
                g_cur_ch = g_ch_table[g_mouse_ch_idx];
            }
        }
        g_stats.cur_ch = g_cur_ch;
    }
    esb_configure_radio_hw();
    esb_start_rx();
    __enable_irq();
}

void esb_omni_resume_mouse_slice(void) {
    __disable_irq();
    if (g_esb_mode == 0 || !g_paired || g_pairing_mode) {
        g_paused = true;
        __enable_irq();
        return;
    }
    g_paused = false;
    g_mouse_only_slice = true;
    g_pending_ch = 0;
    g_want_kbd = false;
    g_kbd_dwell = 0;
    g_cur_ch = g_ch_table[g_mouse_ch_idx];
    g_stats.cur_ch = g_cur_ch;
    TMR_CC(TIMER1_BASE, 0) = 1500U;
    TMR_CLEAR(TIMER1_BASE) = 1;
    TMR_EV_CMP(TIMER1_BASE, 0) = 0;
    esb_configure_radio_hw();
    esb_start_rx();
    __enable_irq();
}

void esb_omni_set_mode(uint8_t mode) {
    g_esb_mode = mode;
    if (!ble_aircis_owns_radio()) {
        if (mode == 0) {
            esb_omni_pause();
        } else {
            esb_omni_resume();
        }
    }
}

uint8_t esb_omni_get_mode(void) {
    return g_esb_mode;
}

static void nvmc_save_3f000(const uint8_t rec48[48]) {
    /* Erase & write 48-byte Omni pairing record at 0x3F000 (safe NVMC page) */
    uint32_t words[12];
    my_memcpy(words, rec48, 48);
    __disable_irq();
    NVMC_CONFIG = 2; /* EEN */
    while (!(NVMC_READY & 1)) {}
    NVMC_ERASEPAGE = OMNI_FLASH_PAIR_ADDR;
    while (!(NVMC_READY & 1)) {}
    NVMC_CONFIG = 1; /* WEN */
    while (!(NVMC_READY & 1)) {}
    volatile uint32_t *dst = (volatile uint32_t *)OMNI_FLASH_PAIR_ADDR;
    for (int i = 0; i < 12; i++) {
        dst[i] = words[i];
        while (!(NVMC_READY & 1)) {}
    }
    NVMC_CONFIG = 0; /* REN */
    while (!(NVMC_READY & 1)) {}
    __enable_irq();
}

static void pair_load_ack(uint8_t seq) {
    uint16_t sum = 0;
    for (int i = 0; i < 44; i++) sum += g_pair_rec[i];
    g_pair_rec[44] = (uint8_t)(sum & 0xFF);
    g_pair_rec[45] = (uint8_t)(sum >> 8);
    g_pair_ack_data[0] = 'H';
    g_pair_ack_data[1] = 'K';
    g_pair_ack_data[2] = 'P';
    g_pair_ack_data[3] = 'R';
    g_pair_ack_data[4] = seq;
    my_memcpy(&g_pair_ack_data[5], g_pair_rec, 48);
    g_pair_ack_len = 53;
}

void esb_omni_enter_pairing(void) {
    esb_omni_pause();
    esb_omni_read_flash_rec(g_pair_rec);
    if (g_pair_rec[0] != 0x01) {
        my_memset(g_pair_rec, 0, 48);
        g_pair_rec[0] = 0x01;
        g_pair_rec[1] = (uint8_t)(micros() % 18U);
        uint32_t d0 = FICR_DEVICEID0, d1 = FICR_DEVICEID1;
        my_memcpy(&g_pair_rec[4], &d0, 4);
        my_memcpy(&g_pair_rec[8], &d1, 4);
        g_pair_rec[10] |= 0x80;
        g_pair_rec[11] |= 0x80;
        if (g_pair_rec[10] == g_pair_rec[11]) g_pair_rec[11] = (uint8_t)((g_pair_rec[11] + 1) | 0x80);
    }
    if (g_pair_rec[12] == 0) {
        /* Keyboard-bundled Omni receivers can ship with a blank 12-byte serial in 0x3F000[12..23];
         * populate a non-zero ASCII placeholder during pairing. */
        static const uint8_t default_sn[12] = { 'R','O','G','O','M','N','I','0','0','0','0','1' };
        my_memcpy(&g_pair_rec[12], default_sn, 12);
    }
    g_pair_seq = 0;
    g_pair_verify = 0;
    g_pair_verify_cnt = 0;
    g_last_pid[0] = 0xFF;
    g_last_crc[0] = 0;
    pair_load_ack(0);
    g_pairing_mode = 1;
    g_cur_ch = 80;
    g_base0[0] = 'K'; g_base0[1] = 'B'; g_base0[2] = 'M'; g_base0[3] = 'S';
    g_prefix[0] = 0xA1;
    g_stats.pairing_mode = 1;
    g_stats.cur_ch = 80;
    esb_omni_resume();
}

void esb_omni_set_addr(uint8_t ch_group, const uint8_t base1[4], const uint8_t prefix[4]) {
    esb_omni_pause();
    g_paired = 1;
    g_pairing_mode = 0;
    if (!g_pair_verify) g_stats.pairing_mode = 0;
    update_ch_table(ch_group);
    my_memcpy(g_base1, base1, 4);
    my_memcpy(g_prefix, prefix, 4);
    g_cur_ch = g_ch_table[3];
    g_stats.paired = 1;
    g_stats.ch_group = g_ch_group;
    g_stats.cur_ch = g_cur_ch;
    g_stats.mouse_ch = g_ch_table[g_mouse_ch_idx];
    g_stats.kbd_ch = g_ch_table[g_kbd_ch_idx];
    my_memcpy((void *)g_stats.base1, g_base1, 4);
    my_memcpy((void *)g_stats.prefix, g_prefix, 4);
    esb_omni_resume();
}

bool esb_omni_write_flash_rec(const uint8_t rec48[48]) {
    if (rec48[0] != 0x01) return false;
    uint16_t sum = 0;
    for (int i = 0; i < 44; i++) sum += rec48[i];
    uint16_t stored = (uint16_t)(rec48[44] | (rec48[45] << 8));
    if (sum != stored) return false;
    esb_omni_pause();
    g_pair_verify = 0;
    g_pairing_mode = 0;
    g_stats.pairing_mode = 0;
    nvmc_save_3f000(rec48);
    esb_omni_set_addr(rec48[1], &rec48[4], &rec48[8]);
    return true;
}

/* Exact stock Omni Mouse sub-packet decoder (from 0xf1cc) */
static void decode_mouse_pkt(const uint8_t *pkt, uint8_t total_len) {
    uint8_t pos = 0;
    while (pos + 2 <= total_len) {
        const uint8_t *p = &pkt[pos];
        uint8_t b0 = p[0];
        uint8_t b1 = p[1];
        if ((b0 & 0x03) != 1) break;

        uint8_t sub_len = (b1 & 0x80) ? (uint8_t)((b1 >> 1) & 0x1F) : (uint8_t)(total_len - pos);
        if (sub_len < 2 || pos + sub_len > total_len) sub_len = (uint8_t)(total_len - pos);

        uint8_t off = (b0 & 0x08) ? 4 : 2;
        int8_t wheel = 0;
        if ((b0 & 0x10) && off < sub_len) {
            uint8_t w6 = p[off++] & 0x3F;
            wheel = (w6 & 0x20) ? (int8_t)(w6 | 0xC0) : (int8_t)w6;
        }
        uint8_t btns = 0;
        if ((b0 & 0x40) && off < sub_len) {
            btns = p[off++];
        }
        int16_t dx = 0, dy = 0;
        if ((b1 & 0x01) && off < sub_len) {
            uint8_t mb[4] = { 0, 0, 0, 0 };
            uint8_t rem = (uint8_t)(sub_len - off);
            if (rem > 4) rem = 4;
            my_memcpy(mb, &p[off], rem);
            dx = (int16_t)(mb[0] | (mb[1] << 8));
            dy = (int16_t)(mb[2] | (mb[3] << 8));
            off = (uint8_t)(off + rem);
        }

        if (dx || dy || wheel || btns != cur_buttons) {
            g_mouse_move_idle = 0;
            acc_dx += dx;
            acc_dy += dy;
            acc_wheel += wheel;
            cur_buttons = btns;
            mouse_dirty = true;
        }

        /* Exact stock Omni 0x15982 / 0xe952: trailing 0xD0 mouse-originated keyboard report
         * (supports any onboard mouse-to-keyboard keybindings such as Enter / Backspace on side buttons!) */
        if (((b0 & 0x83U) == 0x81U) && off < sub_len && p[off] == 0xD0U) {
            const uint8_t *kd = &p[off + 1U];
            uint8_t klen = (uint8_t)(sub_len - off - 1U);
            uint8_t new_mod = 0;
            uint8_t new_bmp[19];
            my_memset(new_bmp, 0, 19);
            if (klen >= 1U) {
                new_mod = kd[0];
                if (klen == 20U) {
                    my_memcpy(new_bmp, &kd[1], 19);
                } else {
                    for (uint8_t i = 1U; i < klen && i <= 19U; i++) {
                        uint8_t kc = kd[i];
                        if (kc < 152U) new_bmp[kc >> 3] |= (uint8_t)(1U << (kc & 7U));
                    }
                }
            }
            bool changed = (new_mod != mouse_kbd_mod);
            for (int i = 0; i < 19 && !changed; i++) {
                if (new_bmp[i] != mouse_kbd_bmp[i]) changed = true;
            }
            if (changed) {
                mouse_kbd_mod = new_mod;
                my_memcpy(mouse_kbd_bmp, new_bmp, 19);
                kbd_dirty = true;
            }
        }

        if (!(b1 & 0x80) || sub_len == 0) break;
        pos += sub_len;
    }
}

/* Exact stock Omni Keyboard sub-packet decoder (from 0xe8d0) */
static void decode_kbd_pkt(const uint8_t *pkt, uint8_t total_len) {
    uint8_t pos = 0;
    while (pos + 2 <= total_len) {
        const uint8_t *p = &pkt[pos];
        uint8_t b0 = p[0];
        uint8_t b1 = p[1];
        if ((b0 & 0x03) != 1) break;

        uint8_t sub_len = (b1 & 0x80) ? (uint8_t)((b1 >> 1) & 0x3F) : (uint8_t)(total_len - pos);
        if (sub_len < 2 || pos + sub_len > total_len) sub_len = (uint8_t)(total_len - pos);

        uint8_t off = 2;
        uint8_t mod = 0;
        if ((b1 & 0x01) && off < sub_len) {
            mod = p[off++];
        }

        uint8_t nkeys = (uint8_t)((b0 >> 3) & 0x0F);
        uint8_t new_bmp[19];
        my_memset(new_bmp, 0, 19);
        if (nkeys == 15) {
            uint8_t cp = (sub_len - off >= 19) ? 19 : (uint8_t)(sub_len - off);
            my_memcpy(new_bmp, &p[off], cp);
        } else if (nkeys > 0) {
            for (uint8_t i = 0; i < nkeys && (off + i) < sub_len; i++) {
                uint8_t kc = p[off + i];
                if (kc < 152) {
                    new_bmp[kc >> 3] |= (uint8_t)(1U << (kc & 7));
                }
            }
        }
        bool changed = (mod != cur_kbd_mod);
        for (int i = 0; i < 19 && !changed; i++) {
            if (new_bmp[i] != cur_kbd_bmp[i]) changed = true;
        }
        if (changed) {
            cur_kbd_mod = mod;
            my_memcpy(cur_kbd_bmp, new_bmp, 19);
            kbd_dirty = true;
        }

        if (!(b1 & 0x80) || sub_len == 0) break;
        pos += sub_len;
    }
}

void esb_omni_poll(void) {
    while (rxq_tail != rxq_head) {
        rx_item_t item;
        __disable_irq();
        my_memcpy(&item, (const void *)&rxq[rxq_tail], sizeof(item));
        rxq_tail = (uint8_t)((rxq_tail + 1) & (RXQ_SZ - 1));
        __enable_irq();

        if (item.len < 1) continue;
        uint8_t ptype = item.data[0] & 0x03;

        if (g_pairing_mode && item.pipe == 0 && item.len >= 46 &&
            item.data[1] == 'H' && item.data[2] == 'K' && item.data[3] == 'P' && item.data[4] == 'R') {
            uint8_t seq = item.data[5];
            if (seq == 0) {
                g_last_m_len = item.len;
                my_memcpy(g_last_m_pkt, &item.data[36], (item.len > 36) ? ((item.len - 36 < 16) ? (uint8_t)(item.len - 36) : 16U) : 0U);
            } else {
                g_last_k_len = item.len;
                my_memcpy(g_last_k_pkt, &item.data[14], (item.len > 14) ? ((item.len - 14 < 16) ? (uint8_t)(item.len - 14) : 16U) : 0U);
            }
            if (seq == g_pair_seq) {
                g_pair_seq++;
                if (g_pair_seq == 1) {
                    /* Extract dev_type (0=kbd, 1=mouse) and PID (data[44..45]) per 0x15a26 */
                    uint8_t dev_type = item.data[41];
                    uint16_t pid16 = (uint16_t)(item.data[44] | (item.data[45] << 8));
                    g_pair_verify_pipe = (dev_type == 0) ? 2U : 3U;
                    g_pair_old_pfx = g_pair_rec[10 + ((dev_type == 0) ? 0 : 1)];
                    if (dev_type <= 1 && pid16 != 0) {
                        if (dev_type == 0) {
                            g_pair_rec[10] = (uint8_t)((g_pair_rec[10] + 1) | 0x80);
                            if (g_pair_rec[10] == g_pair_rec[11]) g_pair_rec[10]++;
                            g_pair_rec[31] = item.data[37];
                        } else {
                            g_pair_rec[11] = (uint8_t)((g_pair_rec[11] + 1) | 0x80);
                            if (g_pair_rec[11] == g_pair_rec[10]) g_pair_rec[11]++;
                        }
                        g_pair_rec[35 + dev_type] = dev_type;
                        g_pair_rec[38 + dev_type * 2] = (uint8_t)(pid16 & 0xFF);
                        g_pair_rec[39 + dev_type * 2] = (uint8_t)(pid16 >> 8);
                    }
                    pair_load_ack(1);
                } else if (g_pair_seq >= 2) {
                    uint32_t t0 = micros();
                    while (g_sending_ack && (uint32_t)(micros() - t0) < 2000U) {}
                    g_pair_ack_len = 0;
                    g_pair_verify = 1;
                    g_pair_verify_cnt = 0;
                    g_pair_verify_hit_pipe = 0;
                    g_pair_verify_start_us = micros();
                    g_mouse_miss_ticks = 0;
                    g_dev_conn[g_pair_verify_pipe] = false;
                    g_last_pid[g_pair_verify_pipe] = 0xFF;
                    g_last_crc[g_pair_verify_pipe] = 0;
                    g_last_pid[1] = 0xFF;
                    g_last_crc[1] = 0;
                    g_stats.pairing_mode = 2; /* 2 = verifying new link */
                    uint8_t vpfx[4];
                    my_memcpy(vpfx, &g_pair_rec[8], 4);
                    vpfx[1] = g_pair_old_pfx; /* Put old seq=0 prefix on Pipe 1 to detect if device saved seq=0! */
                    esb_omni_set_addr(g_pair_rec[1], &g_pair_rec[4], vpfx);
                }
            } else if (seq == 0) {
                g_pair_seq = 0;
                pair_load_ack(0);
            }
        } else if (item.pipe == 3) {
            g_mouse_idle = 0;
            g_stats.rx_mouse++;
            g_last_m_len = item.len;
            my_memcpy(g_last_m_pkt, item.data, item.len < 16 ? item.len : 16);
            if (ptype == 1) decode_mouse_pkt(item.data, item.len);
        } else if (item.pipe == 2) {
            g_kbd_idle = 0;
            g_stats.rx_kbd++;
            g_last_k_len = item.len;
            my_memcpy(g_last_k_pkt, item.data, item.len < 16 ? item.len : 16);
            if (ptype == 1) decode_kbd_pkt(item.data, item.len);
        }
    }

    if (mouse_dirty && usbd_is_configured()) {
        int16_t dx = (acc_dx > 32767) ? 32767 : (acc_dx < -32768) ? -32768 : (int16_t)acc_dx;
        int16_t dy = (acc_dy > 32767) ? 32767 : (acc_dy < -32768) ? -32768 : (int16_t)acc_dy;
        int8_t  wh = (acc_wheel > 127) ? 127 : (acc_wheel < -127) ? -127 : (int8_t)acc_wheel;
        if (usbd_send_mouse(dx, dy, cur_buttons, wh)) {
            uint32_t now_h = micros();
            if (g_last_m_hid_us) {
                uint32_t hgap = (now_h - g_last_m_hid_us) / 1000U;
                if (hgap < 200U && hgap > g_max_hid_gap_ms) g_max_hid_gap_ms = (uint16_t)hgap;
            }
            g_last_m_hid_us = now_h;
            acc_dx -= dx;
            acc_dy -= dy;
            acc_wheel -= wh;
            mouse_dirty = (acc_dx != 0 || acc_dy != 0 || acc_wheel != 0);
            g_stats.hid_mouse_tx++;
        }
    }

    if (kbd_dirty && usbd_is_configured()) {
        uint8_t comb_bmp[19];
        for (int i = 0; i < 19; i++) comb_bmp[i] = (uint8_t)(cur_kbd_bmp[i] | mouse_kbd_bmp[i]);
        if (usbd_send_keyboard((uint8_t)(cur_kbd_mod | mouse_kbd_mod), comb_bmp)) {
            kbd_dirty = false;
            g_stats.hid_kbd_tx++;
        }
    }

    /* Exact stock Omni 0x100ce..0x10124 verify-before-NVMC state machine:
     * - Once 5 real packets arrive on the newly paired pipe -> save 0x3F000 & finish pairing!
     * - If silent for 1.2 s -> auto-reenter HKPR pairing mode so the device can complete cleanly! */
    if (g_pair_verify) {
        if (g_pair_verify_cnt >= 5U) {
            if (g_pair_verify_hit_pipe == 1U) {
                /* Device saved the seq=0 pre-increment prefix! Restore it so it stays connected! */
                g_pair_rec[10 + ((g_pair_verify_pipe == 2U) ? 0 : 1)] = g_pair_old_pfx;
            }
            uint16_t sum = 0;
            for (int i = 0; i < 44; i++) sum += g_pair_rec[i];
            g_pair_rec[44] = (uint8_t)(sum & 0xFF);
            g_pair_rec[45] = (uint8_t)(sum >> 8);
            nvmc_save_3f000(g_pair_rec);
            g_pair_verify = 0;
            g_stats.pairing_mode = 0;
            esb_omni_set_addr(g_pair_rec[1], &g_pair_rec[4], &g_pair_rec[8]);
        } else if ((uint32_t)(micros() - g_pair_verify_start_us) >= 1200000U) {
            esb_omni_enter_pairing();
        }
        return;
    }

    /* Stock Omni 300 ms keyboard 0xD5 LED/keepawake sync (0x10d98 -> 0x1a054) + 3.0 s RF_DC reset
     * (must be > 1.0 s so 1 Hz sleep beacon 0xFF NEVER flushes the queued 0xD2 reply!) */
    if (g_paired && !g_pairing_mode) {
        uint32_t now_us = micros();
        if (g_dev_conn[2] && (uint32_t)(now_us - g_dev_last_us[2]) >= 3000000U) {
            __disable_irq();
            g_dev_conn[2] = false;
            g_ackq_head[2] = g_ackq_tail[2] = 0;
            g_ack_inflight[2] = false;
            __enable_irq();
        }
        if (g_dev_conn[3] && (uint32_t)(now_us - g_dev_last_us[3]) >= 3000000U) {
            __disable_irq();
            g_dev_conn[3] = false;
            g_ackq_head[3] = g_ackq_tail[3] = 0;
            g_ack_inflight[3] = false;
            __enable_irq();
        }
        if (g_dev_conn[2] && (uint32_t)(now_us - g_last_d5_us) >= 300000U) {
            g_last_d5_us = now_us;
            __disable_irq();
            if (g_ackq_tail[2] == g_ackq_head[2]) {
                ackq_push_d5();
            }
            __enable_irq();
        }
    }
}

void esb_omni_set_kbd_leds(uint8_t leds) {
    if (leds != g_kbd_leds) {
        g_kbd_leds = leds;
        __disable_irq();
        if (g_dev_conn[2]) ackq_push_d5();
        __enable_irq();
    }
}

void esb_omni_get_stats(esb_stats_t *out) {
    __disable_irq();
    my_memcpy(out, (const void *)&g_stats, sizeof(*out));
    __enable_irq();
}

void esb_omni_get_last_pkts(uint8_t out34[34]) {
    out34[0] = g_last_m_len;
    my_memcpy(&out34[1], g_last_m_pkt, 16);
    out34[17] = g_last_k_len;
    my_memcpy(&out34[18], g_last_k_pkt, 16);
}

void esb_omni_get_gap_trace(uint8_t out62[62]) {
    __disable_irq();
    out62[0] = (uint8_t)g_max_rf_gap_ms; out62[1] = (uint8_t)(g_max_rf_gap_ms >> 8);
    out62[2] = (uint8_t)g_max_hid_gap_ms; out62[3] = (uint8_t)(g_max_hid_gap_ms >> 8);
    my_memcpy(&out62[4], g_crc_m_info, 4);
    /* Expose live TIMER1->CC[1] slot arrival offset (us inside 500 us slot) for Mouse & Keyboard */
    out62[8]  = (uint8_t)(g_last_slot_us[3] & 0xFFU);
    out62[9]  = (uint8_t)(g_last_slot_us[3] >> 8);
    out62[10] = (uint8_t)(g_last_slot_us[2] & 0xFFU);
    out62[11] = (uint8_t)(g_last_slot_us[2] >> 8);
    out62[12] = g_tr_frozen ? 1U : 0U;
    out62[13] = g_cur_ch;
    /* Emit 12 trace entries in chronological order (oldest -> newest) */
    for (uint8_t i = 0; i < TR_SZ; i++) {
        uint8_t idx = (uint8_t)((g_tr_head + i) % TR_SZ);
        out62[14 + i * 4 + 0] = g_tr[idx].dt_100us;
        out62[14 + i * 4 + 1] = g_tr[idx].ev;
        out62[14 + i * 4 + 2] = g_tr[idx].ch;
        out62[14 + i * 4 + 3] = g_tr[idx].info;
    }
    /* Reset trace & max gaps for the next capture window */
    g_max_rf_gap_ms = 0;
    g_max_hid_gap_ms = 0;
    g_tr_frozen = false;
    __enable_irq();
}
