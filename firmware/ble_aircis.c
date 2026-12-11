#include "ble_aircis.h"
#include "esb_omni.h"
#include "usbd.h"

/* =========================================================================
 * Bare-Metal BLE 5.0 (2-Conn Central) + Shared 2-Bud Stereo Airoha Air-CIS
 *   - Runs in TDM alongside ESB PRX (esb_omni_pause / esb_omni_resume)
 *   - Offline hardware NRF_CCM (zero PPI race, ~30 us for 169B!)
 *   - Exact CSA #2 (+1 Airoha subevent shift for Air-CIS)
 *   - Exact Air-CIS framing:
 *       * BLE 2M PHY, CRCInit=0x555555, standard whitening, counter=0, AAD=0
 *       * Dynamic tifs_us = 902 - pkt_us (85B -> 518 us, 169B -> 166 us)
 *       * Dual uplink RX: Bud B @ 962 us (slot 1), Bud A @ 1264 us (slot 2)
 *       * Real-time seq = (evt - 5) & 0xF + 4-entry seq_basis CRC-32 stamp
 *       * 4-slot lock-free audio FIFO paced by Bulk EP3 AUDIO_CREDIT events
 * ========================================================================= */

/* NRF_CCM registers (0x4000F000) */
#define CCM_BASE           0x4000F000UL
#define CCM_TASKS_KSGEN    REG32(CCM_BASE + 0x000)
#define CCM_TASKS_CRYPT    REG32(CCM_BASE + 0x004)
#define CCM_TASKS_STOP     REG32(CCM_BASE + 0x008)
#define CCM_EVENTS_ENDKSG  REG32(CCM_BASE + 0x100)
#define CCM_EVENTS_ENDCRY  REG32(CCM_BASE + 0x104)
#define CCM_EVENTS_ERROR   REG32(CCM_BASE + 0x108)
#define CCM_SHORTS         REG32(CCM_BASE + 0x200)
#define CCM_MICSTATUS      REG32(CCM_BASE + 0x400)
#define CCM_ENABLE         REG32(CCM_BASE + 0x500)
#define CCM_MODE           REG32(CCM_BASE + 0x504)
#define CCM_CNFPTR         REG32(CCM_BASE + 0x508)
#define CCM_INPTR          REG32(CCM_BASE + 0x50C)
#define CCM_OUTPTR         REG32(CCM_BASE + 0x510)
#define CCM_SCRATCHPTR     REG32(CCM_BASE + 0x514)
#define CCM_MAXPACKETSIZE  REG32(CCM_BASE + 0x518)
#define CCM_HEADERMASK     REG32(CCM_BASE + 0x524)

#define BLE_ADV_AA         0x8E89BED6UL
#define BLE_ADV_CRCINIT    0x00555555UL
#define PCNF0_BLE_1M       0x00100108UL /* S0=1B, LF=8b, S1=0b + S1INCL=1, 8b preamble */
#define PCNF0_BLE_2M       0x01100108UL /* 16b preamble for 2M PHY */
#define PCNF1_BLE          0x020300FFUL /* MAXLEN=255 (251B + 4B MIC!), BALEN=3, LE, WHITEEN=1 */
#define CRCCNF_BLE         0x00000103UL /* 3B CRC, SKIPADDR=1 */
#define CRCPOLY_BLE        0x0000065BUL

/* Hardware CCM working buffers (4-byte aligned in RAM) */
typedef struct __attribute__((packed)) {
    uint8_t  key[16];     /* MSB-first (reversed from LE SK) */
    uint64_t pktctr;      /* low 39 bits */
    uint8_t  dir;         /* 1 = C->P, 0 = P->C */
    uint8_t  iv[8];       /* LE IV */
} ccm_cnf_t;

static ccm_cnf_t ccm_cnf __attribute__((aligned(4)));
/* Extended-length CCM requires MAXPACKETSIZE + 16 = 267 bytes scratch! */
static uint8_t ccm_scratch[272] __attribute__((aligned(4)));
static uint8_t ble_tx_raw[264] __attribute__((aligned(4)));
static uint8_t ble_tx_enc[264] __attribute__((aligned(4)));
static uint8_t ble_tx_enc_r[104] __attribute__((aligned(4)));
static uint8_t ble_rx_raw[264] __attribute__((aligned(4)));
static uint8_t ble_rx_dec[264] __attribute__((aligned(4)));

/* Local BLE public address (set at runtime by host daemon via CMD 0x19 to match the earbuds' bonded Central MAC) */
static uint8_t local_mac_le[6] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0xC0 };

static volatile bool g_owns_radio = false;

/* ---- BLE channel map & CSA #2 helpers ---- */
static uint8_t ble_ch_to_freq(uint8_t ch) {
    if (ch == 37) return 2;
    if (ch == 38) return 26;
    if (ch == 39) return 80;
    if (ch <= 10) return (uint8_t)(4 + 2 * ch);
    return (uint8_t)(6 + 2 * ch);
}

static uint16_t csa2_perm(uint16_t v) {
    uint16_t r = 0;
    for (int i = 0; i < 8; i++) {
        if (v & (1U << i))       r |= (uint16_t)(1U << (7 - i));
        if (v & (1U << (8 + i))) r |= (uint16_t)(1U << (15 - i));
    }
    return r;
}

static uint16_t csa2_mam(uint16_t a, uint16_t b) {
    return (uint16_t)((17U * a + b) & 0xFFFFU);
}

static uint16_t csa2_prn_e(uint16_t counter, uint16_t ch_id, uint16_t *out_prn_s) {
    uint16_t x = counter ^ ch_id;
    x = csa2_mam(csa2_perm(x), ch_id);
    x = csa2_mam(csa2_perm(x), ch_id);
    x = csa2_mam(csa2_perm(x), ch_id);
    if (out_prn_s) *out_prn_s = x;
    return x ^ ch_id;
}

/* Exact Core Spec v5.2 Vol 6 Part B §4.5.8.3 CSA #2 with arbitrary 37-bit channel map! */
static uint8_t aircis_ch_map[5] = { 0xFF, 0xFF, 0xFF, 0xFF, 0x1F };
static uint8_t aircis_ch_cnt = 37;

static uint8_t csa2_remap(const uint8_t cmap[5], uint8_t idx) {
    for (uint8_t ch = 0; ch < 37U; ch++) {
        if (cmap[ch >> 3] & (1U << (ch & 7))) {
            if (idx == 0U) return ch;
            idx--;
        }
    }
    return 0;
}

static uint8_t csa2_remap_idx(const uint8_t cmap[5], uint8_t ch_in) {
    uint8_t idx = 0;
    for (uint8_t ch = 0; ch < ch_in; ch++) {
        if (cmap[ch >> 3] & (1U << (ch & 7))) idx++;
    }
    return idx;
}

/* ACL uses full 37-channel map */
static uint8_t csa2_event_ch(uint16_t counter, uint32_t aa, uint16_t *prn_s, uint8_t *remap_idx) {
    uint16_t ch_id = (uint16_t)(((aa >> 16) ^ aa) & 0xFFFFU);
    uint16_t prn_e = csa2_prn_e(counter, ch_id, prn_s);
    uint8_t ch = (uint8_t)(prn_e % 37U);
    if (remap_idx) *remap_idx = ch;
    return ch;
}

/* Air-CIS uses ESB-aware channel map (aircis_ch_map, aircis_ch_cnt) */
static uint8_t csa2_iso_event_ch(uint16_t counter, uint32_t aa, uint16_t *prn_s, uint8_t *remap_idx) {
    uint16_t ch_id = (uint16_t)(((aa >> 16) ^ aa) & 0xFFFFU);
    uint16_t prn_e = csa2_prn_e(counter, ch_id, prn_s);
    uint8_t ch = (uint8_t)(prn_e % 37U);
    if ((aircis_ch_map[ch >> 3] & (1U << (ch & 7))) == 0U) {
        uint8_t ridx = (uint8_t)(((uint32_t)aircis_ch_cnt * prn_e) >> 16);
        *remap_idx = ridx;
        return csa2_remap(aircis_ch_map, ridx);
    }
    *remap_idx = csa2_remap_idx(aircis_ch_map, ch);
    return ch;
}

static uint8_t csa2_next_subevent_ch(uint32_t aa, uint16_t *prn_s, uint8_t *remap_idx) {
    uint16_t ch_id = (uint16_t)(((aa >> 16) ^ aa) & 0xFFFFU);
    *prn_s = csa2_mam(csa2_perm(*prn_s), ch_id);
    uint16_t prn_se = *prn_s ^ ch_id;
    uint8_t n = aircis_ch_cnt;
    uint8_t x1 = (n > 5U) ? (uint8_t)(n - 5U) : 0U;
    uint8_t y1 = (n > 10U) ? (uint8_t)((n - 10U) >> 1) : 0U;
    if (x1 > 3U) x1 = 3U;
    if (y1 > 11U) y1 = 11U;
    uint8_t d = x1 > y1 ? x1 : y1;
    if (d < 1U) d = 1U;
    uint8_t span = ((uint16_t)(n + 1U) > (uint16_t)(d << 1)) ? (uint8_t)((n + 1U) - (d << 1)) : 0U;
    uint8_t step = (uint8_t)(d + (((uint32_t)prn_se * span) >> 16));
    *remap_idx = (uint8_t)((*remap_idx + step) % n);
    return csa2_remap(aircis_ch_map, *remap_idx);
}

/* Offline hardware NRF_CCM encrypt: in[hdr0, len, 0, pt...] -> out[hdr0, len+4, 0, ct..., mic(4)] */
static void hw_ccm_encrypt(const uint8_t key_le[16], const uint8_t iv_le[8],
                           uint64_t ctr, uint8_t dir, uint8_t hdr_mask,
                           const uint8_t *in_pkt, uint8_t *out_pkt) {
    for (int i = 0; i < 16; i++) ccm_cnf.key[i] = key_le[15 - i];
    ccm_cnf.pktctr = ctr;
    ccm_cnf.dir = dir;
    my_memcpy(ccm_cnf.iv, iv_le, 8);

    CCM_ENABLE = 2;
    CCM_MODE = 0x01010000UL; /* ENC, 2M, Extended 8-bit */
    CCM_HEADERMASK = hdr_mask;
    CCM_MAXPACKETSIZE = 251;
    CCM_CNFPTR = (uint32_t)&ccm_cnf;
    CCM_INPTR = (uint32_t)in_pkt;
    CCM_OUTPTR = (uint32_t)out_pkt;
    CCM_SCRATCHPTR = (uint32_t)ccm_scratch;
    CCM_SHORTS = BIT(0); /* ENDKSGEN_CRYPT */
    CCM_EVENTS_ENDKSG = 0;
    CCM_EVENTS_ENDCRY = 0;
    CCM_EVENTS_ERROR = 0;
    CCM_TASKS_KSGEN = 1;
    while (!CCM_EVENTS_ENDCRY && !CCM_EVENTS_ERROR) {}
    CCM_ENABLE = 0;
}

/* Offline hardware NRF_CCM decrypt: returns true if MIC valid */
static bool hw_ccm_decrypt(const uint8_t key_le[16], const uint8_t iv_le[8],
                           uint64_t ctr, uint8_t dir, uint8_t hdr_mask,
                           const uint8_t *in_pkt, uint8_t *out_pkt) {
    for (int i = 0; i < 16; i++) ccm_cnf.key[i] = key_le[15 - i];
    ccm_cnf.pktctr = ctr;
    ccm_cnf.dir = dir;
    my_memcpy(ccm_cnf.iv, iv_le, 8);

    CCM_ENABLE = 2;
    CCM_MODE = 0x01010001UL; /* DEC, 2M, Extended 8-bit */
    CCM_HEADERMASK = hdr_mask;
    CCM_MAXPACKETSIZE = 251;
    CCM_CNFPTR = (uint32_t)&ccm_cnf;
    CCM_INPTR = (uint32_t)in_pkt;
    CCM_OUTPTR = (uint32_t)out_pkt;
    CCM_SCRATCHPTR = (uint32_t)ccm_scratch;
    CCM_SHORTS = BIT(0);
    CCM_EVENTS_ENDKSG = 0;
    CCM_EVENTS_ENDCRY = 0;
    CCM_EVENTS_ERROR = 0;
    CCM_TASKS_KSGEN = 1;
    while (!CCM_EVENTS_ENDCRY && !CCM_EVENTS_ERROR) {}
    bool ok = (CCM_MICSTATUS & 1) != 0 && !CCM_EVENTS_ERROR;
    CCM_ENABLE = 0;
    return ok;
}

/* ---- Radio low-level BLE helpers (polling with microsecond timeouts) ---- */
static void radio_ble_setup(uint32_t aa, uint32_t crcinit, uint8_t ch, bool phy_2m) {
    RADIO_INTENCLR = 0xFFFFFFFFUL;
    RADIO_SHORTS = 0;
    RADIO_TASKS_DISABLE = 1;
    while (RADIO_STATE != 0) {}

    RADIO_MODE = phy_2m ? 4 : 3; /* Ble_2Mbit or Ble_1Mbit */
    RADIO_TXPOWER = 0x08;        /* +8 dBm */
    RADIO_MODECNF0 = 0x00000200UL; /* Default ramp-up (130 us) REQUIRED for exact silicon HW T_IFS! */
    RADIO_PCNF0 = phy_2m ? PCNF0_BLE_2M : PCNF0_BLE_1M;
    RADIO_PCNF1 = PCNF1_BLE;
    RADIO_BASE0 = (aa << 8);
    RADIO_PREFIX0 = (aa >> 24) & 0xFF;
    RADIO_TXADDRESS = 0;
    RADIO_RXADDRESSES = BIT(0);
    RADIO_CRCCNF = CRCCNF_BLE;
    RADIO_CRCPOLY = CRCPOLY_BLE;
    RADIO_CRCINIT = crcinit & 0x00FFFFFFUL;
    RADIO_DATAWHITEIV = ch | 0x40;
    RADIO_FREQUENCY = ble_ch_to_freq(ch);
    RADIO_TIFS = 150;
}

static bool radio_ble_rx_once(uint8_t *buf, uint32_t timeout_us, uint32_t *rx_end_us) {
    RADIO_PACKETPTR = (uint32_t)buf;
    RADIO_EVENTS_READY = 0;
    RADIO_EVENTS_ADDRESS = 0;
    RADIO_EVENTS_END = 0;
    RADIO_EVENTS_DISABLED = 0;
    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE;
    RADIO_TASKS_RXEN = 1;

    uint32_t t0 = micros();
    while (!RADIO_EVENTS_DISABLED) {
        /* Keep USBD EasyDMA completely quiet during active BLE RX to prevent 2.4 GHz front-end coupling (11.1s SOF beat)!
         * Extend deadline by +260 us once ADDRESS matches so 45-64B uplink mic frames NEVER truncate while empty slots fail fast! */
        uint32_t lim = RADIO_EVENTS_ADDRESS ? (timeout_us + 260U) : timeout_us;
        if ((micros() - t0) > lim) {
            RADIO_SHORTS = 0;
            RADIO_TASKS_DISABLE = 1;
            while (RADIO_STATE != 0) {}
            RADIO_EVENTS_DISABLED = 0;
            return false;
        }
    }
    if (rx_end_us) *rx_end_us = micros();
    RADIO_EVENTS_DISABLED = 0;
    return (RADIO_CRCSTATUS & 1) != 0;
}

static void radio_ble_tx_once(const uint8_t *buf, uint32_t *tx_end_us) {
    RADIO_PACKETPTR = (uint32_t)buf;
    RADIO_EVENTS_READY = 0;
    RADIO_EVENTS_END = 0;
    RADIO_EVENTS_DISABLED = 0;
    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE;
    RADIO_TASKS_TXEN = 1;
    uint32_t t0 = micros();
    while (!RADIO_EVENTS_DISABLED) {
        /* Keep USBD EasyDMA completely quiet during active BLE TX (~400 us); usbd_poll runs immediately after! */
        if ((micros() - t0) > 1200U) {
            RADIO_SHORTS = 0;
            RADIO_TASKS_DISABLE = 1;
            while (RADIO_STATE != 0) {}
            break;
        }
    }
    if (tx_end_us) *tx_end_us = micros();
    RADIO_EVENTS_DISABLED = 0;
}

/* ---- BLE ACL Connections (up to 2: Conn 0 = Bud B Left, Conn 1 = Bud A Right) ---- */
#define ACL_TXQ_SZ 8
typedef struct {
    uint8_t llid;
    uint8_t len;
    uint8_t data[251];
} acl_pdu_t;

typedef struct {
    bool     active;
    uint8_t  peer_mac[6];
    uint32_t aa;
    uint32_t crcinit;
    uint8_t  hop;
    uint8_t  unmapped_ch;
    bool     use_csa2;
    bool     phy_2m;
    bool     enc_tx;
    bool     enc_rx;
    uint8_t  sk[16];
    uint8_t  iv[8];
    uint64_t tx_ctr;
    uint64_t rx_ctr;
    uint8_t  sn;
    uint8_t  nesn;
    uint16_t evt_cnt;
    uint32_t interval_us;
    uint32_t next_evt_us;
    uint16_t miss_cnt;
    /* Deferred PHY / interval updates at instant */
    bool     phy_upd_pending;
    uint16_t phy_upd_instant;
    bool     phy_upd_2m;
    /* TX queue */
    acl_pdu_t txq[ACL_TXQ_SZ];
    uint8_t   txq_head, txq_tail;
    bool      tx_in_flight;
} ble_conn_t;

static ble_conn_t conns[BLE_MAX_CONN];

/* Pending connection request (connects 1 bud at a time via ext scan) */
static bool     scan_active = false;
static uint8_t  scan_conn_id = 0;
static uint8_t  scan_target_mac[6];
static uint32_t scan_start_us = 0;
static uint32_t scan_next_us = 0;
static uint8_t  scan_pri_idx = 0;
static uint16_t aircis_l_miss_streak = 0;
static uint16_t dbg_scan_rx = 0, dbg_scan_ext = 0, dbg_scan_aux = 0, dbg_scan_match = 0, dbg_scan_rsp_miss = 0;
static uint8_t  dbg_rsp_addr = 0, dbg_rsp_crc = 0, dbg_rsp_b0 = 0, dbg_rsp_b1 = 0;
static uint8_t  dbg_acl_log[16]; /* 4 events x 4B: [ch, flags(addr|crc<<1), b0, b1] */
static uint8_t  dbg_conn_rsp[16];
static uint32_t dbg_evt0_dt = 0;
static uint32_t dbg_tx_end = 0;

/* ---- Shared 2-Bud Stereo Airoha Air-CIS State ---- */
#define AUDIO_Q_SZ 16
#define AIRCIS_ACK_SLOT_US 962U
#define AIRCIS_SUB_INT_US  1660U
#define AIRCIS_PAIR_OFF_US 475U
typedef struct {
    uint8_t len;
    uint8_t data[172];
} audio_frame_t;

static audio_frame_t audio_q[AUDIO_Q_SZ];
static uint8_t audio_q_head = 0, audio_q_tail = 0;

/* Multi-chunk BLE TX PDU reassembly buffer (up to 251 B for 0xE4 / 0xE2 / 0f 00) */
static uint8_t ble_tx_asm[256];
static uint8_t ble_tx_asm_cid = 0, ble_tx_asm_llid = 0, ble_tx_asm_tot = 0;

/* Pending Air-CIS exact-anchor start (triggered at exact ACL instant!) */
static bool     aircis_armed = false;
static uint8_t  aircis_arm_cid = 0;
static uint16_t aircis_arm_instant = 0;
static uint32_t aircis_arm_offset_us = 0;

/* Chunk reassembly buffer for Bulk EP3 AUDIO_FRAME_CHUNK */
static uint8_t audio_rx_asm[176];
static uint8_t audio_rx_got = 0;
static uint8_t audio_rx_total = 0;

static bool     aircis_active = false;
static uint32_t aircis_aa[2] = { 0, 0 };
static uint8_t  aircis_iv[8];
static uint8_t  aircis_sk[16];
static uint8_t  aircis_n_buds = 1;
static uint16_t aircis_slot1_us = AIRCIS_ACK_SLOT_US;
static uint16_t aircis_slot2_us = 1104U;
static uint16_t aircis_sub_int_us = AIRCIS_SUB_INT_US;
static uint8_t  aircis_shared_hdr0 = 0x30U;
static uint32_t aircis_next_us[2] = { 0, 0 };
static uint32_t aircis_evt_cnt[2] = { 0, 0 };
static uint8_t  aircis_last_ack[2] = { 0, 0 };
static uint8_t  aircis_last_se2[2] = { 0, 0 };
static uint8_t  aircis_last_diag[2] = { 0, 0 };
static uint16_t aircis_last_rxdt[2] = { 0, 0 };
static uint8_t  aircis_last_txoff[2] = { 128, 128 };
static uint8_t  aircis_last_ch[2] = { 0, 0 };
static bool     aircis_last_popped = false;
static uint8_t  aircis_r_buf[96];

/* Bulk EP3 outbound event queue (64B packets) */
#define EVTQ_SZ 32
typedef struct {
    uint8_t len;
    uint8_t data[64];
} evt_pkt_t;

static evt_pkt_t evtq[EVTQ_SZ];
static uint8_t evtq_head = 0, evtq_tail = 0;

static void evtq_push(const uint8_t *data, uint8_t len) {
    uint8_t next = (uint8_t)((evtq_head + 1) & (EVTQ_SZ - 1));
    if (next == evtq_tail) return;
    if (len > 64) len = 64;
    evtq[evtq_head].len = len;
    my_memcpy(evtq[evtq_head].data, data, len);
    evtq_head = next;
}

static void evtq_push_rx_pdu(uint8_t cid, uint8_t llid, const uint8_t *pl, uint8_t len) {
    /* Chunk into <=58B Bulk EP3 packets: [0x91, cid, llid, total_len, off, data...] */
    uint8_t off = 0;
    do {
        uint8_t n = (uint8_t)(len - off);
        if (n > 58) n = 58;
        uint8_t pkt[64];
        pkt[0] = 0x91;
        pkt[1] = cid;
        pkt[2] = llid;
        pkt[3] = len;
        pkt[4] = off;
        if (n > 0) my_memcpy(&pkt[5], &pl[off], n);
        evtq_push(pkt, (uint8_t)(5 + n));
        off += n;
    } while (off < len);
}

/* ---- Exact Airoha ULL 2.0 seq + seq_basis CRC-32 stamper ---- */
static void aircis_stamp_sf(uint8_t *sf, uint8_t sf_len, uint8_t s) {
    static const uint16_t seq_basis[4] = { 0x2310U, 0x4620U, 0x8A01U, 0x1243U };
    uint8_t cur_s = sf[0] & 0x0FU;
    if (cur_s != s) {
        uint8_t diff = cur_s ^ s;
        uint16_t crc = (uint16_t)(sf[sf_len - 2] | (sf[sf_len - 1] << 8));
        for (uint8_t b = 0; b < 4; b++) {
            if (diff & BIT(b)) crc ^= seq_basis[b];
        }
        sf[0] = (uint8_t)((s << 4) | s);
        sf[sf_len - 2] = (uint8_t)(crc & 0xFF);
        sf[sf_len - 1] = (uint8_t)(crc >> 8);
    }
}

static void aircis_stamp_frame(uint8_t *pl, uint8_t len, uint32_t evt) {
    uint8_t s = (evt >= 5U) ? (uint8_t)((evt - 5U) & 0x0FU) : 0U;
    if (len == 169U) {
        aircis_stamp_sf(&pl[1], 84U, s);
        aircis_stamp_sf(&pl[85], 84U, s);
    } else if (len == 89U) {
        aircis_stamp_sf(&pl[1], 84U, s);
        aircis_stamp_sf(&pl[85], 4U, s);
    } else if (len == 9U && pl[0] != 0x40U) {
        aircis_stamp_sf(&pl[1], 4U, s);
        aircis_stamp_sf(&pl[5], 4U, s);
    } else if (len >= 5U && pl[0] != 0x40U) {
        aircis_stamp_sf(&pl[1], (uint8_t)(len - 1U), s);
    }
}

/* ---- BLE Extended Scan & AUX_CONNECT_REQ ---- */
static void run_scan_slice(void) {
    static const uint8_t pri_chs[3] = { 37, 38, 39 };
    uint8_t ch = pri_chs[scan_pri_idx];
    scan_pri_idx = (uint8_t)((scan_pri_idx + 1) % 3);

    g_owns_radio = true;
    esb_omni_pause();

    radio_ble_setup(BLE_ADV_AA, BLE_ADV_CRCINIT, ch, false);
    uint32_t rx_end = 0;
    /* Cooperative 900 us primary scan slice (< 1.0 ms mouse tick!) so Mouse & Keyboard stay 100% crisp even while scanning! */
    if (radio_ble_rx_once(ble_rx_raw, 900, &rx_end)) {
        dbg_scan_rx++;
        uint8_t pdu_type = ble_rx_raw[0] & 0x0F;
        uint8_t plen = ble_rx_raw[1];
        /* ADV_EXT_IND (type 7) with AuxPtr */
        if (pdu_type == 7 && plen >= 6) {
            dbg_scan_ext++;
            uint8_t ext_len = ble_rx_raw[3] & 0x3F;
            uint8_t ext_flags = ble_rx_raw[4];
            uint8_t off = 5;
            if (ext_flags & BIT(0)) off += 6; /* AdvA */
            if (ext_flags & BIT(1)) off += 6; /* TargetA */
            if (ext_flags & BIT(2)) off += 1; /* CTEInfo */
            if (ext_flags & BIT(3)) off += 2; /* AdvDataInfo */
            if ((ext_flags & BIT(4)) && (off + 3 <= 3 + 1 + ext_len)) {
                uint8_t aux_ch = ble_rx_raw[off] & 0x3F;
                uint8_t ca_u = (ble_rx_raw[off] >> 7) & 1; /* 0=30us, 1=300us */
                uint16_t aux_off = (uint16_t)(ble_rx_raw[off + 1] | ((ble_rx_raw[off + 2] & 0x1F) << 8));
                uint8_t aux_phy = (ble_rx_raw[off + 2] >> 5) & 0x07;
                uint32_t delay_us = (uint32_t)aux_off * (ca_u ? 300U : 30U);

                if (aux_ch < 37 && aux_phy <= 1 && delay_us < 15000U) {
                    /* Pre-prepare AUX_CONNECT_REQ template before AUX_ADV_IND arrives so HW T_IFS works! */
                    uint32_t cand_aa = 0x5A3C6E00UL | (uint32_t)(0x11U + scan_conn_id * 0x22U + (micros() & 0x0F));
                    uint32_t cand_crc = 0x004A5B6CUL ^ (scan_conn_id * 0x111111UL);
                    ble_tx_raw[0] = 0x05; /* PDU_TYPE=5 (AUX_CONNECT_REQ), ChSel=0 (RFU), TxAdd=0, RxAdd patched below */
                    ble_tx_raw[1] = 34;
                    ble_tx_raw[2] = 0;
                    my_memcpy(&ble_tx_raw[3], local_mac_le, 6);
                    my_memcpy(&ble_tx_raw[9], scan_target_mac, 6);
                    ble_tx_raw[15] = (uint8_t)(cand_aa);
                    ble_tx_raw[16] = (uint8_t)(cand_aa >> 8);
                    ble_tx_raw[17] = (uint8_t)(cand_aa >> 16);
                    ble_tx_raw[18] = (uint8_t)(cand_aa >> 24);
                    ble_tx_raw[19] = (uint8_t)(cand_crc);
                    ble_tx_raw[20] = (uint8_t)(cand_crc >> 8);
                    ble_tx_raw[21] = (uint8_t)(cand_crc >> 16);
                    ble_tx_raw[22] = 4;    /* WinSize = 5.0 ms */
                    ble_tx_raw[23] = 4; ble_tx_raw[24] = 0; /* WinOffset = 5.0 ms */
                    ble_tx_raw[25] = 24; ble_tx_raw[26] = 0; /* Interval = 30 ms (fast handshake & 6x 5ms Air-CIS aligned!) */
                    ble_tx_raw[27] = 0; ble_tx_raw[28] = 0;  /* Latency = 0 */
                    ble_tx_raw[29] = 0xF4; ble_tx_raw[30] = 0x01; /* Timeout = 5000 ms */
                    ble_tx_raw[31] = 0xFF; ble_tx_raw[32] = 0xFF;
                    ble_tx_raw[33] = 0xFF; ble_tx_raw[34] = 0xFF;
                    ble_tx_raw[35] = 0x1F;
                    ble_tx_raw[36] = 7; /* Hop=7, SCA=0 */

                    /* AuxOffset is measured from START of ADV_EXT_IND packet */
                    uint32_t rx_start = rx_end - (10U + (uint32_t)plen) * 8U - 10U;
                    uint32_t target_rx = rx_start + delay_us;
                    /* Abort AuxPtr chase if it would collide with any already-active ACL connection! */
                    bool clash = false;
                    for (uint8_t k = 0; k < BLE_MAX_CONN; k++) {
                        if (conns[k].active) {
                            int32_t until_acl = (int32_t)(conns[k].next_evt_us - target_rx);
                            if (until_acl < 2800 && until_acl > -1500) clash = true;
                        }
                    }
                    if (!clash) {
                    /* If connecting cid=1 while cid=0 is active, pick WinOffset so cid=1 lands ~15ms away from cid=0! */
                    uint16_t win_off = 4; /* default 5.0 ms */
                    if (scan_conn_id == 1 && conns[0].active) {
                        uint32_t est_tx_end = target_rx + 850U;
                        int32_t diff = (int32_t)((conns[0].next_evt_us + 15000U) - (est_tx_end + 2500U));
                        while (diff < 2500) diff += 30000;
                        while (diff >= 28000) diff -= 30000;
                        win_off = (uint16_t)(diff / 1250);
                        if (win_off < 2) win_off = 2;
                        if (win_off > 20) win_off = 20;
                    }
                    ble_tx_raw[23] = (uint8_t)(win_off & 0xFF);
                    ble_tx_raw[24] = (uint8_t)(win_off >> 8);
                    /* Resume ESB Mouse + Keyboard during the AuxPtr wait (up to 15 ms!) instead of blocking the radio! */
                    if ((int32_t)((target_rx - 260U) - micros()) > 300) {
                        g_owns_radio = false;
                        esb_omni_resume();
                        while ((int32_t)(micros() - (target_rx - 260U)) < 0) {
                            usbd_poll();
                            esb_omni_poll();
                        }
                        g_owns_radio = true;
                        esb_omni_pause();
                    }
                    while ((int32_t)(micros() - (target_rx - 180U)) < 0) {}
                    radio_ble_setup(BLE_ADV_AA, BLE_ADV_CRCINIT, aux_ch, aux_phy == 1);

                    /* Use exact silicon hardware T_IFS (150 us) via DISABLED_TXEN short! */
                    RADIO_TIFS = 150;
                    RADIO_PACKETPTR = (uint32_t)ble_rx_raw;
                    RADIO_EVENTS_READY = 0;
                    RADIO_EVENTS_ADDRESS = 0;
                    RADIO_EVENTS_END = 0;
                    RADIO_EVENTS_DISABLED = 0;
                    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE | RADIO_SHORTS_DISABLED_TXEN;
                    RADIO_TASKS_RXEN = 1;

                    uint32_t t0 = micros();
                    bool aux_ok = false;
                    while (!RADIO_EVENTS_DISABLED) {
                        if ((micros() - t0) > 850U) break;
                    }
                    if (RADIO_EVENTS_DISABLED && (RADIO_CRCSTATUS & 1)) {
                        RADIO_EVENTS_DISABLED = 0;
                        dbg_scan_aux++;
                        uint8_t atype = ble_rx_raw[0] & 0x0F;
                        uint8_t amode = (ble_rx_raw[3] >> 6) & 0x03;
                        uint8_t aflags = ble_rx_raw[4];
                        if (atype == 7 && amode == 1 && (aflags & BIT(0))) {
                            bool match = true;
                            for (int i = 0; i < 6; i++) {
                                if (ble_rx_raw[5 + i] != scan_target_mac[i]) { match = false; break; }
                            }
                            if (match) {
                                aux_ok = true;
                                dbg_scan_match++;
                                uint8_t peer_txadd = (ble_rx_raw[0] >> 6) & 1;
                                ble_tx_raw[0] = (uint8_t)(0x25U | (peer_txadd << 7)); /* PDU_TYPE=5, ChSel=1 (CSA#2), RxAdd */
                                /* Hardware T_IFS timer is ALREADY counting down to TXEN! Point PACKETPTR and chain DISABLED_RXEN! */
                                RADIO_PACKETPTR = (uint32_t)ble_tx_raw;
                                RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE | RADIO_SHORTS_DISABLED_RXEN;
                                RADIO_EVENTS_END = 0;
                                RADIO_EVENTS_DISABLED = 0;
                                while (!RADIO_EVENTS_DISABLED) {}
                                uint32_t tx_end = micros();
                                RADIO_EVENTS_DISABLED = 0;

                                /* Hardware T_IFS timer is ALREADY counting down to RXEN for AUX_CONNECT_RSP! */
                                RADIO_PACKETPTR = (uint32_t)ble_rx_raw;
                                RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE;
                                RADIO_EVENTS_ADDRESS = 0;
                                RADIO_EVENTS_END = 0;
                                uint32_t t1 = micros();
                                while (!RADIO_EVENTS_DISABLED) {
                                    if ((micros() - t1) > 900U) break;
                                }
                                bool got_rsp = RADIO_EVENTS_DISABLED && (RADIO_CRCSTATUS & 1);
                                dbg_rsp_addr = (uint8_t)(RADIO_EVENTS_ADDRESS ? 1 : 0);
                                dbg_rsp_crc = (uint8_t)(RADIO_CRCSTATUS & 1);
                                dbg_rsp_b0 = ble_rx_raw[0];
                                dbg_rsp_b1 = ble_rx_raw[1];
                                RADIO_SHORTS = 0;
                                RADIO_TASKS_DISABLE = 1;
                                while (RADIO_STATE != 0) {}
                                RADIO_EVENTS_DISABLED = 0;

                                if (got_rsp && (ble_rx_raw[0] & 0x0F) == 8) {
                                    my_memcpy(dbg_conn_rsp, ble_rx_raw, 16);
                                    ble_conn_t *c = &conns[scan_conn_id];
                                    my_memset(c, 0, sizeof(*c));
                                    my_memcpy(c->peer_mac, scan_target_mac, 6);
                                    c->aa = cand_aa;
                                    c->crcinit = cand_crc;
                                    c->hop = 7;
                                    c->use_csa2 = true;
                                    c->phy_2m = (aux_phy == 1);
                                    c->interval_us = 30000U;
                                    c->active = true;
                                    dbg_tx_end = tx_end;
                                    c->next_evt_us = tx_end + 2500U + (uint32_t)win_off * 1250U + 1000U;
                                    scan_active = false;
                                    uint8_t ev[8] = { 0x90, scan_conn_id, 0x00, (uint8_t)c->phy_2m,
                                                      (uint8_t)c->aa, (uint8_t)(c->aa>>8), (uint8_t)(c->aa>>16), (uint8_t)(c->aa>>24) };
                                    evtq_push(ev, 8);
                                } else {
                                    dbg_scan_rsp_miss++;
                                }
                            }
                        }
                    }
                    if (!aux_ok) {
                        RADIO_SHORTS = 0;
                        RADIO_TASKS_DISABLE = 1;
                        while (RADIO_STATE != 0) {}
                        RADIO_EVENTS_DISABLED = 0;
                    }
                    } /* !clash */
                }
            }
        }
    }

    g_owns_radio = false;
    esb_omni_resume();
    /* 5.0 ms guaranteed uninterrupted ESB Mouse + Keyboard highway between 0.9 ms BLE scan slices (~85% ESB radio)! */
    scan_next_us = micros() + 5000U;

    if (scan_active && (micros() - scan_start_us) > 10000000UL) {
        scan_active = false;
        uint8_t ev[13] = {
            0x90, scan_conn_id, 0x01,
            (uint8_t)dbg_scan_rx, (uint8_t)(dbg_scan_rx >> 8),
            (uint8_t)dbg_scan_ext, (uint8_t)(dbg_scan_ext >> 8),
            (uint8_t)dbg_scan_aux, (uint8_t)(dbg_scan_aux >> 8),
            (uint8_t)dbg_scan_match, (uint8_t)(dbg_scan_match >> 8),
            (uint8_t)dbg_scan_rsp_miss, (uint8_t)(dbg_scan_rsp_miss >> 8),
        };
        evtq_push(ev, 13);
    }
}

/* ---- BLE ACL Event Handler (runs 1 exchange, < 0.8 ms!) ---- */
static void run_acl_event(uint8_t cid) {
    ble_conn_t *c = &conns[cid];
    if (!c->active) return;

    if (c->phy_upd_pending && c->evt_cnt == c->phy_upd_instant) {
        c->phy_2m = c->phy_upd_2m;
        c->phy_upd_pending = false;
    }

    uint8_t ch = c->use_csa2 ? csa2_event_ch(c->evt_cnt, c->aa, NULL, NULL)
                             : (uint8_t)(((c->evt_cnt + 1U) * c->hop) % 37U);

    g_owns_radio = true;
    esb_omni_pause();

    /* Prepare TX PDU (head of txq or empty keepalive) */
    bool has_data = (c->txq_tail != c->txq_head);
    if (has_data) {
        acl_pdu_t *p = &c->txq[c->txq_tail];
        ble_tx_raw[0] = (uint8_t)((p->llid & 0x03) | ((c->nesn & 1) << 2) | ((c->sn & 1) << 3));
        ble_tx_raw[1] = p->len;
        ble_tx_raw[2] = 0;
        my_memcpy(&ble_tx_raw[3], p->data, p->len);
        c->tx_in_flight = true;
    } else {
        ble_tx_raw[0] = (uint8_t)(0x01 | ((c->nesn & 1) << 2) | ((c->sn & 1) << 3)); /* Empty PDU */
        ble_tx_raw[1] = 0;
        ble_tx_raw[2] = 0;
        c->tx_in_flight = false;
    }

    const uint8_t *tx_ptr = ble_tx_raw;
    if (c->enc_tx && ble_tx_raw[1] > 0) {
        hw_ccm_encrypt(c->sk, c->iv, c->tx_ctr, 1, 0xE3, ble_tx_raw, ble_tx_enc);
        tx_ptr = ble_tx_enc;
    }

    radio_ble_setup(c->aa, c->crcinit, ch, c->phy_2m);
    RADIO_TIFS = 150;

    /* Wait exact anchor (130 us default ramp-up!), then TX with HW DISABLED_RXEN T_IFS! */
    while ((int32_t)(micros() - (c->next_evt_us - 135U)) < 0) {}
    if (c->evt_cnt == 0) dbg_evt0_dt = micros() - dbg_tx_end;
    RADIO_PACKETPTR = (uint32_t)tx_ptr;
    RADIO_EVENTS_READY = 0;
    RADIO_EVENTS_END = 0;
    RADIO_EVENTS_DISABLED = 0;
    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE | RADIO_SHORTS_DISABLED_RXEN;
    RADIO_TASKS_TXEN = 1;
    while (!RADIO_EVENTS_DISABLED) {}
    RADIO_EVENTS_DISABLED = 0;

    /* Hardware T_IFS is ALREADY ramping RXEN for peripheral reply! */
    RADIO_PACKETPTR = (uint32_t)ble_rx_raw;
    RADIO_SHORTS = RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE;
    RADIO_EVENTS_ADDRESS = 0;
    RADIO_EVENTS_END = 0;
    uint32_t rx_lim = aircis_active ? 350U : 2600U;
    uint32_t rx_t0 = micros();
    while (!RADIO_EVENTS_DISABLED) {
        if ((micros() - rx_t0) > rx_lim) break;
    }
    bool got = RADIO_EVENTS_DISABLED && (RADIO_CRCSTATUS & 1);
    dbg_rsp_addr = (uint8_t)(RADIO_EVENTS_ADDRESS ? 1 : 0);
    dbg_rsp_crc = (uint8_t)(RADIO_CRCSTATUS & 1);
    dbg_rsp_b0 = ble_rx_raw[0];
    dbg_rsp_b1 = ble_rx_raw[1];
    if (c->evt_cnt < 4) {
        dbg_acl_log[c->evt_cnt * 4 + 0] = ch;
        dbg_acl_log[c->evt_cnt * 4 + 1] = (uint8_t)((dbg_rsp_addr ? 1 : 0) | (dbg_rsp_crc ? 2 : 0) | (RADIO_EVENTS_DISABLED ? 4 : 0));
        dbg_acl_log[c->evt_cnt * 4 + 2] = ble_rx_raw[0];
        dbg_acl_log[c->evt_cnt * 4 + 3] = ble_rx_raw[1];
    }
    /* Clean single-shot ACL TX+RX complete */
    RADIO_SHORTS = 0;
    RADIO_TASKS_DISABLE = 1;
    while (RADIO_STATE != 0) {}
    RADIO_EVENTS_DISABLED = 0;
    if (got) {
        c->miss_cnt = 0;
        uint8_t rx_hdr = ble_rx_raw[0];
        uint8_t rx_len = ble_rx_raw[1];
        uint8_t rx_nesn = (rx_hdr >> 2) & 1;
        uint8_t rx_sn   = (rx_hdr >> 3) & 1;

        /* Check if our TX was ACKed */
        if (rx_nesn != c->sn) {
            c->sn ^= 1;
            if (c->tx_in_flight) {
                if (c->enc_tx && ble_tx_raw[1] > 0) c->tx_ctr++;
                c->txq_tail = (uint8_t)((c->txq_tail + 1) & (ACL_TXQ_SZ - 1));
                c->tx_in_flight = false;
            }
        }

        /* Check if new RX packet arrived */
        if (rx_sn == c->nesn) {
            c->nesn ^= 1;
            if (rx_len > 0) {
                const uint8_t *pl = &ble_rx_raw[3];
                uint8_t pl_len = rx_len;
                bool ok = true;
                if (c->enc_rx) {
                    if (rx_len >= 5) {
                        ok = hw_ccm_decrypt(c->sk, c->iv, c->rx_ctr, 0, 0xE3, ble_rx_raw, ble_rx_dec);
                        if (ok) {
                            c->rx_ctr++;
                            pl = &ble_rx_dec[3];
                            pl_len = ble_rx_dec[1];
                        }
                    } else {
                        ok = false;
                    }
                }
                if (ok && pl_len > 0) {
                    uint8_t llid = rx_hdr & 0x03;
                    /* Auto-track LL_PHY_UPDATE_IND instant (opcode 0x18) */
                    if (llid == 3 && pl_len >= 5 && pl[0] == 0x18) {
                        c->phy_upd_2m = (pl[1] == 2);
                        c->phy_upd_instant = (uint16_t)(pl[3] | (pl[4] << 8));
                        c->phy_upd_pending = true;
                    }
                    evtq_push_rx_pdu(cid, llid, pl, pl_len);
                }
            }
        }
    } else {
        c->miss_cnt++;
        /* Stop polling dead ACLs after BLE 5.0s supervision timeout (eliminates 66x/sec 0.9ms ESB blackouts!) */
        if (aircis_active && c->miss_cnt >= 170U) {
            c->active = false;
        }
    }

    /* If Air-CIS is armed on this connection and we just hit instant, lock exact anchor! */
    if (aircis_armed && cid == aircis_arm_cid && c->evt_cnt == aircis_arm_instant) {
        aircis_next_us[0] = c->next_evt_us + aircis_arm_offset_us;
        aircis_next_us[1] = aircis_next_us[0] + AIRCIS_PAIR_OFF_US; /* +450 us back-to-back pair -> 0.45ms sync + SE1/SE2/SE3 on BOTH buds + 3.35ms contiguous ESB! */
        aircis_evt_cnt[0] = 0;
        aircis_evt_cnt[1] = 0;
        aircis_last_ack[0] = aircis_last_ack[1] = 0;
        aircis_last_se2[0] = aircis_last_se2[1] = 0;
        audio_q_head = audio_q_tail = 0;
        aircis_l_miss_streak = 0;
        aircis_active = true;
        aircis_armed = false;
        uint32_t t0 = aircis_next_us[0];
        uint8_t ev[6] = { 0xA1, cid, (uint8_t)t0, (uint8_t)(t0>>8),
                          (uint8_t)(t0>>16), (uint8_t)(t0>>24) };
        evtq_push(ev, 6);
    }

    c->evt_cnt++;
    c->next_evt_us += c->interval_us;

    g_owns_radio = false;
    esb_omni_resume();
}

/* ---- Exact 0.000 ms Shared 169-Byte Single-Packet Stereo Air-CIS (Stock Cetra Architecture!) ----
 * Sends ONE 169B packet containing BOTH Left (84B) + Right (84B) at exact T_0 (zero inter-bud offset!),
 * then takes Left ACK @ slot1_us (e.g. 962 or 1140 us) and Right ACK @ slot2_us (e.g. 1104 or 1282 us).
 * If slot1_us >= 1080 us, inserts a ~250-300 us Mini-Mouse Rescue Window right between TX end (736 us)
 * and Left ACK -> max continuous mouse blackout drops to 0.836 ms (< 1.000 ms mouse period!). */
static void run_aircis_shared(void) {
    static const uint8_t idle5[5] = { 0x00, 0x00, 0x05, 0x43, 0xC7 };
    uint32_t anchor = aircis_next_us[0];
    uint32_t evt = aircis_evt_cnt[0];

    uint8_t plen = 5;
    if (audio_q_tail != audio_q_head) {
        plen = audio_q[audio_q_tail].len;
        my_memcpy(&ble_tx_raw[3], audio_q[audio_q_tail].data, plen);
        audio_q_tail = (uint8_t)((audio_q_tail + 1) & (AUDIO_Q_SZ - 1));
        aircis_last_popped = true;
    } else {
        my_memcpy(&ble_tx_raw[3], idle5, 5);
        aircis_last_popped = false;
    }

    aircis_stamp_frame(&ble_tx_raw[3], plen, evt);
    ble_tx_raw[0] = aircis_shared_hdr0;
    ble_tx_raw[1] = plen;
    ble_tx_raw[2] = 0;
    hw_ccm_encrypt(aircis_sk, aircis_iv, 0, 1, 0xA3, ble_tx_raw, ble_tx_enc);

    uint16_t prn = 0;
    uint8_t ridx = 0;
    csa2_iso_event_ch((uint16_t)evt, aircis_aa[0], &prn, &ridx);
    uint8_t ch = csa2_next_subevent_ch(aircis_aa[0], &prn, &ridx);
    aircis_last_ch[0] = ch;
    aircis_last_ch[1] = ch;

    bool got_l = false, got_r = (aircis_slot2_us == 0U);
    uint8_t ack_l = 0, ack_r = 0;
    uint8_t ret_l = 0, ret_r = 0;
    uint8_t diag_l = 0, diag_r = 0;
    uint16_t rxdt_l = 0, rxdt_r = 0;

    while ((int32_t)(micros() - (anchor - 200U)) < 0) {
        usbd_poll();
        esb_omni_poll();
    }
    while ((int32_t)(micros() - (anchor - 100U)) < 0) {
        esb_omni_poll();
    }
    g_owns_radio = true;
    esb_omni_pause();

    /* If earbuds have been 100% silent for >=100 ms (20 frames, e.g. just put in case), drop SE2+SE3 so ESB keeps 80% radio! */
    uint8_t max_se = (aircis_l_miss_streak >= 20U) ? 1U : 3U;
    for (uint8_t se = 0; se < max_se && !got_l; se++) {
        if (se > 0) {
            if (!got_l) ret_l = se;
            if (!got_r) ret_r = se;
            ch = csa2_next_subevent_ch(aircis_aa[0], &prn, &ridx);
        }
        uint32_t anc = anchor + (uint32_t)se * aircis_sub_int_us;

        /* 1. Single shared 169B TX @ anc (finishes ~+736 us) */
        radio_ble_setup(aircis_aa[0], BLE_ADV_CRCINIT, ch, true);
        RADIO_MODECNF0 = 0x00000201UL;
        while ((int32_t)(micros() - (anc - 45U)) < 0) {}
        if (se == 0) {
            int32_t off = (int32_t)(micros() - (anc - 45U)) + 128;
            aircis_last_txoff[0] = (uint8_t)(off < 0 ? 0 : off > 255 ? 255 : off);
            aircis_last_txoff[1] = aircis_last_txoff[0];
        }
        radio_ble_tx_once(ble_tx_enc, NULL);

        if (se == 2U) break;

        /* 1.5. Optional Mini-Mouse Rescue Window between TX end (~+736 us) and first ACK slot when slot1 >= 1080 us! */
        uint32_t first_slot = !got_l ? aircis_slot1_us : aircis_slot2_us;
        if (se == 0 && (int32_t)((anc + first_slot - 115U) - micros()) > 140) {
            g_owns_radio = false;
            esb_omni_resume_mouse_slice();
            uint32_t t_usbd_stop = anc + first_slot - 175U;
            uint32_t t_esb_stop  = anc + first_slot - 115U;
            while ((int32_t)(micros() - t_usbd_stop) < 0) {
                usbd_poll();
                esb_omni_poll();
            }
            while ((int32_t)(micros() - t_esb_stop) < 0) {
                esb_omni_poll();
            }
            g_owns_radio = true;
            esb_omni_pause();
        }

        /* 2. Left ACK + Uplink Mic RX @ anc + slot1_us (or wide 700us diagnostic scan if slot1_us == 0!) */
        static uint8_t rx_l_tmp[72] __attribute__((aligned(4)));
        bool rx_l_have = false;
        uint8_t d_l_se = 0;
        uint16_t rdt_l_se = 0;
        if (!got_l) {
            radio_ble_setup(aircis_aa[0], BLE_ADV_CRCINIT, ch, true);
            RADIO_MODECNF0 = 0x00000201UL;
            uint32_t rx1_to;
            if (aircis_slot1_us == 0U) {
                rx1_to = 680U;
            } else {
                while ((int32_t)(micros() - (anc + aircis_slot1_us - 60U)) < 0) {}
                rx1_to = (aircis_slot2_us == 0U || aircis_slot2_us >= aircis_slot1_us + 200U) ? 180U : 145U;
            }
            uint32_t rx_end = 0;
            bool rx_crc = radio_ble_rx_once(ble_rx_raw, rx1_to, &rx_end);
            d_l_se = (uint8_t)((RADIO_EVENTS_ADDRESS ? 1U : 0U) | (rx_crc ? 2U : 0U));
            if (RADIO_EVENTS_ADDRESS && rx_end) {
                int32_t dt = (int32_t)(rx_end - anc);
                if (dt > 0 && dt < 65535) rdt_l_se = (uint16_t)dt;
            }
            if (rx_crc && ble_rx_raw[1] >= 5 && ble_rx_raw[1] <= 64) {
                my_memcpy(rx_l_tmp, ble_rx_raw, (uint32_t)ble_rx_raw[1] + 3U);
                rx_l_have = true;
            }
        }

        /* 3. Right ACK RX @ anc + slot2_us */
        if (!got_r) {
            radio_ble_setup(aircis_aa[0], BLE_ADV_CRCINIT, ch, true);
            RADIO_MODECNF0 = 0x00000201UL;
            while ((int32_t)(micros() - (anc + aircis_slot2_us - 60U)) < 0) {}
            uint32_t rx_end = 0;
            bool rx_crc = radio_ble_rx_once(ble_rx_raw, 180U, &rx_end);
            uint8_t d = (uint8_t)((RADIO_EVENTS_ADDRESS ? 1U : 0U) | (rx_crc ? 2U : 0U));
            uint16_t rdt = 0;
            if (RADIO_EVENTS_ADDRESS && rx_end) {
                int32_t dt = (int32_t)(rx_end - anc);
                if (dt > 0 && dt < 65535) rdt = (uint16_t)dt;
            }
            if (rx_crc && ble_rx_raw[1] >= 5 && hw_ccm_decrypt(aircis_sk, aircis_iv, 0, 0, 0xA3, ble_rx_raw, ble_rx_dec)) {
                got_r = true;
                d |= 4U;
                ack_r = ble_rx_dec[4] ? ble_rx_dec[4] : 0xFFU;
            }
            if (se == 0) { diag_r = d; rxdt_r = rdt; }
        }

        /* 4. Decrypt deferred Left ACK / Uplink Mic frame */
        if (rx_l_have) {
            if (hw_ccm_decrypt(aircis_sk, aircis_iv, 0, 0, 0xA3, rx_l_tmp, ble_rx_dec)) {
                got_l = true;
                d_l_se |= 4U;
                ack_l = ble_rx_dec[4] ? ble_rx_dec[4] : 0xFFU;
                uint8_t ul_len = ble_rx_dec[1];
                if (ul_len > 5U && ul_len <= 60U) {
                    uint8_t ul[64];
                    ul[0] = 0xA2;
                    ul[1] = (uint8_t)evt;
                    ul[2] = (uint8_t)(evt >> 8);
                    ul[3] = ul_len;
                    my_memcpy(&ul[4], &ble_rx_dec[3], ul_len);
                    evtq_push(ul, (uint8_t)(4U + ul_len));
                }
            }
        }
        if (se == 0 && d_l_se) { diag_l = d_l_se; rxdt_l = rdt_l_se; }
    }

    g_owns_radio = false;
    esb_omni_resume();
    if (got_l) aircis_l_miss_streak = 0;
    else if (aircis_l_miss_streak < 1000U) aircis_l_miss_streak++;

    aircis_last_diag[0] = diag_l; aircis_last_diag[1] = diag_r;
    aircis_last_rxdt[0] = rxdt_l; aircis_last_rxdt[1] = rxdt_r;
    aircis_last_ack[0] = ack_l;   aircis_last_ack[1] = ack_r;
    aircis_last_se2[0] = ret_l;   aircis_last_se2[1] = ret_r;
    aircis_evt_cnt[0]++;
    aircis_evt_cnt[1]++;
    if (aircis_evt_cnt[0] == 20U) {
        conns[0].active = false;
        conns[1].active = false;
    }
    aircis_next_us[0] += 5000U;
    aircis_next_us[1] += 5000U;

    uint8_t used = (uint8_t)((audio_q_head - audio_q_tail) & (AUDIO_Q_SZ - 1));
    uint8_t free_slots = (uint8_t)((AUDIO_Q_SZ - 1) - used);
    uint32_t e = aircis_evt_cnt[0];
    uint8_t flags = (uint8_t)((aircis_last_popped ? 1U : 0U) |
                              (ret_l ? 2U : 0U) |
                              (ret_r ? 4U : 0U) |
                              (ret_l >= 2U ? 8U : 0U));
    uint8_t ev[19] = { 0xA0, free_slots, (uint8_t)e, (uint8_t)(e >> 8),
                       ack_l, ack_r, flags,
                       (uint8_t)(conns[0].miss_cnt > 255 ? 255 : conns[0].miss_cnt),
                       (uint8_t)(conns[1].miss_cnt > 255 ? 255 : conns[1].miss_cnt),
                       diag_l, diag_r,
                       (uint8_t)rxdt_l, (uint8_t)(rxdt_l >> 8),
                       (uint8_t)rxdt_r, (uint8_t)(rxdt_r >> 8),
                       aircis_last_txoff[0], aircis_last_txoff[1],
                       aircis_last_ch[0], aircis_last_ch[1] };
    evtq_push(ev, 19);
}

/* ---- Back-to-Back Dual-AA Stereo Airoha Air-CIS Pair (Left @ +0 us, Right @ +450 us!) ----
 * Both earbuds get full 3-subevent CSA#2 diversity (SE1 @ +0/+450, SE2 @ +1650/+2100, SE3 @ +3300/+3750 us),
 * 0.450 ms inter-bud timing (6.7x tighter than 3.0 ms!), and 3.35 ms UNINTERRUPTED ESB mouse+kbd highway every 5 ms! */
static void run_aircis_pair(void) {
    static const uint8_t idle5[5] = { 0x00, 0x00, 0x05, 0x43, 0xC7 };
    uint32_t anchor_l = aircis_next_us[0];
    uint32_t evt = aircis_evt_cnt[0];
    bool two = (aircis_n_buds >= 2U);

    /* Pop 1 stereo/mono frame and pre-encrypt BOTH Left and Right while ESB is still 100% live (~360 us)! */
    uint8_t plen_l = 5, plen_r = 5;
    if (audio_q_tail != audio_q_head) {
        uint8_t qlen = audio_q[audio_q_tail].len;
        const uint8_t *qdata = audio_q[audio_q_tail].data;
        if (qlen == 170U) {
            plen_l = 85U;
            my_memcpy(&ble_tx_raw[3], &qdata[0], 85U);
            plen_r = 85U;
            my_memcpy(aircis_r_buf, &qdata[85], 85U);
        } else {
            plen_l = qlen;
            my_memcpy(&ble_tx_raw[3], qdata, qlen);
            plen_r = qlen;
            my_memcpy(aircis_r_buf, qdata, qlen);
        }
        audio_q_tail = (uint8_t)((audio_q_tail + 1) & (AUDIO_Q_SZ - 1));
        aircis_last_popped = true;
    } else {
        my_memcpy(&ble_tx_raw[3], idle5, 5);
        my_memcpy(aircis_r_buf, idle5, 5);
        aircis_last_popped = false;
    }

    aircis_stamp_frame(&ble_tx_raw[3], plen_l, evt);
    ble_tx_raw[0] = 0x10;
    ble_tx_raw[1] = plen_l;
    ble_tx_raw[2] = 0;
    hw_ccm_encrypt(aircis_sk, aircis_iv, 0, 1, 0xA3, ble_tx_raw, ble_tx_enc);

    if (two) {
        my_memcpy(&ble_tx_raw[3], aircis_r_buf, plen_r);
        aircis_stamp_frame(&ble_tx_raw[3], plen_r, evt);
        ble_tx_raw[0] = 0x10;
        ble_tx_raw[1] = plen_r;
        ble_tx_raw[2] = 0;
        hw_ccm_encrypt(aircis_sk, aircis_iv, 0, 1, 0xA3, ble_tx_raw, ble_tx_enc_r);
    }

    /* CSA #2 channels with Airoha +1 subevent shift for both buds */
    uint16_t prn_l = 0, prn_r = 0;
    uint8_t ridx_l = 0, ridx_r = 0;
    csa2_iso_event_ch((uint16_t)evt, aircis_aa[0], &prn_l, &ridx_l);
    uint8_t ch_l = csa2_next_subevent_ch(aircis_aa[0], &prn_l, &ridx_l);
    uint8_t ch_r = 0;
    if (two) {
        csa2_iso_event_ch((uint16_t)evt, aircis_aa[1], &prn_r, &ridx_r);
        ch_r = csa2_next_subevent_ch(aircis_aa[1], &prn_r, &ridx_r);
    }
    aircis_last_ch[0] = ch_l;
    aircis_last_ch[1] = ch_r;

    bool got_l = false, got_r = !two;
    uint8_t ack_l = 0, ack_r = 0;
    uint8_t ret_l = 0, ret_r = 0;
    uint8_t diag_l = 0, diag_r = 0;
    uint16_t rxdt_l = 0, rxdt_r = 0;

    /* Keep ESB radio live right up to anchor_l - 85 us! Only quiet usbd_poll after -170 us so EasyDMA never delays Left TX. */
    while ((int32_t)(micros() - (anchor_l - 170U)) < 0) {
        usbd_poll();
        esb_omni_poll();
    }
    while ((int32_t)(micros() - (anchor_l - 100U)) < 0) {
        esb_omni_poll();
    }
    g_owns_radio = true;
    esb_omni_pause();

    uint8_t max_se_p = (aircis_l_miss_streak >= 20U) ? 1U : 3U;
    for (uint8_t se = 0; se < max_se_p && (!got_l || !got_r); se++) {
        if (se > 0) {
            if (!got_l) { ret_l = se; ch_l = csa2_next_subevent_ch(aircis_aa[0], &prn_l, &ridx_l); }
            if (!got_r) { ret_r = se; ch_r = csa2_next_subevent_ch(aircis_aa[1], &prn_r, &ridx_r); }
        }
        uint32_t anc_l = anchor_l + (uint32_t)se * AIRCIS_SUB_INT_US;
        uint32_t anc_r = anc_l + AIRCIS_PAIR_OFF_US;

        /* 1. Left TX @ anc_l */
        if (!got_l) {
            radio_ble_setup(aircis_aa[0], BLE_ADV_CRCINIT, ch_l, true);
            RADIO_MODECNF0 = 0x00000201UL;
            while ((int32_t)(micros() - (anc_l - 45U)) < 0) {}
            if (se == 0) {
                int32_t off = (int32_t)(micros() - (anc_l - 45U)) + 128;
                aircis_last_txoff[0] = (uint8_t)(off < 0 ? 0 : off > 255 ? 255 : off);
            }
            radio_ble_tx_once(ble_tx_enc, NULL);
        }

        /* 2. Right TX @ anc_l + 450 us */
        if (!got_r) {
            radio_ble_setup(aircis_aa[1], BLE_ADV_CRCINIT, ch_r, true);
            RADIO_MODECNF0 = 0x00000201UL;
            while ((int32_t)(micros() - (anc_r - 45U)) < 0) {}
            if (se == 0) {
                int32_t off = (int32_t)(micros() - (anc_r - 45U)) + 128;
                aircis_last_txoff[1] = (uint8_t)(off < 0 ? 0 : off > 255 ? 255 : off);
            }
            radio_ble_tx_once(ble_tx_enc_r, NULL);
        }

        /* Skip SE3 ACK RX (finishes by +4145 us -> 855 us ESB before next frame!) */
        if (se == 2U) break;

        /* 3. Left ACK RX @ anc_l + slot1 (matches whatever slot1 was negotiated in 0xE4!) */
        uint16_t slot1 = aircis_slot1_us ? aircis_slot1_us : AIRCIS_ACK_SLOT_US;
        if (!got_l) {
            radio_ble_setup(aircis_aa[0], BLE_ADV_CRCINIT, ch_l, true);
            RADIO_MODECNF0 = 0x00000201UL;
            while ((int32_t)(micros() - (anc_l + slot1 - 60U)) < 0) {}
            uint32_t rx_end = 0;
            bool rx_crc = radio_ble_rx_once(ble_rx_raw, 180U, &rx_end);
            uint8_t d = (uint8_t)((RADIO_EVENTS_ADDRESS ? 1U : 0U) | (rx_crc ? 2U : 0U));
            uint16_t rdt = 0;
            if (RADIO_EVENTS_ADDRESS && rx_end) {
                int32_t dt = (int32_t)(rx_end - anc_l);
                if (dt > 0 && dt < 65535) rdt = (uint16_t)dt;
            }
            if (rx_crc && ble_rx_raw[1] >= 5 && ble_rx_raw[1] <= 64 && hw_ccm_decrypt(aircis_sk, aircis_iv, 0, 0, 0xA3, ble_rx_raw, ble_rx_dec)) {
                got_l = true;
                d |= 4U;
                ack_l = ble_rx_dec[4] ? ble_rx_dec[4] : 0xFFU;
                uint8_t ul_len = ble_rx_dec[1];
                if (ul_len > 5U && ul_len <= 60U) {
                    uint8_t ul[64];
                    ul[0] = 0xA2;
                    ul[1] = (uint8_t)evt;
                    ul[2] = (uint8_t)(evt >> 8);
                    ul[3] = ul_len;
                    my_memcpy(&ul[4], &ble_rx_dec[3], ul_len);
                    evtq_push(ul, (uint8_t)(4U + ul_len));
                }
            }
            if (se == 0) { diag_l = d; rxdt_l = rdt; }
        }

        /* 3.5. Mini Mouse Rescue Window (~230 us live ESB + USB HID flush in the dead air between L ACK and R ACK!):
         * Cuts max continuous mouse blackout from 1.73 ms -> 1.14 ms so Harpe Ace NEVER exhausts retries! */
        if (se == 0 && !got_r && (int32_t)((anc_r + slot1 - 115U) - micros()) > 120) {
            g_owns_radio = false;
            esb_omni_resume_mouse_slice();
            uint32_t t_usbd_stop = anc_r + slot1 - 175U;
            uint32_t t_esb_stop  = anc_r + slot1 - 115U;
            while ((int32_t)(micros() - t_usbd_stop) < 0) {
                usbd_poll();
                esb_omni_poll();
            }
            while ((int32_t)(micros() - t_esb_stop) < 0) {
                esb_omni_poll();
            }
            g_owns_radio = true;
            esb_omni_pause();
        }

        /* 4. Right ACK RX @ anc_r + slot1 */
        if (!got_r) {
            radio_ble_setup(aircis_aa[1], BLE_ADV_CRCINIT, ch_r, true);
            RADIO_MODECNF0 = 0x00000201UL;
            while ((int32_t)(micros() - (anc_r + slot1 - 60U)) < 0) {}
            uint32_t rx_end = 0;
            bool rx_crc = radio_ble_rx_once(ble_rx_raw, 180U, &rx_end);
            uint8_t d = (uint8_t)((RADIO_EVENTS_ADDRESS ? 1U : 0U) | (rx_crc ? 2U : 0U));
            uint16_t rdt = 0;
            if (RADIO_EVENTS_ADDRESS && rx_end) {
                int32_t dt = (int32_t)(rx_end - anc_r);
                if (dt > 0 && dt < 65535) rdt = (uint16_t)dt;
            }
            if (rx_crc && ble_rx_raw[1] >= 5 && hw_ccm_decrypt(aircis_sk, aircis_iv, 0, 0, 0xA3, ble_rx_raw, ble_rx_dec)) {
                got_r = true;
                d |= 4U;
                ack_r = ble_rx_dec[4] ? ble_rx_dec[4] : 0xFFU;
            }
            if (se == 0) { diag_r = d; rxdt_r = rdt; }
        }
    }

    g_owns_radio = false;
    esb_omni_resume();
    if (got_l) aircis_l_miss_streak = 0;
    else if (aircis_l_miss_streak < 1000U) aircis_l_miss_streak++;

    aircis_last_diag[0] = diag_l; aircis_last_diag[1] = diag_r;
    aircis_last_rxdt[0] = rxdt_l; aircis_last_rxdt[1] = rxdt_r;
    aircis_last_ack[0] = ack_l;   aircis_last_ack[1] = ack_r;
    aircis_last_se2[0] = ret_l;   aircis_last_se2[1] = ret_r;
    aircis_evt_cnt[0]++;
    aircis_evt_cnt[1]++;
    /* Once Air-CIS is established & initial LLCP PDUs have flushed (100 ms), stop both idle 30 ms ACLs
     * to eliminate 66x/sec 0.65 ms extra ESB blackouts! */
    if (aircis_evt_cnt[0] == 20U) {
        conns[0].active = false;
        conns[1].active = false;
    }
    aircis_next_us[0] += 5000U;
    aircis_next_us[1] += 5000U;

    /* Emit 1 hardware-clock-locked AUDIO_CREDIT event right at ~T_L+1495 us -> USB Bulk OUT finishes in the 3.35ms idle gap! */
    uint8_t used = (uint8_t)((audio_q_head - audio_q_tail) & (AUDIO_Q_SZ - 1));
    uint8_t free_slots = (uint8_t)((AUDIO_Q_SZ - 1) - used);
    uint32_t e = aircis_evt_cnt[0];
    uint8_t flags = (uint8_t)((aircis_last_popped ? 1U : 0U) |
                              (ret_l ? 2U : 0U) |
                              (ret_r ? 4U : 0U) |
                              (ret_l >= 2U ? 8U : 0U));
    uint8_t ev[19] = { 0xA0, free_slots, (uint8_t)e, (uint8_t)(e >> 8),
                       ack_l, ack_r, flags,
                       (uint8_t)(conns[0].miss_cnt > 255 ? 255 : conns[0].miss_cnt),
                       (uint8_t)(conns[1].miss_cnt > 255 ? 255 : conns[1].miss_cnt),
                       diag_l, diag_r,
                       (uint8_t)rxdt_l, (uint8_t)(rxdt_l >> 8),
                       (uint8_t)rxdt_r, (uint8_t)(rxdt_r >> 8),
                       aircis_last_txoff[0], aircis_last_txoff[1],
                       aircis_last_ch[0], aircis_last_ch[1] };
    evtq_push(ev, 19);
}

/* ---- Public API & Bulk EP3 Command Dispatcher ---- */
void ble_aircis_init(void) {
    my_memset(conns, 0, sizeof(conns));
    scan_active = false;
    aircis_active = false;
    audio_q_head = audio_q_tail = 0;
    evtq_head = evtq_tail = 0;
}

bool ble_aircis_owns_radio(void) {
    return g_owns_radio;
}

bool ble_aircis_soon_us(uint32_t margin_us) {
    if (!aircis_active) return false;
    int32_t rem = (int32_t)(aircis_next_us[0] - micros());
    return rem > -200 && rem < (int32_t)margin_us;
}

void ble_aircis_radio_irq(void) {
    /* BLE/Air-CIS uses synchronous microsecond polling inside its TDM slice */
    RADIO_INTENCLR = 0xFFFFFFFFUL;
}

void ble_aircis_handle_cmd(const uint8_t *data, uint8_t len) {
    if (len == 0) return;
    uint8_t cmd = data[0];

    if (cmd == 0x10 && len >= 8) { /* BLE_CONNECT [cid, mac_le(6)] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN) {
            scan_conn_id = cid;
            my_memcpy(scan_target_mac, &data[2], 6);
            scan_start_us = micros();
            scan_next_us = scan_start_us;
            dbg_scan_rx = dbg_scan_ext = dbg_scan_aux = dbg_scan_match = dbg_scan_rsp_miss = 0;
            scan_active = true;
        }
    } else if (cmd == 0x11 && len >= 4) { /* BLE_TX_PDU [cid, llid, plen, data...] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN && conns[cid].active) {
            ble_conn_t *c = &conns[cid];
            uint8_t next = (uint8_t)((c->txq_head + 1) & (ACL_TXQ_SZ - 1));
            if (next != c->txq_tail) {
                uint8_t plen = data[3];
                if (plen > len - 4) plen = (uint8_t)(len - 4);
                c->txq[c->txq_head].llid = data[2];
                c->txq[c->txq_head].len = plen;
                my_memcpy(c->txq[c->txq_head].data, &data[4], plen);
                c->txq_head = next;
                /* Auto-track outgoing Central LL_PHY_UPDATE_IND (0x18) instant! */
                if (data[2] == 3 && plen >= 5 && data[4] == 0x18) {
                    c->phy_upd_2m = (data[5] == 2);
                    c->phy_upd_instant = (uint16_t)(data[7] | (data[8] << 8));
                    c->phy_upd_pending = true;
                }
            }
        }
    } else if (cmd == 0x12 && len >= 26) { /* BLE_SET_ENC [cid, sk_le(16), iv_le(8)] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN && conns[cid].active) {
            ble_conn_t *c = &conns[cid];
            my_memcpy(c->sk, &data[2], 16);
            my_memcpy(c->iv, &data[18], 8);
            c->tx_ctr = 0;
            c->rx_ctr = 0;
            c->enc_tx = true;
            c->enc_rx = true;
        }
    } else if (cmd == 0x13 && len >= 3) { /* BLE_SET_PHY [cid, phy(1/2)] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN && conns[cid].active) {
            conns[cid].phy_2m = (data[2] == 2);
        }
    } else if (cmd == 0x14 && len >= 6) { /* BLE_SET_INTERVAL [cid, interval_us(u32)] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN && conns[cid].active) {
            conns[cid].interval_us = (uint32_t)data[2] | ((uint32_t)data[3] << 8) |
                                     ((uint32_t)data[4] << 16) | ((uint32_t)data[5] << 24);
        }
    } else if (cmd == 0x15 && len >= 2) { /* BLE_DISCONNECT [cid] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN) conns[cid].active = false;
        if (scan_active && (scan_conn_id == cid || cid == 0xFFU)) scan_active = false;
    } else if (cmd == 0x16 && len >= 6) { /* BLE_TX_PDU_CHUNK [cid, llid, tot, off, data...] */
        uint8_t cid = data[1], llid = data[2], tot = data[3], off = data[4];
        uint8_t n = (uint8_t)(len - 5);
        if (off == 0) {
            ble_tx_asm_cid = cid;
            ble_tx_asm_llid = llid;
            ble_tx_asm_tot = tot;
        }
        if (tot <= 251 && off + n <= tot) {
            my_memcpy(&ble_tx_asm[off], &data[5], n);
            if (off + n == tot && cid < BLE_MAX_CONN && conns[cid].active) {
                ble_conn_t *c = &conns[cid];
                uint8_t next = (uint8_t)((c->txq_head + 1) & (ACL_TXQ_SZ - 1));
                if (next != c->txq_tail) {
                    c->txq[c->txq_head].llid = ble_tx_asm_llid;
                    c->txq[c->txq_head].len = ble_tx_asm_tot;
                    my_memcpy(c->txq[c->txq_head].data, ble_tx_asm, ble_tx_asm_tot);
                    c->txq_head = next;
                }
            }
        }
    } else if (cmd == 0x17 && len >= 2) { /* BLE_GET_ANCHOR [cid] */
        uint8_t cid = data[1];
        if (cid < BLE_MAX_CONN) {
            ble_conn_t *c = &conns[cid];
            uint8_t ev[12];
            ev[0] = 0x97; ev[1] = cid;
            ev[2] = (uint8_t)c->evt_cnt; ev[3] = (uint8_t)(c->evt_cnt >> 8);
            ev[4] = (uint8_t)c->next_evt_us; ev[5] = (uint8_t)(c->next_evt_us >> 8);
            ev[6] = (uint8_t)(c->next_evt_us >> 16); ev[7] = (uint8_t)(c->next_evt_us >> 24);
            ev[8] = (uint8_t)c->interval_us; ev[9] = (uint8_t)(c->interval_us >> 8);
            ev[10] = (uint8_t)(c->interval_us >> 16); ev[11] = (uint8_t)(c->interval_us >> 24);
            evtq_push(ev, 12);
        }
    } else if (cmd == 0x19 && len >= 7) { /* BLE_SET_LOCAL_MAC [mac_le(6)] */
        my_memcpy(local_mac_le, &data[1], 6);
    } else if (cmd == 0x18) { /* BLE_DEBUG */
        uint8_t ev[60];
        ev[0] = 0x98;
        ev[1] = (uint8_t)scan_active;
        ev[2] = (uint8_t)conns[0].active;
        ev[3] = (uint8_t)conns[1].active;
        ev[4] = (uint8_t)dbg_scan_rx; ev[5] = (uint8_t)(dbg_scan_rx >> 8);
        ev[6] = (uint8_t)dbg_scan_ext; ev[7] = (uint8_t)(dbg_scan_ext >> 8);
        ev[8] = (uint8_t)dbg_scan_aux; ev[9] = (uint8_t)(dbg_scan_aux >> 8);
        ev[10] = (uint8_t)dbg_scan_match; ev[11] = (uint8_t)(dbg_scan_match >> 8);
        ev[12] = (uint8_t)dbg_scan_rsp_miss; ev[13] = (uint8_t)(dbg_scan_rsp_miss >> 8);
        ev[14] = (uint8_t)conns[0].evt_cnt; ev[15] = (uint8_t)(conns[0].evt_cnt >> 8);
        ev[16] = (uint8_t)conns[0].miss_cnt; ev[17] = (uint8_t)(conns[0].miss_cnt >> 8);
        ev[18] = dbg_rsp_addr;
        ev[19] = dbg_rsp_crc;
        ev[20] = dbg_rsp_b0;
        ev[21] = dbg_rsp_b1;
        ev[22] = (uint8_t)dbg_evt0_dt;
        ev[23] = (uint8_t)(dbg_evt0_dt >> 8);
        ev[24] = (uint8_t)(dbg_evt0_dt >> 16);
        ev[25] = (uint8_t)(dbg_evt0_dt >> 24);
        my_memcpy(&ev[26], dbg_acl_log, 16);
        my_memcpy(&ev[42], dbg_conn_rsp, 16);
        ev[58] = evtq_head;
        ev[59] = evtq_tail;
        evtq_push(ev, 60);
    } else if (cmd == 0x19 && len >= 7) { /* BLE_SET_LOCAL_MAC [mac_le(6)] */
        my_memcpy(local_mac_le, &data[1], 6);
    } else if (cmd == 0x20 && len >= 41) { /* AIRCIS_ARM [aa_l(4), iv(8), sk(16), cid(1), instant(2), offset_us(4), n_buds(1), aa_r(4)] */
        aircis_aa[0] = (uint32_t)data[1] | ((uint32_t)data[2] << 8) |
                       ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 24);
        my_memcpy(aircis_iv, &data[5], 8);
        my_memcpy(aircis_sk, &data[13], 16);
        aircis_arm_cid = data[29];
        aircis_arm_instant = (uint16_t)(data[30] | (data[31] << 8));
        aircis_arm_offset_us = (uint32_t)data[32] | ((uint32_t)data[33] << 8) |
                               ((uint32_t)data[34] << 16) | ((uint32_t)data[35] << 24);
        aircis_n_buds = data[36];
        aircis_aa[1] = (uint32_t)data[37] | ((uint32_t)data[38] << 8) |
                       ((uint32_t)data[39] << 16) | ((uint32_t)data[40] << 24);
        if (len >= 46) {
            my_memcpy(aircis_ch_map, &data[41], 5);
            aircis_ch_map[4] &= 0x1F;
        } else {
            aircis_ch_map[0] = 0xFF; aircis_ch_map[1] = 0xFF;
            aircis_ch_map[2] = 0xFF; aircis_ch_map[3] = 0xFF;
            aircis_ch_map[4] = 0x1F;
        }
        uint8_t cnt = 0;
        for (uint8_t c = 0; c < 37U; c++) {
            if (aircis_ch_map[c >> 3] & (1U << (c & 7))) cnt++;
        }
        aircis_ch_cnt = cnt ? cnt : 37U;
        if (len >= 52) {
            aircis_slot1_us   = (uint16_t)(data[46] | (data[47] << 8));
            aircis_slot2_us   = (uint16_t)(data[48] | (data[49] << 8));
            aircis_sub_int_us = (uint16_t)(data[50] | (data[51] << 8));
        } else {
            aircis_slot1_us   = AIRCIS_ACK_SLOT_US;
            aircis_slot2_us   = 1104U;
            aircis_sub_int_us = (aircis_aa[0] == aircis_aa[1]) ? 1486U : AIRCIS_SUB_INT_US;
        }
        aircis_active = false;
        aircis_armed = true;
    } else if (cmd == 0x21 && len >= 4) { /* AUDIO_FRAME_CHUNK [off, total_len, data...] */
        uint8_t off = data[1];
        uint8_t tot = data[2];
        uint8_t n = (uint8_t)(len - 3);
        if (off == 0) {
            audio_rx_got = 0;
            audio_rx_total = tot;
        }
        if (tot <= 172 && off + n <= tot) {
            my_memcpy(&audio_rx_asm[off], &data[3], n);
            audio_rx_got = (uint8_t)(off + n);
            if (audio_rx_got == audio_rx_total && audio_rx_total > 0) {
                uint8_t next = (uint8_t)((audio_q_head + 1) & (AUDIO_Q_SZ - 1));
                if (next != audio_q_tail) {
                    audio_q[audio_q_head].len = audio_rx_total;
                    my_memcpy(audio_q[audio_q_head].data, audio_rx_asm, audio_rx_total);
                    audio_q_head = next;
                }
                audio_rx_got = 0;
            }
        }
    } else if (cmd == 0x22) { /* AIRCIS_STOP */
        aircis_active = false;
        scan_active = false;
        aircis_l_miss_streak = 0;
    } else if (cmd == 0x23 && len >= 2) { /* AIRCIS_SET_HDR0 [hdr0] */
        aircis_shared_hdr0 = data[1];
    }
}

void ble_aircis_poll(void) {
    /* Drain 1 pending Bulk EP3 event if USB IN EP3 is free */
    if (evtq_tail != evtq_head && usbd_is_configured()) {
        if (usbd_send_bulk(evtq[evtq_tail].data, evtq[evtq_tail].len)) {
            evtq_tail = (uint8_t)((evtq_tail + 1) & (EVTQ_SZ - 1));
        }
    }

    uint32_t now = micros();

    /* 1. Highest priority: Air-CIS (Shared 169B if AA_L == AA_R, else Dual-AA Pair) */
    if (aircis_active) {
        int32_t rem = (int32_t)(aircis_next_us[0] - now);
        if (rem <= 650) {
            if (aircis_n_buds >= 2U && aircis_aa[0] == aircis_aa[1]) {
                run_aircis_shared();
            } else {
                run_aircis_pair();
            }
            return;
        }
    }

    /* 2. BLE ACL events (only if enough room before next Air-CIS!) */
    for (uint8_t i = 0; i < BLE_MAX_CONN; i++) {
        if (!conns[i].active) continue;
        int32_t rem = (int32_t)(conns[i].next_evt_us - now);
        if (rem <= 280) {
            bool cis_soon = false;
            if (aircis_active) {
                if ((int32_t)(aircis_next_us[0] - now) < 1550) cis_soon = true;
            }
            if (cis_soon) {
                conns[i].next_evt_us += conns[i].interval_us;
                conns[i].evt_cnt++;
            } else {
                run_acl_event(i);
                return;
            }
        }
    }

    /* 3. Cooperative extended scan slice (0.9 ms slice every 6 ms -> 85% ESB radio stays free!) */
    if (scan_active && (int32_t)(now - scan_next_us) >= 0) {
        bool room = true;
        if (aircis_active) {
            uint8_t n = (aircis_n_buds >= 2) ? 2U : 1U;
            for (uint8_t k = 0; k < n; k++) {
                if ((int32_t)(aircis_next_us[k] - now) <= 1800) room = false;
            }
        }
        for (uint8_t i = 0; i < BLE_MAX_CONN; i++) {
            if (conns[i].active && (int32_t)(conns[i].next_evt_us - now) <= 2500) room = false;
        }
        if (room) run_scan_slice();
    }
}
