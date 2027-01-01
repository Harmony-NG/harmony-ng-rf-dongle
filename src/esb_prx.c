#include "esb_prx.h"
#include "rf_proto.h"
#include "nrf52840.h"
#include "nrf52840_bitfields.h"
#include <string.h>

/* Verified Harmony/CC2544 24-channel table (CODE:04EB, 2405..2474 MHz, 3 MHz step) */
static const uint8_t CH_TABLE[24] = {
    5, 8, 11, 14, 17, 20, 23, 26,
    29, 32, 35, 38, 41, 44, 47, 50,
    53, 56, 59, 62, 65, 68, 71, 74
};

static uint8_t g_rx_buf[72] __attribute__((aligned(4)));
static uint8_t g_tx_buf[72] __attribute__((aligned(4)));

static esb_stats_t s_st;
/* Lock-free single-producer (RADIO_IRQHandler) / single-consumer (main) RX queue */
#define RXQ_DEPTH 16
typedef struct {
    uint8_t  pipe_hw;
    uint8_t  s1;
    uint8_t  len;
    uint8_t  data[32];
    uint16_t rxcrc;
    uint8_t  freq;
    uint8_t  crc_ok;
    uint32_t t_cyc;   /* DWT cycle counter at END (64 MHz) */
} esb_rx_item_t;

/* Time since the previous pairing-pipe frame, for the log (passive sniff: an ACK follows its
 * frame by about 144 us + its own air time). */
volatile uint8_t g_pair_rx_freq;
volatile uint32_t g_pair_rx_dt_us = 0;
volatile uint8_t g_pair_rx_freq = 0; /* channel of the last pairing-pipe frame, for the log */
static uint32_t s_prev_pair_cyc = 0;
/* A CC2544 host's ACK carries the frame's PID + 2 (mod 4), not the same PID: seen on every
 * ACK of a real Hub (frame PID 3 -> ACK 1, 0 -> 2, 1 -> 3, 2 -> 0). Command 'j<n>' changes it. */
static uint8_t s_ack_pid_add = 2;
static inline uint8_t ack_s1(uint8_t frame_pid) {
    return (uint8_t)(((frame_pid + s_ack_pid_add) & 0x03u) << 1); /* PID, NO_ACK=0 */
}
static uint8_t s_sniff_log = 0;
/* Logical radio pipe -> remote slot (while pairing is open slot 0 is on pipe 7) */
static inline uint8_t hw_to_slot(uint8_t hw) {
    if (s_st.pairing_open) return hw == 7u ? 0u : (hw == 0u ? 0xFFu : hw);
    return hw;
} /* passive: log every frame (command 'n') */
extern void cdc_log(const char *fmt, ...);

static esb_rx_item_t s_rxq[RXQ_DEPTH];
static volatile uint8_t s_rxq_head = 0;
static volatile uint8_t s_rxq_tail = 0;
static volatile uint32_t s_isr_now_ms = 0;

static volatile uint8_t  s_ch_idx = 0;
static volatile uint32_t s_last_hop_ms = 0;
static volatile uint32_t s_caller_ms[RF_MAX_PIPES]; /* the last frame of each remote */
static uint32_t s_dwell_ms = 40;
static volatile bool     s_locked = false;
/* Hopping chosen (not a fixed channel): a channel the remotes went silent on is let go again */
static bool              s_hop_auto = true;
#define RELOCK_SILENCE_MS 1500u
static uint8_t  s_prefixes[6];
static uint8_t  s_last_pid[RF_MAX_PIPES];
static uint16_t s_last_crc[RF_MAX_PIPES];
static uint32_t s_last_rx_ms[RF_MAX_PIPES];
static bool     s_last_valid[RF_MAX_PIPES];
static uint8_t  s_last_rx[40];
static uint8_t  s_last_rx_len = 0;
static uint8_t  s_last_rx_pipe = 0xFF;
static uint8_t  s_last_rx_crc = 0;
static uint8_t  s_last_rx_freq = 0;

static volatile bool s_txing_ack = false;
static volatile uint8_t s_ack_pipe = 0;
static volatile bool s_ack_had_pay = false;
static volatile uint16_t s_ack_sent_flag[RF_MAX_PIPES];

/* A burst after the ACK of a burst poll (rf_proto.h). The remote's radio needs time to change from its
 * poll to receiving, and less between two frames; both on top of the 40 us the transmitter starts in. */
static volatile bool s_bursting = false;
static bool     s_burst_follows = false;
static volatile uint32_t s_irq_ms;
static uint8_t  s_burst_pid = 0;
static uint16_t s_burst_first_us = 300, s_burst_gap_us = 40;

/* Per-pipe ACK-payload retry cache (re-sent on duplicate PID+RXCRC) */
static uint8_t  s_isr_last_pid[RF_MAX_PIPES];
static uint16_t s_isr_last_crc[RF_MAX_PIPES];
static bool     s_isr_last_valid[RF_MAX_PIPES];
static uint8_t  s_ack_cache[RF_MAX_PIPES][32];
static uint8_t  s_ack_cache_len[RF_MAX_PIPES];
static bool     s_ack_cache_valid[RF_MAX_PIPES];

/* Stops the radio and waits until it is off. The shorts go first: with the passive
 * DISABLED->RXEN short still set, the radio turned RX back on at once and the wait never ended
 * (passive mode, then any reconfiguration such as opening pairing, hung the firmware). */
static void radio_disable_wait(void) {
    NRF_RADIO->SHORTS = 0;
    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
}

/* Hardware ACK: after a received frame END->DISABLE, then DISABLED->TXEN starts the ACK exactly
 * TIFS after the frame, with no CPU in between. The END interrupt points PACKETPTR at the ACK
 * (TX START comes TIFS later), or stops the radio for a frame that gets no ACK. */
static void delay_us_busy(uint8_t us);

static uint32_t rx_ack_short(void) {
    return s_st.hwack ? RADIO_SHORTS_DISABLED_TXEN_Msk : 0u;
}

/* The ACK in g_tx_buf goes out: with hwack the radio is already on its way to TX */
static void ack_go(void) {
    if (s_st.hwack) {
        NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
        return;
    }
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
    if (s_st.tx_delay_us) delay_us_busy(s_st.tx_delay_us);
    NRF_RADIO->TASKS_TXEN = 1;
}

/* The configured ramp-up; a burst changes it to the fast one */
static void set_ramp_up(void) {
    NRF_RADIO->MODECNF0 = ((s_st.ru_fast ? RADIO_MODECNF0_RU_Fast : RADIO_MODECNF0_RU_Default) << RADIO_MODECNF0_RU_Pos);
}

static void start_rx(void) {
    s_txing_ack = false;
    s_burst_follows = s_bursting = false;
    NRF_TIMER3->TASKS_STOP = 1;
    NRF_RADIO->INTENCLR = 0xFFFFFFFFu;
    radio_disable_wait();
    set_ramp_up(); /* a burst may have been cut off */
    NRF_RADIO->FREQUENCY = s_st.freq;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_CRCOK = 0;
    NRF_RADIO->EVENTS_CRCERROR = 0;
    NRF_RADIO->PACKETPTR = (uint32_t)g_rx_buf;
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
                        RADIO_SHORTS_ADDRESS_RSSISTART_Msk |
                        RADIO_SHORTS_END_DISABLE_Msk |
                        (s_st.passive ? RADIO_SHORTS_DISABLED_RXEN_Msk : rx_ack_short());
    NRF_RADIO->INTENSET = RADIO_INTENSET_ADDRESS_Msk | RADIO_INTENSET_END_Msk;
    NRF_RADIO->TASKS_RXEN = 1;
}

static uint8_t bitrev8(uint8_t b) {
    b = (uint8_t)(((b & 0xF0u) >> 4) | ((b & 0x0Fu) << 4));
    b = (uint8_t)(((b & 0xCCu) >> 2) | ((b & 0x33u) << 2));
    b = (uint8_t)(((b & 0xAAu) >> 1) | ((b & 0x55u) << 1));
    return b;
}

static uint32_t bitrev32_per_byte(uint32_t v) {
    return ((uint32_t)bitrev8((uint8_t)(v >> 0))  << 0)  |
           ((uint32_t)bitrev8((uint8_t)(v >> 8))  << 8)  |
           ((uint32_t)bitrev8((uint8_t)(v >> 16)) << 16) |
           ((uint32_t)bitrev8((uint8_t)(v >> 24)) << 24);
}

static uint8_t xform_pfx(uint8_t p) {
    return s_st.addr_rbit ? bitrev8(p) : p;
}

static void apply_radio_config(void) {
    NRF_RADIO->POWER = 1;
    radio_disable_wait();

    /* Verified Harmony PHY: 2 Mbps GFSK, whitening OFF, CRC-16/CCITT init 0xFFFF.
     * Use RU_Default (130 us ramp-up) to match nRF24L01+/CC2544 ESB TIFS RX window! */
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_2Mbit << RADIO_MODE_MODE_Pos);
    set_ramp_up();
    NRF_RADIO->TXPOWER = (RADIO_TXPOWER_TXPOWER_Pos4dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TIFS = s_st.tifs_us;

    NRF_RADIO->PCNF0 = (6u << RADIO_PCNF0_LFLEN_Pos) |
                       (0u << RADIO_PCNF0_S0LEN_Pos) |
                       (3u << RADIO_PCNF0_S1LEN_Pos) |
                       (RADIO_PCNF0_S1INCL_Include << RADIO_PCNF0_S1INCL_Pos) |
                       ((s_st.plen16 ? RADIO_PCNF0_PLEN_16bit : RADIO_PCNF0_PLEN_8bit) << RADIO_PCNF0_PLEN_Pos);

    NRF_RADIO->PCNF1 = (RF_BURST_AIR << RADIO_PCNF1_MAXLEN_Pos) |
                       (0u  << RADIO_PCNF1_STATLEN_Pos) |
                       (4u  << RADIO_PCNF1_BALEN_Pos)   |
                       ((s_st.endian ? RADIO_PCNF1_ENDIAN_Big : RADIO_PCNF1_ENDIAN_Little) << RADIO_PCNF1_ENDIAN_Pos) |
                       (RADIO_PCNF1_WHITEEN_Disabled << RADIO_PCNF1_WHITEEN_Pos);

    NRF_RADIO->CRCCNF = (RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos) |
                        ((s_st.skipaddr ? RADIO_CRCCNF_SKIPADDR_Skip : RADIO_CRCCNF_SKIPADDR_Include) << RADIO_CRCCNF_SKIPADDR_Pos);
    NRF_RADIO->CRCPOLY = 0x11021u;
    NRF_RADIO->CRCINIT = 0xFFFFu;

    uint32_t hw_base = s_st.addr_rbit ? bitrev32_per_byte(s_st.base0) : s_st.base0;
    /* During pairing, bind logical pipe 0 (BASE0 + PREFIX0.AP0) directly to
     * 0xBB0ADCA575 so pairing RX/TX uses the exact same proven pipe-0 hardware path
     * as operational TIME_SYNC ACKs. */
    if (s_st.pairing_open) {
        uint32_t pair_base = (0xBBu << 0) | (0x0Au << 8) | (0xDCu << 16) | (0xA5u << 24);
        NRF_RADIO->BASE0 = s_st.addr_rbit ? bitrev32_per_byte(pair_base) : pair_base;
        NRF_RADIO->PREFIX0 = (uint32_t)xform_pfx(0x75u);
        /* The Hub's own pipes stay on too (BASE1): slots 1..5 on pipes 1..5, slot 0 on pipe 7.
         * A remote takes its new address straight after the step 1 reply. */
        NRF_RADIO->PREFIX0 |= ((uint32_t)xform_pfx(s_prefixes[1]) << 8)  |
                              ((uint32_t)xform_pfx(s_prefixes[2]) << 16) |
                              ((uint32_t)xform_pfx(s_prefixes[3]) << 24);
        NRF_RADIO->BASE1 = hw_base;
        NRF_RADIO->PREFIX1 = ((uint32_t)xform_pfx(s_prefixes[4]) << 0) |
                             ((uint32_t)xform_pfx(s_prefixes[5]) << 8) |
                             ((uint32_t)xform_pfx(s_prefixes[0]) << 24);
        uint32_t rxa = 0x01u; /* pipe 0 = pairing 0xBB0ADCA575 */
        for (uint8_t i = 0; i < 6; i++) {
            if (s_prefixes[i]) rxa |= 1u << (i == 0 ? 7u : i);
        }
        NRF_RADIO->RXADDRESSES = rxa;
    } else {
        NRF_RADIO->BASE0 = hw_base;
        NRF_RADIO->PREFIX0 =
            ((uint32_t)xform_pfx(s_prefixes[0]) << 0)  |
            ((uint32_t)xform_pfx(s_prefixes[1]) << 8)  |
            ((uint32_t)xform_pfx(s_prefixes[2]) << 16) |
            ((uint32_t)xform_pfx(s_prefixes[3]) << 24);
        NRF_RADIO->BASE1 = hw_base;
        NRF_RADIO->PREFIX1 =
            ((uint32_t)xform_pfx(s_prefixes[4]) << 0)  |
            ((uint32_t)xform_pfx(s_prefixes[5]) << 8)  |
            ((uint32_t)xform_pfx(RF_MCAST_PREFIX) << 16); /* pipe 6: multicast video TX only */
        NRF_RADIO->RXADDRESSES = 0x3Fu; /* pipes 0..5 operational */
    }

    NVIC_SetPriority(RADIO_IRQn, 0);
    NVIC_ClearPendingIRQ(RADIO_IRQn);
    NVIC_EnableIRQ(RADIO_IRQn);
    start_rx();
}

void esb_prx_init(void) {
    NRF_RNG->EVENTS_VALRDY = 0;
    NRF_RNG->TASKS_START = 1;
    while (!NRF_RNG->EVENTS_VALRDY) {}
    NRF_RNG->TASKS_STOP = 1;
    rf_burst_seed((uint8_t)NRF_RNG->VALUE);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    memset(&s_st, 0, sizeof(s_st));
    s_st.freq = 65; /* Start on known-active Harmony channel, still sweeps if hopping */
    s_st.hopping = true;
    s_st.endian = 1;    /* Big-Endian payload/PCF/CRC (ESB) */
    s_st.addr_rbit = 1; /* nRF52840 shifts BASE/PREFIX LSBit-first even in BE mode */
    s_st.ru_fast = 0;   /* Default to RU_Default (130 us) to match CC2544 ESB TIFS */
    s_st.tifs_us = 130; /* a real Hub answers ~133 us after the frame */
    s_st.hwack = 1;     /* ACK by the DISABLED->TXEN short: the CPU-started ACK never reached the remote */
    s_locked = false;
    memset(s_last_valid, 0, sizeof(s_last_valid));
    memset(s_isr_last_valid, 0, sizeof(s_isr_last_valid));
    memset(s_ack_cache_valid, 0, sizeof(s_ack_cache_valid));
    memset(s_prefixes, 0, sizeof(s_prefixes));
    apply_radio_config();
}

void esb_prx_configure_addrs(uint32_t base0, const uint8_t prefixes[6]) {
    __disable_irq();
    s_st.base0 = base0;
    memcpy(s_prefixes, prefixes, 6);
    apply_radio_config();
    __enable_irq();
}

void esb_prx_set_pairing(bool open) {
    if (s_st.pairing_open == (open ? 1u : 0u)) return;
    s_st.pairing_open = open ? 1u : 0u;
    apply_radio_config();
}

void esb_prx_set_freq(uint8_t freq, bool hopping) {
    s_st.freq = freq;
    s_st.hopping = hopping;
    s_hop_auto = hopping;
    s_locked = !hopping;
    start_rx();
}

void esb_prx_set_endian(uint8_t endian) {
    s_st.endian = endian ? 1 : 0;
    apply_radio_config();
}

static uint32_t bswap32(uint32_t v) {
    return ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) |
           ((v & 0x00FF0000u) >> 8)  | ((v & 0xFF000000u) >> 24);
}

void esb_prx_toggle_bswap(void) {
    s_st.base0 = bswap32(s_st.base0);
    s_st.bswapped ^= 1u;
    apply_radio_config();
}

void esb_prx_toggle_rbit(void) {
    s_st.addr_rbit ^= 1u;
    apply_radio_config();
}

void esb_prx_toggle_ru(void) {
    s_st.ru_fast ^= 1u;
    apply_radio_config();
}

void esb_prx_toggle_plen(void) {
    s_st.plen16 ^= 1u;
    apply_radio_config();
}

void esb_prx_set_tx_delay(uint8_t us) {
    s_st.tx_delay_us = us;
}

void esb_prx_toggle_passive(void) {
    s_st.passive ^= 1u;
    s_st.ru_fast = s_st.passive ? 1u : 0u; /* passive: catch ACKs ~144 us after a frame */
    apply_radio_config();
    __disable_irq();
    start_rx();
    __enable_irq();
}

void esb_prx_tx_pairing_standalone(const uint8_t *pay, uint8_t len, uint8_t s1) {
    if (!pay || len == 0 || len > 32) return;
    __disable_irq();
    g_tx_buf[0] = len;
    g_tx_buf[1] = (uint8_t)(s1 & 0x07u);
    memcpy(&g_tx_buf[2], pay, len);
    s_txing_ack = true;
    s_ack_pipe = 7u;
    s_ack_had_pay = true;
    NRF_RADIO->TXADDRESS = 0u;
    NRF_RADIO->PACKETPTR = (uint32_t)g_tx_buf;
    NRF_RADIO->EVENTS_END = 0;
    radio_disable_wait();
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    NRF_RADIO->TASKS_TXEN = 1;
    __enable_irq();
}

static void delay_us_busy(uint8_t us) {
    /* ~64 MHz Cortex-M4: ~16 loop iters per us */
    for (volatile uint32_t i = 0; i < (uint32_t)us * 16u; i++) {
        __NOP();
    }
}

void esb_prx_toggle_skipaddr(void) {
    s_st.skipaddr ^= 1u;
    apply_radio_config();
}

uint8_t esb_prx_get_last_rx(uint8_t *out, uint8_t max_len, uint8_t *pipe_out, uint8_t *crc_out, uint8_t *freq_out) {
    uint8_t n = (s_last_rx_len > max_len) ? max_len : s_last_rx_len;
    if (n > 0) memcpy(out, s_last_rx, n);
    if (pipe_out) *pipe_out = s_last_rx_pipe;
    if (crc_out) *crc_out = s_last_rx_crc;
    if (freq_out) *freq_out = s_last_rx_freq;
    return n;
}

void esb_prx_get_stats(esb_stats_t *out) {
    *out = s_st;
}

/* The next frame of the burst goes out after a pause; false: that was the last one */
static bool burst_send(uint16_t pause_us) {
    if (!rf_burst_next(&g_tx_buf[2])) return false;
    g_tx_buf[0] = RF_BURST_AIR;
    g_tx_buf[1] = (uint8_t)((++s_burst_pid & 3u) << 1 | 1u); /* PID, NO_ACK */
    while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
    NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos);
    NRF_RADIO->PACKETPTR = (uint32_t)g_tx_buf;
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    if (pause_us == 0) {
        NRF_RADIO->TASKS_TXEN = 1;
        return true;
    }
    NRF_TIMER3->TASKS_STOP = 1;
    NRF_TIMER3->TASKS_CLEAR = 1;
    NRF_TIMER3->PRESCALER = 4; /* 1 us */
    NRF_TIMER3->BITMODE = TIMER_BITMODE_BITMODE_16Bit;
    NRF_TIMER3->SHORTS = TIMER_SHORTS_COMPARE0_STOP_Msk;
    NRF_TIMER3->EVENTS_COMPARE[0] = 0;
    NRF_TIMER3->CC[0] = pause_us;
    NRF_PPI->CH[0].EEP = (uint32_t)&NRF_TIMER3->EVENTS_COMPARE[0];
    NRF_PPI->CH[0].TEP = (uint32_t)&NRF_RADIO->TASKS_TXEN;
    NRF_PPI->CHENSET = 1u;
    NRF_TIMER3->TASKS_START = 1;
    return true;
}

#define CALLER_MS 50u /* this long after its last frame a remote counts as polling */

/* A transmission that began and never ended: the receiver starts again, else the link is lost */
#define TX_STUCK_MS 20u
#define MCAST_TX_CYCLES 64000u /* the same for a multicast frame: 1 ms at 64 MHz, it takes 0.35 ms */

static void burst_end(void) {
    s_bursting = false;
    while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
    set_ramp_up();
}

void esb_prx_set_burst_gaps(uint16_t first_us, uint16_t gap_us) {
    s_burst_first_us = first_us;
    s_burst_gap_us = gap_us;
}

/* One waiting frame for several remotes, while nothing else goes out. The receiver is off for 0.35 ms: a remote
 * that polls meanwhile polls again. */
void esb_prx_send_mcast(void) {
    uint8_t ch;
    __disable_irq();
    /* a remote that polls for a waiting frame gets it first: it is not heard while this sends */
    bool wanted = false;
    for (uint8_t p = 0; p < RF_MAX_PIPES; p++)
        wanted |= s_isr_now_ms - s_caller_ms[p] < CALLER_MS && rf_proto_ack_payload_waits(p);
    /* a pending interrupt: a frame just arrived, and its ACK goes first */
    if (!wanted && !NVIC_GetPendingIRQ(RADIO_IRQn) && !s_st.passive && !s_st.pairing_open && !s_bursting && !s_burst_follows && !s_txing_ack && rf_mcast_next(&ch, &g_tx_buf[2])) {
        if (s_locked) s_last_hop_ms = s_isr_now_ms; /* remotes that listen are silent: stay where they will call */
        radio_disable_wait();
        NRF_RADIO->FREQUENCY = ch;
        NRF_RADIO->TXADDRESS = 6u;
        g_tx_buf[0] = RF_BURST_AIR;
        g_tx_buf[1] = (uint8_t)((++s_burst_pid & 3u) << 1 | 1u); /* no ACK */
        NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos);
        NRF_RADIO->PACKETPTR = (uint32_t)g_tx_buf;
        NRF_RADIO->EVENTS_END = 0;
        NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
        NRF_RADIO->TASKS_TXEN = 1;
        uint32_t t0 = DWT->CYCCNT;
        while (!NRF_RADIO->EVENTS_END) {
            if (DWT->CYCCNT - t0 > MCAST_TX_CYCLES) { /* never ended: start_rx() stops it */
                s_st.tx_stuck++;
                break;
            }
        }
        start_rx();
    }
    __enable_irq();
}

static void start_ack_tx_isr(uint8_t pipe_hw, uint8_t radio_pipe, uint8_t pid, uint16_t rxcrc) {
    bool is_retry = s_isr_last_valid[pipe_hw] &&
                    (s_isr_last_pid[pipe_hw] == pid) &&
                    (s_isr_last_crc[pipe_hw] == rxcrc);
    s_isr_last_valid[pipe_hw] = true;
    s_isr_last_pid[pipe_hw]   = pid;
    s_isr_last_crc[pipe_hw]   = rxcrc;

    bool has_pay = false;
    bool offer = false; /* of the radio's own, not a frame the host waits for */
    uint8_t pay_len = 0;
    if (is_retry && s_ack_cache_valid[pipe_hw]) {
        /* Exact retransmit: re-send the cached ACK payload. The remote reads it, and polls for the
         * burst again */
        s_burst_follows = false;
        has_pay = true;
        pay_len = s_ack_cache_len[pipe_hw];
        memcpy(&g_tx_buf[2], s_ack_cache[pipe_hw], pay_len);
    } else {
        /* New frame confirms previous ACK landed: pull next queued payload */
        s_ack_cache_valid[pipe_hw] = false;
        uint8_t pay[32];
        if (rf_proto_pop_ack_payload(pipe_hw, pay, &pay_len) ||
            (s_st.pairing_open && rf_proto_pop_pairing_ack_newpipe(pay, &pay_len)) ||
            (offer = !s_burst_follows && rf_burst_offer(pipe_hw, pay), offer)) {
            if (offer) pay_len = 32;
            else s_burst_follows = false; /* the remote reads this frame, and polls for the burst again */
            has_pay = true;
            memcpy(s_ack_cache[pipe_hw], pay, pay_len);
            s_ack_cache_len[pipe_hw] = pay_len;
            s_ack_cache_valid[pipe_hw] = true;
            memcpy(&g_tx_buf[2], pay, pay_len);
        }
    }

    g_tx_buf[0] = has_pay ? pay_len : 0;
    g_tx_buf[1] = ack_s1(pid);

    s_txing_ack = true;
    s_ack_pipe = pipe_hw;
    s_ack_had_pay = has_pay && !is_retry && !offer;

    NRF_RADIO->TXADDRESS = radio_pipe;
    NRF_RADIO->PACKETPTR = (uint32_t)g_tx_buf;
    NRF_RADIO->EVENTS_END = 0;
    ack_go();
}

void RADIO_IRQHandler(void) {
    s_irq_ms = s_isr_now_ms;
    if (NRF_RADIO->EVENTS_ADDRESS) {
        NRF_RADIO->EVENTS_ADDRESS = 0;
        if (!s_txing_ack) s_st.addr_hits++;
    }

    if (NRF_RADIO->EVENTS_END) {
        NRF_RADIO->EVENTS_END = 0;
        if (s_txing_ack) {
            if (s_bursting || s_burst_follows) {
                uint16_t pause = s_bursting ? s_burst_gap_us : s_burst_first_us;
                if (s_burst_follows && s_ack_had_pay && s_ack_pipe < RF_MAX_PIPES) {
                    s_st.tx_ack_ok++;
                    s_ack_sent_flag[s_ack_pipe]++;
                }
                s_ack_had_pay = false;
                s_burst_follows = false;
                s_bursting = true;
                if (burst_send(pause)) return;
                burst_end();
            }
            /* ACK TX just finished: switch straight back to RX */
            s_txing_ack = false;
            if (s_ack_had_pay) {
                s_st.tx_ack_ok++;
                if (s_ack_pipe < RF_MAX_PIPES) s_ack_sent_flag[s_ack_pipe]++;
            }
            NRF_RADIO->EVENTS_ADDRESS = 0;
            NRF_RADIO->EVENTS_END = 0;
            NRF_RADIO->PACKETPTR = (uint32_t)g_rx_buf;
            NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
                                RADIO_SHORTS_ADDRESS_RSSISTART_Msk |
                                RADIO_SHORTS_END_DISABLE_Msk;
            while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
            NRF_RADIO->TASKS_RXEN = 1;
            NRF_RADIO->SHORTS |= rx_ack_short(); /* the DISABLED of this RX's frame starts the ACK */
            return;
        }

        s_st.rx_total++;
        uint8_t crc_ok = (NRF_RADIO->CRCSTATUS != 0) ? 1u : 0u;
        uint8_t pipe_hw = (uint8_t)(NRF_RADIO->RXMATCH & 0x07u);
        uint8_t len = g_rx_buf[0];
        if (len > 32) len = 32;
        uint8_t s1 = g_rx_buf[1];
        uint16_t rxcrc = (uint16_t)(NRF_RADIO->RXCRC & 0xFFFFu);

        /* Enqueue packet metadata for main loop (never block ISR!) */
        uint8_t next = (uint8_t)((s_rxq_head + 1u) % RXQ_DEPTH);
        bool burst_poll = crc_ok && len == RF_BURST_POLL_LEN && g_rx_buf[2] == 0x00 && g_rx_buf[3] == RF_BURST_POLL;
        if (next != s_rxq_tail && !burst_poll) {
            esb_rx_item_t *it = &s_rxq[s_rxq_head];
            it->pipe_hw = pipe_hw;
            it->s1 = s1;
            it->len = len;
            it->rxcrc = rxcrc;
            it->freq = s_st.freq;
            it->crc_ok = crc_ok;
            it->t_cyc = DWT->CYCCNT;
            if (len > 0) memcpy(it->data, &g_rx_buf[2], len);
            s_rxq_head = next;
        }

        if (crc_ok) {
            s_st.rx_crc_ok++;
            if (s_st.passive) {
                /* Silent passive sniff: never transmit ACKs! While pairing is open the lock is
                 * let go after a silence (esb_prx_poll): the remote tries channel after channel
                 * until the host answers, and the exchange to see is on the host's channel. */
                s_last_hop_ms = s_isr_now_ms;
                s_locked = true;
                if (!s_st.pairing_open) s_st.hopping = false;
            }
        } else {
            s_st.rx_crc_err++;
        }
        if (s_st.passive) {
            /* The DISABLED->RXEN short already restarted RX (fast ramp-up, ~40 us), in time for
             * the other side's ACK about 144 us after this frame. */
            NRF_RADIO->EVENTS_ADDRESS = 0;
            NRF_RADIO->PACKETPTR = (uint32_t)g_rx_buf;
            return;
        }
        if (crc_ok) {
            if (s_st.pairing_open && pipe_hw == 0u) {
                /* Lock onto the pairing channel while remote sends 0x5F retries */
                s_last_hop_ms = s_isr_now_ms;
                s_locked = true;
                s_st.hopping = false;
                /* Immediate ACK on pairing pipe 0 (proven BASE0+PREFIX0 path!) */
                uint8_t pay[32];
                uint8_t pay_len = 0;
                bool has_pay = rf_proto_pop_pairing_ack(pay, &pay_len);
                g_tx_buf[0] = has_pay ? pay_len : 0;
                g_tx_buf[1] = ack_s1((uint8_t)(s1 >> 1));
                if (has_pay) memcpy(&g_tx_buf[2], pay, pay_len);
                s_txing_ack = true;
                s_ack_pipe = 7u; /* mark as pairing ACK so we don't emit 0x42 */
                s_ack_had_pay = has_pay;
                NRF_RADIO->TXADDRESS = 0u;
                NRF_RADIO->PACKETPTR = (uint32_t)g_tx_buf;
                NRF_RADIO->EVENTS_END = 0;
                ack_go();
                return;
            } else if (hw_to_slot(pipe_hw) < RF_MAX_PIPES) {
                s_last_hop_ms = s_isr_now_ms;
                s_caller_ms[hw_to_slot(pipe_hw)] = s_isr_now_ms;
                s_locked = true;
                s_st.hopping = false;
                uint8_t pid = (uint8_t)((s1 >> 1) & 0x03u);
                s_burst_follows = rf_burst_on_poll(hw_to_slot(pipe_hw), &g_rx_buf[2], len) != 0;
                start_ack_tx_isr(hw_to_slot(pipe_hw), pipe_hw, pid, rxcrc);
                return;
            }
        }

        NRF_RADIO->EVENTS_ADDRESS = 0;
        NRF_RADIO->EVENTS_END = 0;
        NRF_RADIO->PACKETPTR = (uint32_t)g_rx_buf;
        if (s_st.hwack) radio_disable_wait(); /* no ACK for this frame: stop the TX the short began */
        while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {}
        NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk |
                            RADIO_SHORTS_END_DISABLE_Msk | rx_ack_short();
        NRF_RADIO->TASKS_RXEN = 1;
    }
}

void esb_prx_poll(uint32_t now_ms, bool host_idle) {
    s_isr_now_ms = now_ms;

    __disable_irq();
    if (s_txing_ack && now_ms - s_irq_ms > TX_STUCK_MS) {
        s_st.tx_stuck++;
        s_irq_ms = now_ms;
        start_rx();
    }
    __enable_irq();

    /* Notify rf_proto of completed ACK-payload TXs. USB takes one report per millisecond and the
     * radio can send more frames than that: what was sent while reports wait goes into one. */
    for (uint8_t p = 0; host_idle && p < RF_MAX_PIPES; p++) {
        if (!s_ack_sent_flag[p]) continue;
        __disable_irq();
        uint8_t n = s_ack_sent_flag[p] > 255u ? 255u : (uint8_t)s_ack_sent_flag[p]; /* the rest: next report */
        s_ack_sent_flag[p] -= n;
        __enable_irq();
        rf_proto_on_ack_payload_sent(p, n);
    }

    /* Drain received frames queued by RADIO_IRQHandler */
    while (s_rxq_tail != s_rxq_head) {
        esb_rx_item_t it = s_rxq[s_rxq_tail];
        s_rxq_tail = (uint8_t)((s_rxq_tail + 1u) % RXQ_DEPTH);

        if (s_sniff_log) {
            /* One line per frame: time since the previous frame tells an ACK (~TIFS + air time
             * after its frame) from a new frame */
            static uint32_t prev_cyc;
            uint32_t dt = (it.t_cyc - prev_cyc) / 64u;
            prev_cyc = it.t_cyc;
            cdc_log("SN dt=%lu p=%u c=%u len=%u s1=%02X:", (unsigned long)dt, it.pipe_hw, it.crc_ok,
                    it.len, it.s1);
            for (uint8_t i = 0; i < it.len && i < 32u; i++) cdc_log(" %02X", it.data[i]);
            cdc_log("\r\n");
        }
        if (s_st.passive && s_sniff_log && s_st.pairing_open) continue; /* sniff only */
        s_last_rx_pipe = it.pipe_hw;
        s_last_rx_crc  = it.crc_ok;
        s_last_rx_freq = it.freq;
        s_last_rx_len  = (uint8_t)(it.len + 2u);
        if (s_last_rx_len > sizeof(s_last_rx)) s_last_rx_len = sizeof(s_last_rx);
        s_last_rx[0] = it.len;
        s_last_rx[1] = it.s1;
        if (it.len > 0) memcpy(&s_last_rx[2], it.data, s_last_rx_len - 2u);

        if (s_st.pairing_open && it.crc_ok && it.pipe_hw == 0u) {
            g_pair_rx_dt_us = (it.t_cyc - s_prev_pair_cyc) / 64u;
            g_pair_rx_freq = it.freq;
            s_prev_pair_cyc = it.t_cyc;
            rf_proto_on_pairing_rx(it.s1, it.data, it.len);
        } else if (it.crc_ok && hw_to_slot(it.pipe_hw) < RF_MAX_PIPES) {
            it.pipe_hw = hw_to_slot(it.pipe_hw);
            uint8_t pid = (uint8_t)((it.s1 >> 1) & 0x03u);
            bool is_dup = s_last_valid[it.pipe_hw] &&
                          (s_last_pid[it.pipe_hw] == pid) &&
                          (s_last_crc[it.pipe_hw] == it.rxcrc) &&
                          ((now_ms - s_last_rx_ms[it.pipe_hw]) < 500u);
            s_last_valid[it.pipe_hw] = true;
            s_last_pid[it.pipe_hw]   = pid;
            s_last_crc[it.pipe_hw]   = it.rxcrc;
            s_last_rx_ms[it.pipe_hw] = now_ms;
            if (!is_dup) {
                rf_proto_on_radio_rx(it.pipe_hw, it.s1, it.data, it.len);
            }
        }
    }

    if (s_locked && s_st.passive && s_st.pairing_open && s_st.hopping && now_ms - s_last_hop_ms >= 300u)
        s_locked = false; /* the remote moved on to another channel */
    if (s_locked && s_hop_auto && !s_st.passive && now_ms - s_last_hop_ms >= RELOCK_SILENCE_MS) {
        /* No remote heard for a while: it may be looking for us elsewhere (after pairing the
         * Elite left the pairing channel). Hop until a remote is heard again. */
        s_locked = false;
        s_st.hopping = true;
    }
    if (!s_locked && s_st.hopping && (now_ms - s_last_hop_ms >= s_dwell_ms)) {
        s_last_hop_ms = now_ms;
        s_ch_idx = (uint8_t)((s_ch_idx + 1u) % sizeof(CH_TABLE));
        s_st.freq = CH_TABLE[s_ch_idx];
        __disable_irq();
        start_rx();
        __enable_irq();
    }
}

void esb_prx_toggle_hwack(void) {
    s_st.hwack ^= 1u;
    __disable_irq();
    apply_radio_config();
    __enable_irq();
}

void esb_prx_set_tifs(uint16_t us) {
    s_st.tifs_us = us;
    __disable_irq();
    apply_radio_config();
    __enable_irq();
}

void esb_prx_set_prefix(uint8_t idx, uint8_t prefix) {
    if (idx >= 6) return;
    s_prefixes[idx] = prefix;
    __disable_irq();
    apply_radio_config();
    __enable_irq();
}

void esb_prx_toggle_sniff_log(void) { s_sniff_log ^= 1u; }
void esb_prx_set_ack_pid_add(uint8_t n) { s_ack_pid_add = n & 0x03u; }
