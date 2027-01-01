#include "rf_proto.h"
#include <string.h>

#define RF_DOWN_LEN 28u /* a data frame without its slot */
#define LINK_LOST_TIMEOUT_MS 10000u

static rf_host_tx_cb_t       s_tx = NULL;
static rf_log_cb_t           s_log = NULL;
static rf_pair_state_cb_t    s_pair_cb = NULL;
static rf_bonds_changed_cb_t s_bonds_cb = NULL;

static uint8_t   s_hub_addr[4];
static rf_pipe_t s_pipes[RF_MAX_PIPES];
static uint8_t   s_power_mode = 0x20;
static bool      s_pairing = false;
static uint32_t  s_pairing_end_ms = 0;
static uint32_t  s_last_tick_ms = 0;

/* Single-slot pairing ACK payload (popped by RADIO_IRQHandler on pipe 7) */
static uint8_t          s_pair_ack[22];
static volatile uint8_t s_pair_ack_len = 0;
static int8_t           s_pair_slot = -1;
static uint8_t          s_pair_mode = 0;
static uint32_t         s_pair_done_ms = 0; /* step 3 seen: close after the reply had time to go out */
static void pair_finish(void);

/* Per-pipe ACK-payload ring buffers (downlink Hub -> Remote) */
static rf_frame_item_t s_ackq[RF_MAX_PIPES][RF_ACKQ_DEPTH];
static volatile uint8_t s_ackq_head[RF_MAX_PIPES];
static volatile uint8_t s_ackq_tail[RF_MAX_PIPES];

static void emit_report(const uint8_t *buf, uint16_t len) {
    if (s_tx) s_tx(buf, len);
}

static void emit_nak(uint8_t slot, uint8_t sub_id, uint8_t reg, uint8_t err) {
    uint8_t r[7] = { 0x10, slot, 0x8F, sub_id, reg, err, 0x00 };
    emit_report(r, sizeof(r));
}

static bool ackq_push(uint8_t pipe_idx, const uint8_t *data, uint8_t len) {
    if (pipe_idx >= RF_MAX_PIPES || len > RF_ACKQ_MAX_LEN) return false;
    uint8_t next = (uint8_t)((s_ackq_head[pipe_idx] + 1u) % RF_ACKQ_DEPTH);
    if (next == s_ackq_tail[pipe_idx]) return false; /* full */
    memcpy(s_ackq[pipe_idx][s_ackq_head[pipe_idx]].data, data, len);
    s_ackq[pipe_idx][s_ackq_head[pipe_idx]].len = len;
    s_ackq_head[pipe_idx] = next;
    return true;
}

/* Debug: queue raw bytes as a slot's next ACK payload (CDC command Q) */
bool rf_proto_queue_raw(uint8_t slot, const uint8_t *data, uint8_t len) {
    if (slot < 1 || slot > RF_MAX_PIPES) return false;
    return ackq_push((uint8_t)(slot - 1u), data, len);
}

bool rf_proto_ack_payload_waits(uint8_t pipe_idx) {
    return pipe_idx < RF_MAX_PIPES && s_ackq_head[pipe_idx] != s_ackq_tail[pipe_idx];
}

bool rf_proto_pop_ack_payload(uint8_t pipe_idx, uint8_t *out, uint8_t *out_len) {
    if (pipe_idx >= RF_MAX_PIPES) return false;
    if (s_ackq_head[pipe_idx] == s_ackq_tail[pipe_idx]) return false;
    rf_frame_item_t *it = &s_ackq[pipe_idx][s_ackq_tail[pipe_idx]];
    memcpy(out, it->data, it->len);
    *out_len = it->len;
    s_ackq_tail[pipe_idx] = (uint8_t)((s_ackq_tail[pipe_idx] + 1u) % RF_ACKQ_DEPTH);
    return true;
}

void rf_proto_on_ack_payload_sent(uint8_t pipe_idx, uint8_t count) {
    if (pipe_idx >= RF_MAX_PIPES) return;
    /* Emit CC2544 hardware TX status report: 20 <slot> 42 00, and the number of frames (a CC2544
     * reports each one by itself) */
    uint8_t st[32];
    memset(st, 0, sizeof(st));
    st[0] = 0x20;
    st[1] = (uint8_t)(pipe_idx + 1u);
    st[2] = 0x42;
    st[3] = 0x00;
    st[4] = count;
    emit_report(st, sizeof(st));
}

void rf_proto_set_callbacks(rf_pair_state_cb_t pair_cb, rf_bonds_changed_cb_t bonds_cb) {
    s_pair_cb = pair_cb;
    s_bonds_cb = bonds_cb;
}

static uint8_t alloc_free_prefix(uint8_t slot) {
    uint8_t cand = (uint8_t)(0x1Eu + slot);
    for (int tries = 0; tries < 64; tries++, cand++) {
        if (cand == 0x00 || cand == 0xFF || cand == 0x55 || cand == 0xAA || cand == RF_MCAST_PREFIX) continue;
        bool used = false;
        for (int i = 0; i < RF_MAX_PIPES; i++) {
            if (s_pipes[i].active && s_pipes[i].prefix == cand) { used = true; break; }
        }
        if (!used) return cand;
    }
    return (uint8_t)(0x11u + slot);
}

void rf_proto_open_pairing(uint8_t seconds, uint32_t now_ms) {
    if (seconds == 0) seconds = 30;
    s_pairing = true;
    s_pairing_end_ms = now_ms + (uint32_t)seconds * 1000u;
    s_pair_ack_len = 0;
    s_pair_slot = -1;
    s_pair_done_ms = 0;
    if (s_pair_cb) s_pair_cb(true);
    uint8_t r[7] = { 0x10, 0x01, 0x4A, 0x01, 0x00, 0x00, 0x00 };
    emit_report(r, sizeof(r));
    if (s_log) s_log("PROTO: PAIRING OPEN (%us)\r\n", seconds);
}

void rf_proto_close_pairing(void) {
    if (!s_pairing) return;
    s_pairing = false;
    s_pair_ack_len = 0;
    /* a slot taken by step 1 of a pairing that never finished is free again */
    if (s_pair_slot >= 0 && s_pair_slot < RF_MAX_PIPES && !s_pipes[s_pair_slot].linked) {
        s_pipes[s_pair_slot].active = false;
        if (s_log) s_log("PAIR: unfinished, slot %d freed\r\n", s_pair_slot + 1);
    }
    s_pair_slot = -1;
    s_pair_done_ms = 0;
    if (s_pair_cb) s_pair_cb(false);
    uint8_t r[7] = { 0x10, 0xFF, 0x4A, 0x00, 0x00, 0x00, 0x00 };
    emit_report(r, sizeof(r));
    if (s_log) s_log("PROTO: PAIRING CLOSED\r\n");
}

void rf_proto_set_pair_mode(uint8_t mode) { s_pair_mode = mode; }
uint8_t rf_proto_get_pair_mode(void) { return s_pair_mode; }

bool rf_proto_pop_pairing_ack(uint8_t *out, uint8_t *out_len) {
    uint8_t n = s_pair_ack_len;
    if (n == 0) return false;
    memcpy(out, s_pair_ack, n);
    *out_len = n;
    return true;
}

/* The pairing reply for a frame on the remote's new pipe: steps 2 and 3 only (not RSP1) */
bool rf_proto_pop_pairing_ack_newpipe(uint8_t *out, uint8_t *out_len) {
    if (!s_pairing || s_pair_ack_len == 0) return false;
    if (s_pair_ack[1] == 0x1Fu && s_pair_ack[2] == 0x01u) return false;
    /* One ACK only: a resend of the frame gets it again from the ACK cache, and the remote's
     * next frames (its 4F 06 01 confirmation, then data) must not get it as a data report */
    bool ok = rf_proto_pop_pairing_ack(out, out_len);
    s_pair_ack_len = 0;
    return ok;
}

static uint8_t equad_csum(const uint8_t *buf, uint8_t len) {
    uint8_t s = 0;
    for (uint8_t i = 0; i < len; i++) s = (uint8_t)(s + buf[i]);
    return (uint8_t)(0u - s);
}

uint8_t rf_proto_build_rsp1(uint8_t out[22], uint8_t rand_id) {
    static const uint8_t caps[7] = { 0x28, 0x40, 0x21, 0x04, 0x02, 0x07, 0x04 };
    memset(out, 0, 22);
    out[0] = rand_id;
    out[1] = 0x5Fu;
    out[2] = 0x01u;
    memcpy(&out[3], s_hub_addr, 4);
    out[7] = 0x1Eu;
    memcpy(&out[8], caps, 7);
    out[20] = 0xFFu;
    out[21] = equad_csum(out, 21);
    return 22;
}

/*
 * Pairing on the public pairing address, as the Hub's CC2544 host firmware (v39.01) answers it
 * (reverse engineered clean-room: type switch at CODE:1532 -> 0x1F handler 0x1242 -> step switch,
 * step 1 = 0x1277, step 2 = 0x13EF, step 3 = 0x14CC; checksum 0x3F5F; lengths 0x0CA1).
 * The Hub keeps one 22-byte reply buffer and answers in the ACK payload of the remote's next frame.
 * Remote request byte 1 is 0x5F (report 0x1F with the 0x40 flag); the Hub's reply byte 1 is 0x1F
 * (steps 1, 2) or 0x0F (step 3, "pairing complete": 0F 06 02 03).
 *   RSP1: [rnd] 1F 01 [hub addr:4] [prefix] [req8] 88 0B 04 01 [req13] [req14&0x2F] 00.. [csum]
 *   RSP2: [rnd] 1F 02 [hub nonce:4] [req7..10] [req11..14] [req15] 00.. [csum]   (22 bytes)
 *   RSP3: [rnd] 0F 06 02 03 [buf5..8 as left by RSP2] [csum]                     (10 bytes)
 * csum = 0 - sum(bytes before it).
 */
static uint8_t  s_rsp[22];          /* the Hub's shared reply buffer (0x0082 in the CC2544) */
static uint32_t s_nonce_state = 0x6A09E667u;
static uint8_t  s_req2_nonce[4], s_req2_serial[4], s_rsp2_nonce[4];

static uint32_t pair_rand32(void) {
    s_nonce_state ^= s_last_tick_ms;
    s_nonce_state = s_nonce_state * 1664525u + 1013904223u;
    return s_nonce_state;
}

static void pair_queue(uint8_t len_wo_csum) {
    s_rsp[len_wo_csum] = equad_csum(s_rsp, len_wo_csum);
    memcpy(s_pair_ack, s_rsp, (uint8_t)(len_wo_csum + 1u));
    s_pair_ack_len = (uint8_t)(len_wo_csum + 1u);
}

static void pair_log_tx(const char *what) {
    if (!s_log) return;
    s_log("PAIR TX %s (%uB):", what, s_pair_ack_len);
    for (uint8_t i = 0; i < s_pair_ack_len; i++) s_log(" %02X", s_pair_ack[i]);
    s_log("\r\n");
}

void rf_proto_on_pairing_rx(uint8_t s1, const uint8_t *payload, uint8_t len) {
    if (!s_pairing || !payload) return;

    if (s_log) {
        extern volatile uint32_t g_pair_rx_dt_us;
        extern volatile uint8_t g_pair_rx_freq;
        s_log("PAIR RX ch=%u dt=%lu s1=%02X (%uB):", g_pair_rx_freq, (unsigned long)g_pair_rx_dt_us, s1, len);
        for (uint8_t i = 0; i < len && i < 32; i++) s_log(" %02X", payload[i]);
        s_log("\r\n");
    }

    if (len < 3 || (payload[1] & 0x1Fu) != 0x1Fu) return;
    uint8_t step = payload[2];

    if (step == 0x01u && len >= 22) {
        if (s_pair_done_ms) return;
        int slot_idx = s_pair_slot;
        if (slot_idx < 0) {
            for (int i = 0; i < RF_MAX_PIPES; i++) {
                if (!s_pipes[i].active) { slot_idx = i; break; }
            }
            if (slot_idx < 0) {
                if (s_log) s_log("PAIR: no free slot\r\n");
                return;
            }
            s_pair_slot = (int8_t)slot_idx;
            uint8_t prefix = alloc_free_prefix((uint8_t)slot_idx);
            uint16_t equad_id = (uint16_t)(((uint16_t)payload[9] << 8) | payload[10]);
            /* until request 2 brings the remote's serial number */
            uint8_t raddr[4] = { 0x00, 0x00, 0x00, (uint8_t)(slot_idx + 1) };
            const char *name = (equad_id == 0x401Eu) ? "Harmony 20+" : "Juniper";
            rf_proto_set_pipe((uint8_t)slot_idx, prefix, equad_id, raddr, name);
            s_pipes[slot_idx].linked = false;
            if (s_log) s_log("PAIR step1: slot=%d prefix=0x%02X equad=0x%04X\r\n",
                             slot_idx + 1, prefix, equad_id);
        }
        memset(s_rsp, 0, sizeof(s_rsp));
        s_rsp[0] = payload[0];
        s_rsp[1] = 0x1Fu;
        s_rsp[2] = 0x01u;
        memcpy(&s_rsp[3], s_hub_addr, 4);
        s_rsp[7] = s_pipes[slot_idx].prefix;
        s_rsp[8] = payload[8];
        s_rsp[9] = 0x88u;               /* the Hub's wireless PID 0x880B */
        s_rsp[10] = 0x0Bu;
        s_rsp[11] = 0x04u;
        s_rsp[12] = 0x01u;
        s_rsp[13] = payload[13];
        s_rsp[14] = (uint8_t)(payload[14] & 0x2Fu);
        pair_queue(21);
        pair_log_tx("RSP1");
        return;
    }

    if (step == 0x02u && len >= 16) {
        if (s_pair_slot < 0 || s_pair_done_ms) return;
        memcpy(s_req2_nonce, &payload[3], 4);
        memcpy(s_req2_serial, &payload[7], 4);
        /* the remote's serial number: what the Hub's CC2544 reports for the pipe (83 B5 3n), and
         * what hub_rf shows as the slot's RF address. Kept with the bond at the end of pairing. */
        memcpy(s_pipes[s_pair_slot].rf_addr, &payload[7], 4);
        /* one nonce per pairing: retries of request 2 get the same answer */
        if (s_rsp[2] != 0x02u) {
            uint32_t r = pair_rand32();
            s_rsp2_nonce[0] = (uint8_t)(r >> 24); s_rsp2_nonce[1] = (uint8_t)(r >> 16);
            s_rsp2_nonce[2] = (uint8_t)(r >> 8);  s_rsp2_nonce[3] = (uint8_t)r;
        }
        s_rsp[0] = payload[0];
        s_rsp[1] = 0x1Fu;
        s_rsp[2] = 0x02u;
        memcpy(&s_rsp[3], s_rsp2_nonce, 4);
        memcpy(&s_rsp[7], &payload[7], 4);
        memcpy(&s_rsp[11], &payload[11], 4);
        s_rsp[15] = payload[15];
        pair_queue(21);
        pair_log_tx("RSP2");
        return;
    }

    if (step == 0x03u && len >= 5) {
        if (s_pair_slot < 0) return;
        uint8_t slot_idx = (uint8_t)s_pair_slot;
        uint8_t nlen = payload[4];
        if (nlen > 14) nlen = 14;
        if (nlen > 0 && (uint8_t)(5u + nlen) <= len) {
            memset(s_pipes[slot_idx].name, 0, sizeof(s_pipes[slot_idx].name));
            memcpy(s_pipes[slot_idx].name, &payload[5], nlen);
        }
        s_rsp[0] = payload[0];
        s_rsp[1] = 0x0Fu;
        s_rsp[2] = 0x06u;
        s_rsp[3] = 0x02u;
        s_rsp[4] = 0x03u;
        pair_queue(9);
        pair_log_tx("RSP3");
        if (!s_pair_done_ms) {
            s_pair_done_ms = s_last_tick_ms ? s_last_tick_ms : 1u;
            if (s_log) s_log("PAIR step3: name='%s' (closing in 1.5 s)\r\n", s_pipes[slot_idx].name);
        }
        return;
    }
}

static void pair_finish(void) {
    if (s_pair_slot < 0) { rf_proto_close_pairing(); return; }
    uint8_t slot_idx = (uint8_t)s_pair_slot;
    s_pipes[slot_idx].linked = true;
    if (s_bonds_cb) s_bonds_cb();
    if (s_log) s_log("PAIR done: bonded slot=%d prefix=0x%02X name='%s'\r\n",
                     slot_idx + 1, s_pipes[slot_idx].prefix, s_pipes[slot_idx].name);
    /* What the Hub's CC2544 reports: 4A pairing done (code 0, status 0) on the slot, then link up */
    uint8_t done[7] = { 0x10, (uint8_t)(slot_idx + 1), 0x4A, 0x00, 0x00, 0x00, 0x00 };
    emit_report(done, sizeof(done));
    uint16_t equad_id = s_pipes[slot_idx].equad_id;
    uint8_t ev[7] = {
        0x10, (uint8_t)(slot_idx + 1), 0x41, 0x04, 0x87,
        (uint8_t)(equad_id & 0xFF), (uint8_t)(equad_id >> 8)
    };
    emit_report(ev, sizeof(ev));
    rf_proto_close_pairing();
}

void rf_proto_init(rf_host_tx_cb_t tx_cb, rf_log_cb_t log_cb) {
    s_tx = tx_cb;
    s_log = log_cb;
    memset(s_hub_addr, 0, sizeof(s_hub_addr));
    memset(s_pipes, 0, sizeof(s_pipes));
    for (uint8_t i = 0; i < RF_MAX_PIPES; i++) {
        s_ackq_head[i] = 0;
        s_ackq_tail[i] = 0;
    }
    s_power_mode = 0x20;
    s_pairing = false;
}

static volatile bool s_addr_dirty = false;
bool rf_proto_take_addr_dirty(void) { bool d = s_addr_dirty; s_addr_dirty = false; return d; }

void rf_proto_set_hub_addr(const uint8_t addr4[4]) {
    memcpy(s_hub_addr, addr4, 4);
}

void rf_proto_get_hub_addr(uint8_t out4[4]) {
    memcpy(out4, s_hub_addr, 4);
}

void rf_proto_set_pipe(uint8_t idx, uint8_t prefix, uint16_t equad_id,
                       const uint8_t rf_addr[4], const char *name) {
    if (idx >= RF_MAX_PIPES) return;
    s_addr_dirty = true; /* the radio listens on the new pipe at once (main loop) */
    rf_pipe_t *p = &s_pipes[idx];
    p->active = (equad_id != 0);
    p->prefix = prefix;
    p->equad_id = equad_id;
    if (rf_addr) memcpy(p->rf_addr, rf_addr, 4);
    else memset(p->rf_addr, 0, 4);
    memset(p->name, 0, sizeof(p->name));
    if (name) {
        size_t n = strlen(name);
        if (n > sizeof(p->name) - 1) n = sizeof(p->name) - 1;
        memcpy(p->name, name, n);
    }
}

const rf_pipe_t *rf_proto_get_pipe(uint8_t idx) {
    if (idx >= RF_MAX_PIPES) return NULL;
    return &s_pipes[idx];
}

uint8_t rf_proto_power_mode(void) { return s_power_mode; }
bool rf_proto_pairing_open(void) { return s_pairing; }

static void handle_reg_read_83_b5(uint8_t pipe) {
    uint8_t r[20];
    memset(r, 0, sizeof(r));
    r[0] = 0x11;
    r[1] = 0xFF;
    r[2] = 0x83;
    r[3] = 0xB5;
    r[4] = pipe;

    if (pipe == 0x03) {
        memcpy(&r[5], s_hub_addr, 4);
        emit_report(r, sizeof(r));
        return;
    }
    if (pipe >= 0x20 && pipe <= 0x25) {
        uint8_t idx = (uint8_t)(pipe - 0x20);
        /* an empty pipe reads as zeros, as on the Hub's CC2544: hub_rf then frees the slot */
        if (!s_pipes[idx].active) { emit_report(r, sizeof(r)); return; }
        r[5] = s_pipes[idx].prefix;
        r[6] = 0x28;
        r[7] = (uint8_t)(s_pipes[idx].equad_id >> 8);
        r[8] = (uint8_t)(s_pipes[idx].equad_id & 0xFF);
        r[9] = 0x04; r[10] = 0x02; r[11] = 0x07; r[12] = 0x04;
        emit_report(r, sizeof(r));
        return;
    }
    if (pipe >= 0x30 && pipe <= 0x35) {
        uint8_t idx = (uint8_t)(pipe - 0x30);
        if (!s_pipes[idx].active) { emit_report(r, sizeof(r)); return; }
        memcpy(&r[5], s_pipes[idx].rf_addr, 4);
        r[9] = 0x0A;
        emit_report(r, sizeof(r));
        return;
    }
    if (pipe >= 0x40 && pipe <= 0x45) {
        uint8_t idx = (uint8_t)(pipe - 0x40);
        if (!s_pipes[idx].active) { emit_report(r, sizeof(r)); return; }
        uint8_t n = (uint8_t)strlen(s_pipes[idx].name);
        if (n > 14) n = 14;
        r[5] = n;
        memcpy(&r[6], s_pipes[idx].name, n);
        emit_report(r, sizeof(r));
        return;
    }
    emit_nak(0xFF, 0x83, 0xB5, 0x03);
}

/* One data frame for a remote ([hdr] [msg] [flags] [payload:25]): its next ACK payload */
static void queue_downlink(uint8_t slot, const uint8_t *frame, uint16_t len) {
    /* On air a stock Hub sends [01] [12] [48] [hdr] [msg] [flags] [payload] in the ACK
     * payload: the remote's CC2544 drops byte 0 and hands its host 20 <slot> 12 48 <hdr> ...
     * Air types 0x10-0x12 from this host the remote's CC2544 keeps to itself (swept: every
     * other type passes), so the dongle sends 0x13, which remote_ui takes as well.
     * The uplink is 00 D2 <slot> <hdr> ... */
    uint8_t air[32];
    memset(air, 0, sizeof(air));
    air[0] = 0x01;
    air[1] = 0x13;
    air[2] = 0x48;
    memcpy(&air[3], frame, len > RF_DOWN_LEN ? RF_DOWN_LEN : len);
    /* Last byte: checksum, all 32 bytes sum to 0 (as every frame on air: a remote's radio
     * drops a payload without it) */
    air[31] = equad_csum(air, 31);
    if (!ackq_push((uint8_t)(slot - 1u), air, 32)) {
        emit_nak(slot, 0x12, frame[1], 0x05); /* queue full */
    }
}

void rf_proto_handle_host_report(const uint8_t *pkt, uint16_t len) {
    if (!pkt || len == 0) return;
    uint8_t rid = pkt[0];

    /* Report 0x10: Control / Register queries */
    if (rid == 0x10 && len >= 4) {
        uint8_t sub = pkt[2];
        uint8_t reg = pkt[3];
        uint8_t p0  = (len >= 5) ? pkt[4] : 0;

        /* Init: 10 FF 80 00 00 01 00 -> 10 FF 80 00 00 00 00 */
        if (sub == 0x80 && reg == 0x00) {
            uint8_t r[7] = { 0x10, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x00 };
            emit_report(r, sizeof(r));
            if (s_log) s_log("PROTO: INIT OK\r\n");
            return;
        }
        /* FW version: 10 FF 81 F1 01 00 00 -> v39.00 (0x27) */
        if (sub == 0x81 && reg == 0xF1) {
            if (p0 != 0x01) { emit_nak(0xFF, 0x81, 0xF1, 0x03); return; }
            uint8_t r[7] = { 0x10, 0xFF, 0x81, 0xF1, 0x01, 0x27, 0x00 };
            emit_report(r, sizeof(r));
            return;
        }
        /* Short register reads */
        if (sub == 0x81) {
            uint8_t r[7] = { 0x10, 0xFF, 0x81, reg, 0x00, 0x00, 0x00 };
            if (reg == 0x00 || reg == 0x02) { r[5] = 0x01; emit_report(r, sizeof(r)); return; }
            if (reg == 0x01 || reg == 0x03 || reg == 0xD0 || reg == 0xE6 || reg == 0xF0) {
                emit_report(r, sizeof(r)); return;
            }
            emit_nak(0xFF, 0x81, reg, 0x02);
            return;
        }
        /* Pipe table: 10 FF 83 B5 <pipe> 00 00 */
        if (sub == 0x83 && reg == 0xB5) {
            handle_reg_read_83_b5(p0);
            return;
        }
        /* Device activity counters: 10 FF 83 B3 00 00 00 */
        if (sub == 0x83 && reg == 0xB3) {
            uint8_t r[20];
            memset(r, 0, sizeof(r));
            r[0] = 0x11; r[1] = 0xFF; r[2] = 0x83; r[3] = 0xB3;
            for (int i = 0; i < RF_MAX_PIPES; i++) r[4 + i] = s_pipes[i].activity_cnt;
            emit_report(r, sizeof(r));
            return;
        }
        /* Pairing lock open/close/unpair: 10 FF 80 B2 <op> ... */
        if (sub == 0x80 && reg == 0xB2) {
            if (p0 == 0x01) {
                uint8_t secs = (len >= 7 && pkt[6]) ? pkt[6] : 30;
                rf_proto_open_pairing(secs, s_last_tick_ms);
            } else if (p0 == 0x02) {
                rf_proto_close_pairing();
            } else if (p0 == 0x03 && len >= 6) {
                uint8_t pipe = pkt[5];
                if (pipe >= 1 && pipe <= RF_MAX_PIPES) {
                    s_pipes[pipe - 1].active = false;
                    s_pipes[pipe - 1].equad_id = 0;
                    s_pipes[pipe - 1].linked = false;
                    if (s_bonds_cb) s_bonds_cb();
                    if (s_log) s_log("PROTO: UNPAIRED pipe %u\r\n", pipe);
                }
            }
            return;
        }
        /* Clear/bond mode toggle: 10 FF 80 D0 */
        if (sub == 0x80 && reg == 0xD0) {
            uint8_t r[7] = { 0x10, 0xFF, 0x80, 0xD0, p0, 0x00, 0x00 };
            emit_report(r, sizeof(r));
            return;
        }
        emit_nak(0xFF, sub, reg, 0x02);
        return;
    }

    /* Report 0x20: Power mode set (20 <mode> 00 ...) */
    if (rid == 0x20 && len >= 2) {
        s_power_mode = pkt[1];
        if (s_log) s_log("PROTO: POWER_MODE 0x%02X\r\n", s_power_mode);
        return;
    }

    /* Report 0x13: two data frames for one slot */
    if (rid == 0x13) {
        if (len < 2u + 2u * RF_DOWN_LEN) return;
        if (pkt[1] < 1 || pkt[1] > RF_MAX_PIPES) { emit_nak(pkt[1], 0x12, 0x00, 0x03); return; }
        queue_downlink(pkt[1], &pkt[2], RF_DOWN_LEN);
        queue_downlink(pkt[1], &pkt[2 + RF_DOWN_LEN], RF_DOWN_LEN);
        return;
    }

    /* Report 0x12: Hub Host-Mode Data Frame (30B) or 10B sync pulse */
    if (rid == 0x12) {
        if (len == 10 && pkt[2] == 0x00) {
            if (s_log) s_log("PROTO: ACTIVE_DONGLE SYNC PULSE slot=%u\r\n", pkt[1]);
            return;
        }
        if (len >= 5) {
            uint8_t slot = pkt[1];
            if (slot < 1 || slot > RF_MAX_PIPES) { emit_nak(slot, 0x12, 0x00, 0x03); return; }
            queue_downlink(slot, &pkt[2], (uint16_t)(len - 2u));
        }
    }
}

void rf_proto_on_radio_rx(uint8_t pipe_hw, uint8_t s1, const uint8_t *payload, uint8_t len) {
    if (pipe_hw >= RF_MAX_PIPES) return;
    if (s_pairing && (int)pipe_hw == s_pair_slot && len >= 3 && (payload[1] & 0x1Fu) == 0x1Fu) {
        if (s_log) s_log("PAIR on new pipe:\r\n");
        rf_proto_on_pairing_rx(s1, payload, len);
        return;
    }
    rf_pipe_t *p = &s_pipes[pipe_hw];
    p->activity_cnt++;

    if (!p->linked) {
        p->linked = true;
        uint8_t ev[7] = {
            0x10, (uint8_t)(pipe_hw + 1u), 0x41, 0x04, 0x87,
            (uint8_t)(p->equad_id & 0xFF), (uint8_t)(p->equad_id >> 8)
        };
        emit_report(ev, sizeof(ev));
    }

    /* Decode Harmony application frame (live capture layout: [00 D2] [slot] [hdr] [msg] [flags] [payload:25]) */
    if (len >= 6 && payload[0] == 0x00) {
        uint8_t r[30];
        memset(r, 0, sizeof(r));
        r[0] = 0x12;
        r[1] = (uint8_t)(pipe_hw + 1u);
        uint8_t src_off = (len >= 32) ? 3 : 2;
        uint8_t avail = (uint8_t)(len - src_off);
        if (avail > 28) avail = 28;
        memcpy(&r[2], &payload[src_off], avail);
        emit_report(r, sizeof(r));
        return;
    }

    /* Screenless Companion/Smart Control HID reports (forward as 0x20 report) */
    if (len >= 3 && (payload[0] == 0x01 || payload[0] == 0x03)) {
        uint8_t r[32];
        memset(r, 0, sizeof(r));
        r[0] = 0x20;
        r[1] = (uint8_t)(0x20 | (pipe_hw + 1u));
        uint8_t avail = (len > 30) ? 30 : len;
        memcpy(&r[2], payload, avail);
        emit_report(r, sizeof(r));
    }
}

/* The ring: s_b_base = first frame the remote has not confirmed, s_b_head = next to fill (both count
 * on; a frame's number on air is its count modulo 64). The main loop fills, the radio interrupt takes. */
#define BURST_RING 62u /* two windows: a full one is ready when a poll frees the one before; below 64, the numbers there are */
#define BURST_WINDOW 31u
#define BURST_LOST_MS 1000u
static uint8_t           s_burst[BURST_RING][RF_BURST_DATA];
static volatile uint32_t s_b_base, s_b_head;
static volatile uint8_t  s_b_pipe;
static uint32_t          s_b_list[BURST_WINDOW];
static volatile uint8_t  s_b_n;
static uint8_t           s_b_i;
static bool              s_b_mixed;
static uint32_t          s_b_seen_base, s_b_progress_ms;
static rf_burst_stats_t  s_b_st;
static uint8_t           s_b_session = 1;

void rf_burst_seed(uint8_t session) { s_b_session = session ? session : 1u; }

bool rf_burst_push(uint8_t slot, const uint8_t data[RF_BURST_DATA]) {
    uint32_t used = s_b_head - s_b_base;
    if (slot < 1 || slot > RF_MAX_PIPES) return true; /* nobody's: dropped */
    if (used >= BURST_RING || (used && s_b_pipe != slot - 1u)) return false;
    if (s_b_pipe != slot - 1u) rf_burst_seed((uint8_t)(s_b_session + 1u));
    s_b_pipe = (uint8_t)(slot - 1u);
    memcpy(s_burst[s_b_head % BURST_RING], data, RF_BURST_DATA);
    s_b_head++;
    return true;
}

bool rf_burst_offer(uint8_t pipe_idx, uint8_t out[32]) {
    if (s_b_head == s_b_base || pipe_idx != s_b_pipe) return false;
    memset(out, 0, 32);
    out[0] = 0x03;
    out[1] = 0x13;
    out[2] = RF_BURST_POLL;
    out[3] = (uint8_t)(s_b_base & 63u);
    out[4] = s_b_session;
    out[31] = equad_csum(out, 31);
    return true;
}

uint8_t rf_burst_on_poll(uint8_t pipe_idx, const uint8_t *poll, uint8_t len) {
    s_b_n = s_b_i = 0;
    if (len != RF_BURST_POLL_LEN || poll[0] != 0x00 || poll[1] != RF_BURST_POLL || pipe_idx != s_b_pipe) return 0;
    s_b_st.polls++;
    s_b_mixed = poll[8] & 1u;
    uint32_t left = s_b_head - s_b_base;
    uint32_t step = (poll[2] - s_b_base) & 63u;
    if (step > left) return 0; /* not of this ring */
    s_b_base += step;
    s_b_st.taken += step;
    left -= step;
    uint8_t room = poll[7];
    uint32_t map = poll[3] | (uint32_t)poll[4] << 8 | (uint32_t)poll[5] << 16 | (uint32_t)poll[6] << 24;
    for (uint8_t k = 0; k < BURST_WINDOW && k < left && s_b_n < room; k++) {
        if (k && (map >> (k - 1u) & 1u)) continue;
        s_b_list[s_b_n++] = s_b_base + k;
    }
    return s_b_n;
}

bool rf_burst_next(uint8_t out[RF_BURST_AIR]) {
    if (s_b_i >= s_b_n) return false;
    uint32_t c = s_b_list[s_b_i++];
    out[0] = (uint8_t)((c & 63u) | (s_b_i == s_b_n ? 0x80u : 0u));
    memcpy(&out[1], s_burst[c % BURST_RING], RF_BURST_DATA);
    if (s_b_mixed) {
        out[0] |= RF_BURST_MIXED;
        for (uint8_t i = 1, x = 0x5A; i < RF_BURST_AIR; i++, x = (uint8_t)(x * 109u + 89u)) out[i] ^= x;
    }
    s_b_st.sent++;
    return true;
}

void rf_burst_get_stats(rf_burst_stats_t *out) { *out = s_b_st; }

/* Keeps the radio interrupt out (the host tests have none) */
#ifdef __arm__
#define IRQ_OFF() __asm volatile("cpsid i" ::: "memory")
#define IRQ_ON()  __asm volatile("cpsie i" ::: "memory")
#else
#define IRQ_OFF() ((void)0)
#define IRQ_ON()  ((void)0)
#endif

/* A remote that takes nothing for a second is gone: its frames go, so that the host's writes end */
static void burst_tick(uint32_t now_ms) {
    IRQ_OFF(); /* a poll must not move s_b_base between its read and the reset of s_b_head */
    uint32_t base = s_b_base;
    if (base != s_b_seen_base || base == s_b_head) {
        s_b_seen_base = base;
        s_b_progress_ms = now_ms;
    } else if (now_ms - s_b_progress_ms > BURST_LOST_MS) {
        s_b_st.dropped += s_b_head - base;
        rf_burst_seed((uint8_t)(s_b_session + 1u));
        s_b_head = base;
        s_b_n = 0;
        s_b_progress_ms = now_ms; /* what comes next gets its own second */
    }
    IRQ_ON();
}

void rf_proto_tick(uint32_t now_ms) {
    s_last_tick_ms = now_ms;
    burst_tick(now_ms);
    if (s_pairing && s_pair_done_ms && (now_ms - s_pair_done_ms) >= 1500u) {
        pair_finish();
        return;
    }
    if (s_pairing && (int32_t)(now_ms - s_pairing_end_ms) >= 0) {
        if (s_log) s_log("PROTO: PAIRING TIMEOUT\r\n");
        rf_proto_close_pairing();
    }
}

/* Frames for several remotes at once */
static uint8_t           s_mcast_frames[RF_MCAST_RING][RF_BURST_AIR];
static uint8_t           s_mcast_ch[RF_MCAST_RING];
static volatile uint32_t s_mcast_head, s_mcast_tail;

bool rf_mcast_push(uint8_t channel, const uint8_t frame[RF_BURST_AIR]) {
    uint32_t i = s_mcast_head % RF_MCAST_RING;
    if (channel > RF_MCAST_CH_MAX) return true; /* dropped: false would make the host wait for ever */
    if (s_mcast_head - s_mcast_tail >= RF_MCAST_RING) return false;
    s_mcast_ch[i] = channel;
    memcpy(s_mcast_frames[i], frame, RF_BURST_AIR);
    s_mcast_head++;
    return true;
}

bool rf_mcast_next(uint8_t *channel, uint8_t out[RF_BURST_AIR]) {
    uint32_t i = s_mcast_tail % RF_MCAST_RING;
    if (s_mcast_head == s_mcast_tail) return false;
    *channel = s_mcast_ch[i];
    memcpy(out, s_mcast_frames[i], RF_BURST_AIR);
    s_mcast_tail++;
    return true;
}
