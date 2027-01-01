/* src/rf_proto.c on the host: the pairing exchange as the Hub's CC2544 answers it (RSP1, RSP2
 * with one nonce per pairing, RSP3, then "pairing done" and link up), the remote's serial from
 * request 2 kept as the pipe's RF address (what hub_rf shows), the pipe table reads (an empty
 * pipe reads as zeros), unpair, an unfinished pairing freeing its slot, and the Hub's data
 * frames packed for the air with their checksum.
 *
 *   sh tests/run.sh */
#include "rf_proto.h"

#include <stdarg.h>
#include <stdio.h>
#include <assert.h>
#include <string.h>

volatile uint32_t g_pair_rx_dt_us;
volatile uint8_t g_pair_rx_freq;

static int failed;
#define CHECK(c, what) do { if (c) printf("  PASS %s\n", what); else { printf("  FAIL %s (line %d)\n", what, __LINE__); failed++; } } while (0)

/* the reports sent to the Hub */
static uint8_t s_rep[40][32];
static uint16_t s_rep_len[40];
static int s_nrep;
static void tx(const uint8_t *r, uint16_t len) {
    if (s_nrep < 32) {
        memcpy(s_rep[s_nrep], r, len > 32 ? 32 : len);
        s_rep_len[s_nrep++] = len;
    }
}
static void quiet_log(const char *fmt, ...) { (void)fmt; }
static int s_bonds;
static void bonds(void) { s_bonds++; }

static uint8_t sum(const uint8_t *b, int n) {
    uint8_t s = 0;
    for (int i = 0; i < n; i++) s = (uint8_t)(s + b[i]);
    return s;
}

/* a pairing request as the remote sends it, step 1..3 */
static void request(uint8_t step, uint8_t out[22], uint8_t rnd) {
    memset(out, 0, 22);
    out[0] = rnd;
    out[1] = 0x5F;
    out[2] = step;
    if (step == 1) {
        out[8] = 0x77; out[9] = 0x40; out[10] = 0x21; /* Juniper */
        out[13] = 0x12; out[14] = 0xFF;
    } else if (step == 2) {
        out[3] = 0xA1; out[4] = 0xA2; out[5] = 0xA3; out[6] = 0xA4; /* the remote's nonce */
        out[7] = 0x7E; out[8] = 0xA8; out[9] = 0x5F; out[10] = 0x00; /* its serial */
        out[11] = 0xB1; out[12] = 0xB2; out[13] = 0xB3; out[14] = 0xB4;
        out[15] = 0xC5;
    } else {
        out[4] = 5;
        memcpy(&out[5], "Elite", 5);
    }
    out[21] = (uint8_t)(0u - sum(out, 21));
}

static void host(const uint8_t *pkt, uint16_t len) { rf_proto_handle_host_report(pkt, len); }

static const uint8_t *read_pipe(uint8_t pipe) {
    s_nrep = 0;
    uint8_t q[7] = { 0x10, 0xFF, 0x83, 0xB5, pipe, 0, 0 };
    host(q, 7);
    return s_nrep == 1 ? s_rep[0] : NULL;
}

static bool zeros(const uint8_t *b, int from, int to) {
    for (int i = from; i < to; i++) if (b[i]) return false;
    return true;
}

/* Bursts: what a remote misses comes again, what it has does not, and the ring holds */
static void test_burst(void) {
    uint8_t d[RF_BURST_DATA] = { 0 }, air[RF_BURST_AIR], offer[32];
    assert(!rf_burst_offer(1, offer));
    unsigned pushed = 0;
    for (; rf_burst_push(2, d); pushed++) d[0] = (uint8_t)(pushed + 1u);
    assert(pushed == 62 && !rf_burst_push(3, d));
    assert(!rf_burst_offer(0, offer) && rf_burst_offer(1, offer));
    assert(offer[0] == 0x03 && offer[1] == 0x13 && offer[2] == RF_BURST_POLL && offer[3] == 0);
    uint8_t session = offer[4];
    assert(session);
    uint8_t poll[9] = { 0x00, RF_BURST_POLL, 0, 0, 0, 0, 0, 4, 2 };
    assert(rf_burst_on_poll(0, poll, 9) == 0 && rf_burst_on_poll(1, poll, 7) == 0);
    assert(rf_burst_on_poll(1, poll, 9) == 4);
    for (unsigned i = 0; i < 4; i++) assert(rf_burst_next(air) && air[0] == (i | (i == 3 ? 0x80 : 0)) && air[1] == i);
    assert(!rf_burst_next(air));
    /* 0 and 2 arrived: 1 first, then 3 on. An odd round: mixed */
    poll[2] = 1; poll[3] = 0x01; poll[8] = 3;
    assert(rf_burst_on_poll(1, poll, 9) == 4);
    static const uint8_t want[4] = { 1, 3, 4, 5 };
    for (unsigned i = 0; i < 4; i++) {
        assert(rf_burst_next(air) && (air[0] & 0x7F) == (want[i] | RF_BURST_MIXED));
        assert((air[1] ^ 0x5A) == want[i] && (air[2] ^ 0xAB) == d[1] && (air[3] ^ 0x28) == d[2]);
    }
    /* the end of the map */
    poll[3] = 0xFF; poll[4] = 0xFF; poll[5] = 0xFF; poll[6] = 0x1F; poll[7] = 33;
    assert(rf_burst_on_poll(1, poll, 9) == 2);
    poll[3] = poll[4] = poll[5] = poll[6] = 0;
    assert(rf_burst_on_poll(1, poll, 9) == 31);
    /* to the end, over the wrap of the number */
    for (unsigned next = 6, total = 62; next <= 200; ) {
        while (total < 200 && rf_burst_push(2, d)) d[0] = (uint8_t)(++total);
        poll[2] = next & 63; poll[3] = 0;
        unsigned n = rf_burst_on_poll(1, poll, 9);
        if (!n) { assert(next >= 200 || total == 200); break; }
        while (rf_burst_next(air)) { assert((air[0] & 63) == (next & 63)); next++; }
    }
    poll[2] = 200 & 63;
    rf_burst_on_poll(1, poll, 9);
    assert(!rf_burst_offer(1, offer));
    /* a remote that is gone: dropped after a second, so that the host does not wait for ever */
    rf_proto_tick(1);
    assert(rf_burst_push(1, d));
    rf_proto_tick(2);
    rf_proto_tick(1500);
    assert(!rf_burst_offer(0, offer) && rf_burst_push(3, d));
    /* the same numbers, other frames: another session */
    assert(rf_burst_offer(2, offer) && offer[4] && offer[4] != session);
    /* frames that come straight after a drop get their own second */
    rf_proto_tick(1501);
    assert(rf_burst_offer(2, offer));
    rf_proto_tick(2501);
    assert(!rf_burst_offer(2, offer));
}

int main(void) {
    test_burst();
    rf_proto_init(tx, quiet_log);
    rf_proto_set_callbacks(NULL, bonds);
    const uint8_t hub[4] = { 0x83, 0x2C, 0x19, 0x55 };
    rf_proto_set_hub_addr(hub);
    rf_proto_tick(1000);

    /* the dongle as the Hub's CC2544 */
    s_nrep = 0;
    host((const uint8_t[]){ 0x10, 0xFF, 0x81, 0xF1, 0x01, 0, 0 }, 7);
    CHECK(s_nrep == 1 && s_rep[0][5] == 0x27, "it says CC2544 firmware v39");
    const uint8_t *r = read_pipe(0x03);
    CHECK(r && r[0] == 0x11 && memcmp(&r[5], hub, 4) == 0, "the Hub address reads back");

    /* an empty pipe reads as zeros: hub_rf frees the slot */
    r = read_pipe(0x20);
    CHECK(r && r[4] == 0x20 && zeros(r, 5, 20), "an empty pipe's entry is zeros");
    r = read_pipe(0x30);
    CHECK(r && zeros(r, 5, 20), "an empty pipe's address is zeros");
    r = read_pipe(0x40);
    CHECK(r && zeros(r, 5, 20), "an empty pipe's name is zeros");
    r = read_pipe(0x77);
    CHECK(r && r[2] == 0x8F, "an unknown register: NAK");

    /* pairing */
    s_nrep = 0;
    host((const uint8_t[]){ 0x10, 0xFF, 0x80, 0xB2, 0x01, 0x00, 20 }, 7);
    CHECK(rf_proto_pairing_open() && s_nrep == 1 && s_rep[0][2] == 0x4A && s_rep[0][3] == 0x01, "pairing opens and says so");

    uint8_t req[22], ack[32], n = 0;
    request(1, req, 0x5A);
    rf_proto_on_pairing_rx(0, req, 22);
    CHECK(rf_proto_pop_pairing_ack(ack, &n) && n == 22, "request 1 gets RSP1");
    CHECK(ack[0] == 0x5A && ack[1] == 0x1F && ack[2] == 0x01 && memcmp(&ack[3], hub, 4) == 0 && ack[9] == 0x88 &&
              ack[10] == 0x0B && ack[14] == (0xFF & 0x2F) && sum(ack, 22) == 0,
          "RSP1: the Hub address, its PID, the remote's bytes, the checksum");
    uint8_t prefix = ack[7];
    const rf_pipe_t *p = rf_proto_get_pipe(0);
    CHECK(p->active && !p->linked && p->prefix == prefix && p->equad_id == 0x4021 && strcmp(p->name, "Juniper") == 0,
          "slot 1 is taken for the pairing with a new prefix");
    CHECK(prefix != 0x00 && prefix != 0xFF && prefix != 0x55 && prefix != 0xAA, "the prefix is a usable address byte");
    CHECK(!rf_proto_pop_pairing_ack_newpipe(ack, &n), "RSP1 is never answered on the new pipe");

    request(2, req, 0x5B);
    rf_proto_on_radio_rx(0, 0, req, 22); /* the remote moved to its new pipe */
    CHECK(rf_proto_pop_pairing_ack_newpipe(ack, &n) && n == 22, "request 2 on the new pipe gets RSP2");
    uint8_t nonce[4];
    memcpy(nonce, &ack[3], 4);
    CHECK(ack[1] == 0x1F && ack[2] == 0x02 && memcmp(&ack[7], &req[7], 8) == 0 && ack[15] == 0xC5 && sum(ack, 22) == 0,
          "RSP2: the remote's serial and bytes back, the checksum");
    CHECK(!rf_proto_pop_pairing_ack_newpipe(ack, &n), "one ACK only: the next frame is not answered again");
    CHECK(memcmp(p->rf_addr, &req[7], 4) == 0, "the remote's serial is the pipe's RF address");
    rf_proto_on_pairing_rx(0, req, 22);
    CHECK(rf_proto_pop_pairing_ack(ack, &n) && memcmp(&ack[3], nonce, 4) == 0, "a resent request 2 gets the same nonce");

    request(3, req, 0x5C);
    rf_proto_on_radio_rx(0, 0, req, 22);
    CHECK(rf_proto_pop_pairing_ack_newpipe(ack, &n) && n == 10 && ack[1] == 0x0F && ack[2] == 0x06 && ack[3] == 0x02 &&
              ack[4] == 0x03 && sum(ack, 10) == 0, "request 3 gets RSP3, pairing complete");
    CHECK(strcmp(p->name, "Elite") == 0, "the remote's name is kept");
    s_nrep = 0;
    rf_proto_tick(2000);
    CHECK(rf_proto_pairing_open() && s_nrep == 0, "the window stays open while RSP3 goes out");
    rf_proto_tick(2600);
    CHECK(!rf_proto_pairing_open() && p->linked && s_bonds == 1, "1.5 s later: bonded and closed");
    CHECK(s_nrep == 3 && s_rep[0][1] == 1 && s_rep[0][2] == 0x4A && s_rep[0][3] == 0x00 && s_rep[1][2] == 0x41 &&
              s_rep[1][5] == 0x21 && s_rep[1][6] == 0x40 && s_rep[2][1] == 0xFF && s_rep[2][2] == 0x4A,
          "the reports: pairing done on slot 1, link up with the Juniper id, pairing closed");

    /* the pipe table as hub_rf reads it */
    r = read_pipe(0x20);
    CHECK(r && r[5] == prefix && r[7] == 0x40 && r[8] == 0x21, "the pipe entry: prefix and id");
    r = read_pipe(0x30);
    CHECK(r && r[5] == 0x7E && r[6] == 0xA8 && r[7] == 0x5F && r[8] == 0x00, "the RF address is the remote's serial");
    r = read_pipe(0x40);
    CHECK(r && r[5] == 5 && memcmp(&r[6], "Elite", 5) == 0, "the name");

    /* the Hub's data frame for slot 1, packed for the air */
    uint8_t frame[30] = { 0x12, 0x01, 0x51, 0x13, 0x00, 'S', 't' };
    host(frame, 30);
    CHECK(rf_proto_pop_ack_payload(0, ack, &n) && n == 32 && ack[0] == 0x01 && ack[1] == 0x13 && ack[2] == 0x48 &&
              ack[3] == 0x51 && ack[4] == 0x13 && ack[6] == 'S' && sum(ack, 32) == 0,
          "a data frame goes out as air type 0x13 with its checksum");
    CHECK(!rf_proto_pop_ack_payload(0, ack, &n), "and only once");
    s_nrep = 0;
    frame[1] = 9;
    host(frame, 30);
    CHECK(s_nrep == 1 && s_rep[0][2] == 0x8F, "a frame for a slot that does not exist: NAK");
    frame[1] = 1;
    int queued = 0;
    s_nrep = 0;
    for (int i = 0; i < RF_ACKQ_DEPTH + 2; i++) host(frame, 30);
    while (rf_proto_pop_ack_payload(0, ack, &n)) queued++;
    CHECK(queued == RF_ACKQ_DEPTH - 1 && s_nrep == 3, "a full queue: the rest gets a NAK");

    /* report 0x13: two data frames in one report, on air as two 0x12 ones */
    uint8_t two[64] = { 0x13, 0x01, 0x61, 0x02, 0x03, 'a', [29] = 'b', [30] = 0x72, 0x04, 0x05, 'c', [57] = 'd' };
    uint8_t one[30] = { 0x12, 0x01 }, want[2][32], got[32];
    for (int i = 0; i < 2; i++) {
        memcpy(&one[2], &two[2 + 28 * i], 28);
        host(one, 30);
        CHECK(rf_proto_pop_ack_payload(0, want[i], &n) && n == 32, "one frame by itself");
    }
    host(two, 64);
    CHECK(rf_proto_pop_ack_payload(0, got, &n) && n == 32 && !memcmp(got, want[0], 32), "first frame of a pair");
    CHECK(rf_proto_pop_ack_payload(0, got, &n) && n == 32 && !memcmp(got, want[1], 32), "second frame of a pair");
    s_nrep = 0;
    host(two, 57);
    CHECK(!rf_proto_pop_ack_payload(0, got, &n), "a cut pair is ignored");
    two[1] = 7;
    host(two, 64);
    CHECK(s_nrep == 1 && s_rep[0][2] == 0x8F, "a pair for no slot gets a NAK");
    s_nrep = 0;
    rf_proto_on_ack_payload_sent(0, 3);
    CHECK(s_nrep == 1 && s_rep[0][2] == 0x42 && s_rep[0][3] == 0 && s_rep[0][4] == 3, "one report for three sent frames");

    /* an uplink frame from the remote */
    uint8_t up[32] = { 0x00, 0xD2, 0x01, 0x51, 0x05, 0x00, 'k' };
    s_nrep = 0;
    rf_proto_on_radio_rx(0, 0, up, 32);
    CHECK(s_nrep == 1 && s_rep[0][0] == 0x12 && s_rep[0][1] == 1 && s_rep[0][2] == 0x51 && s_rep[0][5] == 'k',
          "an uplink frame reaches the Hub as report 0x12");

    /* unpair */
    s_nrep = 0;
    host((const uint8_t[]){ 0x10, 0xFF, 0x80, 0xB2, 0x03, 0x01, 0x00 }, 7);
    CHECK(!p->active && s_bonds == 2, "unpair frees slot 1");
    r = read_pipe(0x30);
    CHECK(r && zeros(r, 5, 20), "it reads as zeros again");

    /* a pairing that stops after step 1 frees its slot */
    rf_proto_open_pairing(5, 3000);
    request(1, req, 0x60);
    rf_proto_on_pairing_rx(0, req, 22);
    CHECK(rf_proto_get_pipe(0)->active, "step 1 takes a slot");
    rf_proto_tick(8100);
    CHECK(!rf_proto_pairing_open() && !rf_proto_get_pipe(0)->active, "the window ends: the slot is free again");

    /* a request with a bad type or too short is ignored */
    rf_proto_open_pairing(5, 9000);
    req[1] = 0x40;
    rf_proto_on_pairing_rx(0, req, 22);
    CHECK(!rf_proto_pop_pairing_ack(ack, &n), "not a pairing request: no answer");
    request(1, req, 0x61);
    rf_proto_on_pairing_rx(0, req, 10);
    CHECK(!rf_proto_pop_pairing_ack(ack, &n), "a cut request 1: no answer");
    rf_proto_close_pairing();

    /* frames for several remotes: in order, refused when full */
    uint8_t mf[RF_BURST_AIR], mout[RF_BURST_AIR], mch = 0;
    CHECK(!rf_mcast_next(&mch, mout), "no multicast frame at the start");
    unsigned taken = 0;
    for (unsigned i = 0; i < 3 * RF_MCAST_RING; i++) { /* round the ring's end */
        memset(mf, (int)i, sizeof(mf));
        CHECK(rf_mcast_push((uint8_t)(5 + i), mf), "room for a multicast frame");
        if (i < RF_MCAST_RING - 1) continue;
        if (i == RF_MCAST_RING - 1) CHECK(!rf_mcast_push(65, mf), "no room when full");
        memset(mf, (int)taken, sizeof(mf));
        CHECK(rf_mcast_next(&mch, mout) && mch == 5 + taken && !memcmp(mout, mf, sizeof(mf)), "multicast frames in order");
        taken++;
    }
    for (; taken < 3 * RF_MCAST_RING; taken++) {
        memset(mf, (int)taken, sizeof(mf));
        CHECK(rf_mcast_next(&mch, mout) && mch == 5 + taken && !memcmp(mout, mf, sizeof(mf)), "the rest in order");
    }
    CHECK(!rf_mcast_next(&mch, mout), "no multicast frame at the end");
    CHECK(rf_mcast_push(RF_MCAST_CH_MAX + 1, mf) && !rf_mcast_next(&mch, mout), "a bad channel: taken and dropped");
    CHECK(rf_mcast_push(RF_MCAST_CH_MAX, mf) && rf_mcast_next(&mch, mout) && mch == RF_MCAST_CH_MAX, "the highest channel");

    /* does a frame wait for a remote */
    while (rf_proto_pop_ack_payload(1, ack, &n)) {}
    CHECK(!rf_proto_ack_payload_waits(1), "no frame waits");
    CHECK(rf_proto_queue_raw(2, (const uint8_t[]){ 0x42 }, 1) && rf_proto_ack_payload_waits(1), "a frame waits");
    CHECK(!rf_proto_ack_payload_waits(2), "not for another remote");
    CHECK(rf_proto_pop_ack_payload(1, ack, &n) && !rf_proto_ack_payload_waits(1), "taken: none waits");
    CHECK(!rf_proto_ack_payload_waits(RF_MAX_PIPES) && !rf_proto_ack_payload_waits(0xFF), "no such pipe: none waits");

    if (failed) {
        printf("[-] rf_proto: %d check(s) failed\n", failed);
        return 1;
    }
    printf("[+] rf_proto: all passed\n");
    return 0;
}
