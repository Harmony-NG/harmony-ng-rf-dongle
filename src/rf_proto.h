#pragma once
#include <stdint.h>
#include <stdbool.h>

#define RF_MAX_PIPES 6
#include <stdbool.h>
bool rf_proto_take_addr_dirty(void);
bool rf_proto_queue_raw(unsigned char slot, const unsigned char *data, unsigned char len);
bool rf_proto_pop_pairing_ack_newpipe(unsigned char *out, unsigned char *out_len);
#define RF_ACKQ_DEPTH 32
#define RF_ACKQ_MAX_LEN 32

typedef struct {
    bool     active;
    uint8_t  prefix;          /* 1-byte ESB address prefix (83 B5 2n byte 5) */
    uint16_t equad_id;        /* 0x4021 Juniper, 0x401E Sprite, etc. */
    uint8_t  rf_addr[4];      /* 4-byte remote RF address (83 B5 3n bytes 5..8) */
    char     name[16];        /* Remote name (83 B5 4n) */
    uint8_t  activity_cnt;    /* 83 B3 counter */
    bool     linked;
    uint32_t last_rx_ms;
} rf_pipe_t;

typedef struct {
    uint8_t data[RF_ACKQ_MAX_LEN];
    uint8_t len;
} rf_frame_item_t;

/* Callback to push a CC2544 report (7/20/30/32 B) to host USB HID IN endpoint */
typedef void (*rf_host_tx_cb_t)(const uint8_t *report, uint16_t len);
typedef void (*rf_log_cb_t)(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
typedef void (*rf_pair_state_cb_t)(bool pairing_open);
typedef void (*rf_bonds_changed_cb_t)(void);

void rf_proto_init(rf_host_tx_cb_t tx_cb, rf_log_cb_t log_cb);
void rf_proto_set_callbacks(rf_pair_state_cb_t pair_cb, rf_bonds_changed_cb_t bonds_cb);
void rf_proto_open_pairing(uint8_t seconds, uint32_t now_ms);
void rf_proto_close_pairing(void);
void rf_proto_set_pair_mode(uint8_t mode);
uint8_t rf_proto_get_pair_mode(void);
void rf_proto_set_hub_addr(const uint8_t addr4[4]);
void rf_proto_get_hub_addr(uint8_t out4[4]);
void rf_proto_set_pipe(uint8_t idx, uint8_t prefix, uint16_t equad_id,
                       const uint8_t rf_addr[4], const char *name);
const rf_pipe_t *rf_proto_get_pipe(uint8_t idx);
uint8_t rf_proto_power_mode(void);
bool rf_proto_pairing_open(void);

/* Host -> Dongle (from USB HID OUT /dev/hidrawN write) */
void rf_proto_handle_host_report(const uint8_t *pkt, uint16_t len);

/* Radio -> Protocol (when an uplink frame arrives with CRC OK on pipe 0..5) */
void rf_proto_on_radio_rx(uint8_t pipe_hw, uint8_t s1, const uint8_t *payload, uint8_t len);

/* Radio -> Protocol (when a pairing frame arrives on 0xBB0ADCA575) */
void rf_proto_on_pairing_rx(uint8_t s1, const uint8_t *payload, uint8_t len);
bool rf_proto_pop_pairing_ack(uint8_t *out, uint8_t *out_len);
uint8_t rf_proto_build_rsp1(uint8_t out[22], uint8_t rand_id);

/* Radio pulls next queued downlink frame for ACK payload (returns true if one was popped) */
bool rf_proto_pop_ack_payload(uint8_t pipe_idx, uint8_t *out, uint8_t *out_len);
bool rf_proto_ack_payload_waits(uint8_t pipe_idx);
void rf_proto_on_ack_payload_sent(uint8_t pipe_idx, uint8_t count);

/* Periodic tick (link-lost timeouts, pairing window expiry) */
void rf_proto_tick(uint32_t now_ms);

/*
 * Bursts: large frames for one remote at a time, whose CC2544 has the burst loop (harmony-hub-control
 * tools/cc2544). The remote's ordinary poll gets the offer 03 13 4E <n> <session>; it then polls with
 * 00 4E <next> <map, 4 bytes> <room> <round>, and after the ACK up to <room> frames of 62 bytes follow without
 * an ACK: [number, 6 bits; bit 7: last of the burst] [61 bytes]. next is the first number the remote
 * misses, bit i of map says that next + 1 + i is there: what is missing goes out again. A remote whose
 * polls were interrupted goes on with what it has if the session is the same; another session (never 0)
 * says that the numbers mean other frames now.
 */
#define RF_BURST_DATA 61
#define RF_BURST_AIR  62
#define RF_BURST_POLL 0x4E
#define RF_BURST_POLL_LEN 9
/* Bit 6 of a frame's number: its 61 bytes are XORed with x = 0x5A, then x = 109 x + 89. The CC2544 loses
 * some contents nearly every time; sent this way in every second round they arrive. The remote undoes it. */
#define RF_BURST_MIXED 0x40
typedef struct { uint32_t polls, sent, taken, dropped; } rf_burst_stats_t;
void    rf_burst_seed(uint8_t session);                                 /* at the start: a random number */
bool    rf_burst_push(uint8_t slot, const uint8_t data[RF_BURST_DATA]); /* false: full, or another slot's turn */
bool    rf_burst_offer(uint8_t pipe_idx, uint8_t out[32]);              /* radio interrupt: something waits */
uint8_t rf_burst_on_poll(uint8_t pipe_idx, const uint8_t *poll, uint8_t len); /* frames that follow now */
bool    rf_burst_next(uint8_t out[RF_BURST_AIR]);                       /* the next of them */
void    rf_burst_get_stats(rf_burst_stats_t *out);

/*
 * Video for several remotes at once: frames of 62 bytes, each sent once and without an ACK, on the channel that
 * the host names and to the address prefix that no remote gets. The remotes listen there (harmony-ng, rf_mcast.h).
 */
#define RF_MCAST_PREFIX 0xFEu
#define RF_MCAST_RING   16u
#define RF_MCAST_CH_MAX 100u /* the radio's highest, 2500 MHz */
bool    rf_mcast_push(uint8_t channel, const uint8_t frame[RF_BURST_AIR]); /* false: full; a bad channel is dropped */
bool    rf_mcast_next(uint8_t *channel, uint8_t out[RF_BURST_AIR]);
