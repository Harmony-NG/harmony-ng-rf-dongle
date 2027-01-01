#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t rx_total;
    uint32_t rx_crc_ok;
    uint32_t rx_crc_err;
    uint32_t tx_ack_ok;
    uint32_t tx_stuck; /* transmissions that never ended */
    uint32_t addr_hits;
    uint8_t  freq;
    bool     hopping;
    uint8_t  endian;
    uint8_t  skipaddr;
    uint8_t  bswapped;
    uint8_t  addr_rbit;
    uint8_t  ru_fast;
    uint8_t  plen16;
    uint8_t  tx_delay_us;
    uint8_t  passive;
    uint8_t  pairing_open;
    uint8_t  hwack;       /* ACK started by the DISABLED->TXEN short, TIFS after the frame */
    uint16_t tifs_us;
    uint32_t base0;
} esb_stats_t;

void esb_prx_init(void);
void esb_prx_configure_addrs(uint32_t base0, const uint8_t prefixes[6]);
void esb_prx_set_pairing(bool open);
void esb_prx_set_freq(uint8_t freq, bool hopping);
void esb_prx_set_endian(uint8_t endian);
void esb_prx_toggle_bswap(void);
void esb_prx_toggle_rbit(void);
void esb_prx_toggle_ru(void);
void esb_prx_toggle_plen(void);
void esb_prx_set_tx_delay(uint8_t us);
void esb_prx_toggle_hwack(void);
void esb_prx_toggle_sniff_log(void);
void esb_prx_set_ack_pid_add(uint8_t n);
void esb_prx_set_tifs(uint16_t us);
void esb_prx_set_prefix(uint8_t idx, uint8_t prefix);
void esb_prx_toggle_passive(void);
void esb_prx_tx_pairing_standalone(const uint8_t *pay, uint8_t len, uint8_t s1);
void esb_prx_toggle_skipaddr(void);
uint8_t esb_prx_get_last_rx(uint8_t *out, uint8_t max_len, uint8_t *pipe_out, uint8_t *crc_out, uint8_t *freq_out);
/* host_idle: no report is waiting for USB */
void esb_prx_poll(uint32_t now_ms, bool host_idle);
void esb_prx_get_stats(esb_stats_t *out);
void esb_prx_set_burst_gaps(uint16_t first_us, uint16_t gap_us);
void esb_prx_send_mcast(void); /* one waiting frame of rf_mcast_push() */
