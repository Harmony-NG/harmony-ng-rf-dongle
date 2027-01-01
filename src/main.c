#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>

#include "bsp/board_api.h"
#include "tusb.h"
#include "nrf52840.h"
#include "nrf52840_bitfields.h"
#include "rf_proto.h"
#include "esb_prx.h"
#include "bond_store.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

/* USB HID IN TX ring (for reports emitted from rf_proto while HID IN is busy) */
#define HID_TXQ_DEPTH 16
static struct { uint8_t data[32]; uint16_t len; } s_hidq[HID_TXQ_DEPTH];
static uint8_t s_hidq_h = 0, s_hidq_t = 0;

__attribute__((format(printf, 1, 2)))
void cdc_log(const char *fmt, ...) {
    if (!tud_cdc_connected()) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
        tud_cdc_write(buf, (uint32_t)n);
        tud_cdc_write_flush();
    }
}

static void hid_queue_tx(const uint8_t *report, uint16_t len) {
    if (len == 0 || len > 32) return;
    uint8_t next = (uint8_t)((s_hidq_h + 1u) % HID_TXQ_DEPTH);
    if (next == s_hidq_t) return;
    memcpy(s_hidq[s_hidq_h].data, report, len);
    s_hidq[s_hidq_h].len = len;
    s_hidq_h = next;
}

static void hid_flush_tx(void) {
    if (s_hidq_h == s_hidq_t || !tud_hid_ready()) return;
    uint8_t rid = s_hidq[s_hidq_t].data[0];
    uint16_t body_len = (uint16_t)(s_hidq[s_hidq_t].len - 1u);
    if (tud_hid_report(rid, &s_hidq[s_hidq_t].data[1], (uint8_t)body_len)) {
        s_hidq_t = (uint8_t)((s_hidq_t + 1u) % HID_TXQ_DEPTH);
    }
}

/* TinyUSB HID callbacks */
uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen) {
    (void)instance; (void)report_id; (void)report_type; (void)buffer; (void)reqlen;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize) {
    (void)instance; (void)report_type;
    uint8_t pkt[64];
    if (report_id != 0) {
        pkt[0] = report_id;
        uint16_t n = (bufsize > sizeof(pkt) - 1u) ? (uint16_t)(sizeof(pkt) - 1u) : bufsize;
        memcpy(&pkt[1], buffer, n);
        rf_proto_handle_host_report(pkt, (uint16_t)(n + 1u));
    } else if (bufsize > 0) {
        rf_proto_handle_host_report(buffer, bufsize);
    }
}

static void sync_radio_addrs_from_proto(void) {
    uint8_t hub4[4];
    rf_proto_get_hub_addr(hub4);
    /* nRF52840 shifts BASE0[7:0] first on air -> hub4[0] in LSB, hub4[3] in MSB */
    uint32_t base0 = ((uint32_t)hub4[0] << 0)  | ((uint32_t)hub4[1] << 8) |
                     ((uint32_t)hub4[2] << 16) | ((uint32_t)hub4[3] << 24);
    uint8_t prefixes[6] = {0};
    for (uint8_t i = 0; i < RF_MAX_PIPES; i++) {
        const rf_pipe_t *p = rf_proto_get_pipe(i);
        if (p && p->active) prefixes[i] = p->prefix;
    }
    esb_prx_configure_addrs(base0, prefixes);
}

static void save_bonds_cb(void) {
    bond_store_t bs;
    memset(&bs, 0, sizeof(bs));
    rf_proto_get_hub_addr(bs.hub_addr);
    for (uint8_t i = 0; i < RF_MAX_PIPES; i++) {
        const rf_pipe_t *p = rf_proto_get_pipe(i);
        if (p && p->active) {
            bs.pipes[i].active = 1;
            bs.pipes[i].prefix = p->prefix;
            bs.pipes[i].equad_id = p->equad_id;
            memcpy(bs.pipes[i].rf_addr, p->rf_addr, 4);
            memcpy(bs.pipes[i].name, p->name, sizeof(bs.pipes[i].name));
        }
    }
    bool ok = bond_store_save(&bs);
    cdc_log("BONDS: saved=%u\r\n", ok ? 1u : 0u);
    sync_radio_addrs_from_proto();
}

static void load_default_identity(void) {
    bond_store_t bs;
    bool loaded = bond_store_load(&bs);
    if (loaded) {
        rf_proto_set_hub_addr(bs.hub_addr);
        for (uint8_t i = 0; i < RF_MAX_PIPES; i++) {
            if (bs.pipes[i].active) {
                rf_proto_set_pipe(i, bs.pipes[i].prefix, bs.pipes[i].equad_id,
                                  bs.pipes[i].rf_addr, bs.pipes[i].name);
            }
        }
    } else {
        /* Blank dongle: its own Hub address (derived from the chip's FICR id), no paired remotes */
        rf_proto_set_hub_addr(bs.hub_addr);
    }
    sync_radio_addrs_from_proto();
}

#ifdef DONGLE_DEBUG
static bool g_sw_on;
static uint8_t g_sw_len, g_sw_pos, g_sw_type;
static uint16_t g_sw_next;
static void sweep_pump(void) {
    if (!g_sw_on) return;
    uint8_t b[32] = {0};
    b[0] = 0x01; b[1] = g_sw_type; b[2] = 0x48; b[3] = 0x5B; b[4] = 0x0A;
    b[g_sw_pos] = (uint8_t)g_sw_next;
    if (g_sw_pos != 5) b[5] = (uint8_t)g_sw_next; /* marker */
    uint8_t sum = 0;
    for (uint8_t i = 0; i + 1u < g_sw_len; i++) sum = (uint8_t)(sum + b[i]);
    b[g_sw_len - 1u] = (uint8_t)(0u - sum);
    if (!rf_proto_queue_raw(1, b, g_sw_len)) return; /* queue full: retry later */
    if (++g_sw_next > 255u) { g_sw_on = false; cdc_log("sweep done\r\n"); }
}
#endif

/* P0.19 is wired to the reset pin on the PCA10059: the bootloader stays in DFU after a pin reset, as
 * after its button (it does not look at GPREGRET) */
static void pin_reset(void) {
    NRF_P0->OUTCLR = 1u << 19;
    NRF_P0->DIRSET = 1u << 19;
}

#ifdef DONGLE_DEBUG
static uint8_t s_gen_slot;
static uint32_t s_gen_n, s_gen_i;
#endif

static void handle_cmd(char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (!*line) return;
    switch (line[0]) {
    case 's': {
        esb_stats_t st;
        esb_prx_get_stats(&st);
        cdc_log("STATUS ch=%u hop=%u end=%u bsw=%u rbt=%u ska=%u ru=%u pl=%u dly=%u pas=%u pm=0x%02X pair=%u addr=%lu rx=%lu ok=%lu err=%lu acktx=%lu\r\n",
                st.freq, st.hopping ? 1 : 0, st.endian, st.bswapped, st.addr_rbit, st.skipaddr, st.ru_fast, st.plen16 ? 16 : 8, st.tx_delay_us, st.passive, rf_proto_power_mode(),
                rf_proto_pairing_open() ? 1 : 0,
                (unsigned long)st.addr_hits, (unsigned long)st.rx_total,
                (unsigned long)st.rx_crc_ok, (unsigned long)st.rx_crc_err,
                (unsigned long)st.tx_ack_ok);
        break;
    }
    case 'c': {
        int ch = atoi(line + 1);
        if (ch >= 0 && ch <= 100) { esb_prx_set_freq((uint8_t)ch, false); cdc_log("ch=%d hop=0\r\n", ch); }
        break;
    }
    case 'h': {
        esb_stats_t st; esb_prx_get_stats(&st);
        esb_prx_set_freq(st.freq, !st.hopping);
        cdc_log("hop=%u\r\n", !st.hopping ? 1 : 0);
        break;
    }
    case 'p': {
        uint8_t raw[40], pipe = 0, crc = 0, freq = 0;
        uint8_t n = esb_prx_get_last_rx(raw, sizeof(raw), &pipe, &crc, &freq);
        cdc_log("LAST pipe=%u crc=%u ch=%u len=%u:", pipe, crc, freq, n);
        for (uint8_t i = 0; i < n; i++) cdc_log(" %02X", raw[i]);
        cdc_log("\r\n");
        break;
    }
    case 'l':
        for (uint8_t i = 0; i < RF_MAX_PIPES; i++) {
            const rf_pipe_t *p = rf_proto_get_pipe(i);
            if (p && p->active) {
                cdc_log("PIPE %u: prefix=0x%02X equad=0x%04X name='%s' cnt=%u linked=%u\r\n",
                        i, p->prefix, p->equad_id, p->name, p->activity_cnt, p->linked ? 1 : 0);
            }
        }
        break;
    case 'u':
        cdc_log("BOOT: bl_addr=0x%08lX mbr_param=0x%08lX gpregret=0x%08lX gpregret2=0x%08lX\r\n",
                (unsigned long)NRF_UICR->NRFFW[0],
                (unsigned long)NRF_UICR->NRFFW[1],
                (unsigned long)NRF_POWER->GPREGRET,
                (unsigned long)NRF_POWER->GPREGRET2);
        break;
    case 'f': {
        cdc_log("Rebooting to DFU...\r\n");
        { uint32_t t0 = tusb_time_millis_api(); while (tusb_time_millis_api() - t0 < 120u) tud_task(); }
        pin_reset();
        break;
    }
    case 'B': {
        /* B: burst counters; B<first us> <gap us>: pauses before the frames of a burst */
        char *mid, *end;
        unsigned long first = strtoul(line + 1, &mid, 10), gap = strtoul(mid, &end, 10);
        if (mid != line + 1 && end != mid) esb_prx_set_burst_gaps((uint16_t)first, (uint16_t)gap); /* both given */
        rf_burst_stats_t b;
        rf_burst_get_stats(&b);
        esb_stats_t st;
        esb_prx_get_stats(&st);
        cdc_log("BURST stuck=%lu polls=%lu sent=%lu taken=%lu dropped=%lu ms=%lu\r\n", (unsigned long)st.tx_stuck, (unsigned long)b.polls,
                (unsigned long)b.sent, (unsigned long)b.taken, (unsigned long)b.dropped,
                (unsigned long)tusb_time_millis_api());
        break;
    }
    case 'F': {
        /* Software DFU entry for a bootloader without GPREGRET entry: make the application
         * invalid (zero its initial stack pointer at 0x1000; the bootloader's CRC check then
         * fails and it stays in DFU). Without a CRC check the app faults at once; the button
         * still enters DFU either way. */
        cdc_log("Invalidating app and resetting into the bootloader...\r\n");
        { uint32_t t0 = tusb_time_millis_api(); while (tusb_time_millis_api() - t0 < 120u) tud_task(); }
        __disable_irq();
        NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Wen << NVMC_CONFIG_WEN_Pos);
        while ((NRF_NVMC->READY & NVMC_READY_READY_Msk) == 0) {}
        *(volatile uint32_t *)0x00001000u = 0u;
        while ((NRF_NVMC->READY & NVMC_READY_READY_Msk) == 0) {}
        NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos);
        NVIC_SystemReset();
        break;
    }
    case 'n':
        esb_prx_toggle_sniff_log();
        cdc_log("sniff log toggled\r\n");
        break;
#ifdef DONGLE_DEBUG
    /* Bring-up and protocol research commands: radio parameters, raw payloads, sweeps */
    case 'e': {
        uint8_t en = (atoi(line + 1) != 0) ? 1 : 0;
        esb_prx_set_endian(en);
        cdc_log("endian=%u\r\n", en);
        break;
    }
    case 'b': {
        esb_prx_toggle_bswap();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("bswapped=%u\r\n", st.bswapped);
        break;
    }
    case 'r': {
        esb_prx_toggle_rbit();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("addr_rbit=%u\r\n", st.addr_rbit);
        break;
    }
    case 't': {
        esb_prx_toggle_ru();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("ru_fast=%u (%s)\r\n", st.ru_fast, st.ru_fast ? "40us" : "130us");
        break;
    }
    case 'w': {
        esb_prx_toggle_plen();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("plen=%u\r\n", st.plen16 ? 16 : 8);
        break;
    }
    case 'd': {
        int us = atoi(line + 1);
        if (us < 0) us = 0;
        if (us > 250) us = 250;
        esb_prx_set_tx_delay((uint8_t)us);
        cdc_log("tx_delay_us=%d\r\n", us);
        break;
    }
    case 'k': {
        esb_prx_toggle_skipaddr();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("skipaddr=%u\r\n", st.skipaddr);
        break;
    }
    case 'P':
        /* P<TXPOWER register, signed dBm> until the next change of the radio's settings */
        NRF_RADIO->TXPOWER = (uint8_t)(int8_t)atoi(line + 1);
        cdc_log("txpower=%d\r\n", (int)(int8_t)NRF_RADIO->TXPOWER);
        break;
    case 'Q': {
        /* Q<slot> <hex bytes>: queue raw bytes as the slot's next ACK payload (debug) */
        char *q = NULL;
        long slot = strtol(line + 1, &q, 10);
        uint8_t buf[32], n = 0;
        while (q && *q && n < 32) {
            while (*q == ' ') q++;
            if (!q[0] || !q[1]) break;
            char hx[3] = { q[0], q[1], 0 };
            buf[n++] = (uint8_t)strtoul(hx, NULL, 16);
            q += 2;
        }
        bool ok = n && rf_proto_queue_raw((uint8_t)slot, buf, n);
        cdc_log("queued %u bytes for slot %ld: %s\r\n", n, slot, ok ? "ok" : "FAIL");
        break;
    }
    case 'W': {
        /* W<len> <pos> <type hex>: sweep byte <pos> over 0..255 in slot 1 ACK payloads,
         * template 01 <type> 48 5B 0A 00 .. <csum> (debug) */
        char *q = NULL;
        g_sw_len = (uint8_t)strtoul(line + 1, &q, 10);
        g_sw_pos = (uint8_t)strtoul(q, &q, 10);
        g_sw_type = (uint8_t)strtoul(q, NULL, 16);
        if (g_sw_len < 4 || g_sw_len > 32 || g_sw_pos >= g_sw_len - 1u) { cdc_log("bad W\r\n"); break; }
        g_sw_next = 0; g_sw_on = true;
        cdc_log("sweep len=%u pos=%u type=%02X\r\n", g_sw_len, g_sw_pos, g_sw_type);
        break;
    }
    case 'j':
        esb_prx_set_ack_pid_add((uint8_t)atoi(line + 1));
        cdc_log("ack pid = frame pid + %d\r\n", atoi(line + 1) & 3);
        break;
    case 'H': {
        /* H<8 hex>: Hub address for this session (not saved), e.g. to sniff a real Hub's link */
        uint32_t v = (uint32_t)strtoul(line + 1, NULL, 16);
        uint8_t hub4[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
        rf_proto_set_hub_addr(hub4);
        sync_radio_addrs_from_proto();
        cdc_log("hub=%02X%02X%02X%02X\r\n", hub4[0], hub4[1], hub4[2], hub4[3]);
        break;
    }
    case 'a': {
        esb_prx_toggle_hwack();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("hwack=%u tifs=%u\r\n", st.hwack, st.tifs_us);
        break;
    }
    case 'i': {
        int us = atoi(line + 1);
        if (us < 0) us = 0;
        if (us > 1000) us = 1000;
        esb_prx_set_tifs((uint16_t)us);
        cdc_log("tifs=%d\r\n", us);
        break;
    }
    case 'x': {
        /* x<pipe> <hex prefix>, e.g. "x1 26" */
        char *end = NULL;
        long idx = strtol(line + 1, &end, 10);
        long pfx = end ? strtol(end, NULL, 16) : -1;
        if (idx >= 0 && idx < 6 && pfx >= 0 && pfx <= 0xFF) {
            esb_prx_set_prefix((uint8_t)idx, (uint8_t)pfx);
            cdc_log("prefix[%ld]=0x%02lX\r\n", idx, pfx);
        }
        break;
    }
    case 'm': {
        esb_prx_toggle_passive();
        esb_stats_t st; esb_prx_get_stats(&st);
        cdc_log("passive=%u\r\n", st.passive);
        break;
    }
    case 'q': {
        int m = atoi(line + 1);
        if (m < 0) m = 0;
        if (m > 5) m = 5;
        rf_proto_set_pair_mode((uint8_t)m);
        cdc_log("pair_mode=%d\r\n", m);
        break;
    }
    case 'y': {
        uint8_t rsp[22];
        uint8_t s1 = (line[1] != '\0') ? (uint8_t)strtoul(line + 1, NULL, 16) : 0x02u;
        uint8_t n = rf_proto_build_rsp1(rsp, 0xAAu);
        esb_prx_tx_pairing_standalone(rsp, n, s1);
        cdc_log("TX_STANDALONE s1=0x%02X len=%u\r\n", s1, n);
        break;
    }
#endif
#ifdef DONGLE_DEBUG
    case 'G': {
        char *end = NULL;
        s_gen_slot = (uint8_t)strtoul(line + 1, &end, 10);
        s_gen_i = 0;
        s_gen_n = strtoul(end, NULL, 10);
        break;
    }
#endif
    case 'v':
        cdc_log("harmony-ng-rf-dongle %s%s\r\n", FW_VERSION,
#ifdef DONGLE_DEBUG
                " (debug commands)"
#else
                ""
#endif
        );
        break;
    case 'o':
        rf_proto_open_pairing(30, tusb_time_millis_api());
        break;
    case 'z':
        /* Erases every paired remote: asks for the full word, a stray 'z' does nothing */
        if (strcmp(line, "z ERASE") != 0) {
            cdc_log("type 'z ERASE' to erase all paired remotes\r\n");
            break;
        }
        bond_store_erase();
        cdc_log("BONDS: erased\r\n");
        break;
    default:
        cdc_log("cmds: v(version) s(status) c<ch> h(hop) p(last rx) l(pipes) o(open pairing 30 s) n(sniff log) u(boot info) f(dfu) B[first gap](bursts) F(dfu) z ERASE(erase pairings)\r\n");
#ifdef DONGLE_DEBUG
        cdc_log("debug: e<0|1> b r t w d<us> k j<n> H<hub> a i<us> x<pipe> <pfx> m q<0..5> y Q<slot> <hex> W<len> <pos> <type>\r\n");
#endif
        break;
    }
}

/* Large frames from the host's bulk channel. What finds no room stays in USB: the host's write waits */
static void poll_bulk(void) {
    static uint8_t rec[64];
    static bool held = false;
    for (int i = 0; i < 16; i++) {
        if (!held) {
            if (tud_cdc_n_available(1) < sizeof(rec)) return;
            uint8_t first;
            if (tud_cdc_n_peek(1, &first) && first != 0xB5u && first != 0xB6u) { /* not the start of a record */
                tud_cdc_n_read(1, rec, 1);
                continue;
            }
            tud_cdc_n_read(1, rec, sizeof(rec));
        }
        held = rec[0] == 0xB6u ? !rf_mcast_push(rec[1], &rec[2]) : !rf_burst_push(rec[1], &rec[2]);
        if (held) return;
    }
}

#ifdef DONGLE_DEBUG
/* G<slot> <count>: numbered test frames without the host: 00 <number, 4 bytes> <noise from the number> */
static void poll_gen(void) {
    while (s_gen_i < s_gen_n) {
        uint8_t d[RF_BURST_DATA];
        uint32_t x = s_gen_i * 2654435761u + 1u;
        for (uint8_t k = 0; k < sizeof(d); k++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            d[k] = (uint8_t)x;
        }
        d[0] = 0x00;
        memcpy(&d[1], &s_gen_i, 4);
        if (!rf_burst_push(s_gen_slot, d)) return;
        s_gen_i++;
    }
}
#endif

static char g_cmd_buf[128];
static uint8_t g_cmd_len = 0;

static void poll_cdc(void) {
    while (tud_cdc_available()) {
        uint8_t ch;
        if (tud_cdc_read(&ch, 1) != 1) break;
        if (ch == '\r' || ch == '\n') {
            if (g_cmd_len > 0) {
                g_cmd_buf[g_cmd_len] = '\0';
                handle_cmd(g_cmd_buf);
                g_cmd_len = 0;
            }
        } else if (g_cmd_len < sizeof(g_cmd_buf) - 1) {
            g_cmd_buf[g_cmd_len++] = (char)ch;
        }
    }
}

int main(void) {
    board_init();
    tusb_rhport_init_t dev_init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_AUTO };
    tusb_init(BOARD_TUD_RHPORT, &dev_init);

    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (!NRF_CLOCK->EVENTS_HFCLKSTARTED) {}

    rf_proto_init(hid_queue_tx, cdc_log);
    rf_proto_set_callbacks(esb_prx_set_pairing, save_bonds_cb);
    esb_prx_init();
    load_default_identity();

    uint32_t last_blink = 0;
    while (1) {
        if (rf_proto_take_addr_dirty()) sync_radio_addrs_from_proto();
#ifdef DONGLE_DEBUG
        sweep_pump();
#endif
        uint32_t now = tusb_time_millis_api();
#ifdef DONGLE_DEBUG
        /* a test firmware whose USB does not come up can be replaced without the button */
        static bool was_mounted = false;
        if (tud_mounted()) was_mounted = true;
        if (!was_mounted && now > 30000u) pin_reset();
#endif
        tud_task();
        poll_cdc();
        poll_bulk();
#ifdef DONGLE_DEBUG
        poll_gen();
#endif
        esb_prx_poll(now, s_hidq_h == s_hidq_t);
        esb_prx_send_mcast();
        rf_proto_tick(now);
        hid_flush_tx();

        if (now - last_blink >= 500u) {
            last_blink = now;
            static bool on = false;
            on = !on;
            board_led_write(on);
        }
    }
}
