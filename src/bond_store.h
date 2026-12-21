#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "rf_proto.h"

typedef struct {
    uint8_t  active;
    uint8_t  prefix;
    uint16_t equad_id;
    uint8_t  rf_addr[4];
    char     name[16];
} bond_pipe_rec_t;

typedef struct {
    uint32_t        magic;
    uint16_t        version;
    uint16_t        reserved;
    uint8_t         hub_addr[4];
    bond_pipe_rec_t pipes[RF_MAX_PIPES];
    uint32_t        crc32;
} bond_store_t;

/* Loads bond table from nRF52840 flash (0x000DF000).
 * Returns true if a valid stored record was found, false if blank/corrupt
 * (in which case out is initialized with a deterministic FICR-derived Hub addr). */
bool bond_store_load(bond_store_t *out);

/* Persists bond table to flash (erases 4 KB page, writes words, verifies CRC). */
bool bond_store_save(const bond_store_t *in);

/* Erases the bond flash page. */
void bond_store_erase(void);
