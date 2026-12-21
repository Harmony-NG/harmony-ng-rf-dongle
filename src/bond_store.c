#include "bond_store.h"
#include "nrf52840.h"
#include "nrf52840_bitfields.h"
#include <string.h>
#include <stddef.h>

/* Last 4 KB page before PCA10059 Open DFU bootloader (0x000E0000). */
#define BOND_FLASH_ADDR  0x000DF000u
#define BOND_MAGIC       0x484E4731u /* "HNG1" */
#define BOND_VERSION     1u

static uint32_t calc_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static void nvmc_wait(void) {
    while ((NRF_NVMC->READY & NVMC_READY_READY_Msk) == 0) {}
}

void bond_store_erase(void) {
    /* Pause RADIO while flash erase stalls CPU briefly */
    uint32_t irq_en = NVIC_GetEnableIRQ(RADIO_IRQn);
    if (irq_en) NVIC_DisableIRQ(RADIO_IRQn);

    nvmc_wait();
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Een << NVMC_CONFIG_WEN_Pos);
    nvmc_wait();
    NRF_NVMC->ERASEPAGE = BOND_FLASH_ADDR;
    nvmc_wait();
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos);
    nvmc_wait();

    if (irq_en) NVIC_EnableIRQ(RADIO_IRQn);
}

static void default_hub_addr(uint8_t out4[4]) {
    uint32_t id = NRF_FICR->DEVICEID[0];
    out4[0] = (uint8_t)((id >> 24) & 0xFFu);
    out4[1] = (uint8_t)((id >> 16) & 0xFFu);
    out4[2] = (uint8_t)((id >> 8)  & 0xFFu);
    out4[3] = (uint8_t)(id & 0xFFu);
    /* Avoid 0x00/0xFF/0x55/0xAA leading byte (ESB preamble collision rule) */
    if (out4[0] == 0x00 || out4[0] == 0xFF || out4[0] == 0x55 || out4[0] == 0xAA) {
        out4[0] ^= 0x3Cu;
    }
}

bool bond_store_load(bond_store_t *out) {
    if (!out) return false;
    const bond_store_t *flash = (const bond_store_t *)BOND_FLASH_ADDR;
    if (flash->magic == BOND_MAGIC && flash->version == BOND_VERSION) {
        uint32_t expected = calc_crc32((const uint8_t *)flash, offsetof(bond_store_t, crc32));
        if (flash->crc32 == expected) {
            memcpy(out, flash, sizeof(*out));
            return true;
        }
    }
    memset(out, 0, sizeof(*out));
    out->magic = BOND_MAGIC;
    out->version = BOND_VERSION;
    default_hub_addr(out->hub_addr);
    return false;
}

bool bond_store_save(const bond_store_t *in) {
    if (!in) return false;
    bond_store_t rec;
    memcpy(&rec, in, sizeof(rec));
    rec.magic = BOND_MAGIC;
    rec.version = BOND_VERSION;
    rec.reserved = 0;
    rec.crc32 = calc_crc32((const uint8_t *)&rec, offsetof(bond_store_t, crc32));

    bond_store_erase();

    uint32_t irq_en = NVIC_GetEnableIRQ(RADIO_IRQn);
    if (irq_en) NVIC_DisableIRQ(RADIO_IRQn);

    nvmc_wait();
    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Wen << NVMC_CONFIG_WEN_Pos);
    nvmc_wait();

    const uint32_t *src = (const uint32_t *)&rec;
    volatile uint32_t *dst = (volatile uint32_t *)BOND_FLASH_ADDR;
    size_t words = (sizeof(rec) + 3u) / 4u;
    for (size_t i = 0; i < words; i++) {
        dst[i] = src[i];
        nvmc_wait();
    }

    NRF_NVMC->CONFIG = (NVMC_CONFIG_WEN_Ren << NVMC_CONFIG_WEN_Pos);
    nvmc_wait();

    if (irq_en) NVIC_EnableIRQ(RADIO_IRQn);

    const bond_store_t *verify = (const bond_store_t *)BOND_FLASH_ADDR;
    return (verify->magic == BOND_MAGIC && verify->crc32 == rec.crc32);
}
