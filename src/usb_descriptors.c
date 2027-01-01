#include "tusb.h"

/* Placeholder VID/PID for development (Phase 4: allocate pid.codes VID/PID) */
#define USB_VID 0xCafe
#define USB_PID 0x4012
#define USB_BCD 0x0200

/*
 * Vendor HID report descriptor exposing the exact 4 CC2544 /dev/rfspi reports:
 *   Report ID 0x10:  7 bytes total (1B ID +  6B body) - HID++ Short / Control
 *   Report ID 0x11: 20 bytes total (1B ID + 19B body) - HID++ Long / Pipe table
 *   Report ID 0x12: 30 bytes total (1B ID + 29B body) - Hub Host-Mode Data Frame
 *   Report ID 0x20: 32 bytes total (1B ID + 31B body) - Power Mode / Device Frame
 * and one more, which hub_rf uses when this descriptor has it:
 *   Report ID 0x13: 58 bytes total (1B ID + 57B body), host to dongle only - two data frames of one
 *   slot. An interrupt endpoint takes one report per millisecond; the radio is faster than that.
 *
 * Linux /dev/hidrawN preserves exact report ID + body per read()/write(), matching
 * cc2544.ko /dev/rfspi byte-for-byte with zero hub_rf changes.
 */
static uint8_t const desc_hid_report[] = {
    0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,             /* Usage (0x01) */
    0xA1, 0x01,             /* Collection (Application) */

    /* Report 0x10: 6-byte payload (7B with ID) */
    0x85, 0x10,
    0x09, 0x10, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x06, 0x81, 0x02,
    0x09, 0x10, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x06, 0x91, 0x02,

    /* Report 0x11: 19-byte payload (20B with ID) */
    0x85, 0x11,
    0x09, 0x11, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x13, 0x81, 0x02,
    0x09, 0x11, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x13, 0x91, 0x02,

    /* Report 0x12: 29-byte payload (30B with ID) */
    0x85, 0x12,
    0x09, 0x12, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x1D, 0x81, 0x02,
    0x09, 0x12, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x1D, 0x91, 0x02,

    /* Report 0x20: 31-byte payload (32B with ID) */
    0x85, 0x20,
    0x09, 0x20, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x1F, 0x81, 0x02,
    0x09, 0x20, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x1F, 0x91, 0x02,

    /* Report 0x13: 57-byte payload (58B with ID), output only */
    0x85, 0x13,
    0x09, 0x13, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x39, 0x91, 0x02,

    0xC0                    /* End Collection */
};

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance) {
    (void)instance;
    return desc_hid_report;
}

static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0110, /* from 0x0110 on: multicast (rf_mcast_push); hub_rf reads it */
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01
};

uint8_t const *tud_descriptor_device_cb(void) { return (uint8_t const *)&desc_device; }

enum {
    ITF_NUM_HID = 0,
    ITF_NUM_CDC,
    ITF_NUM_CDC_DATA,
    ITF_NUM_BULK,
    ITF_NUM_BULK_DATA,
    ITF_NUM_TOTAL
};

#define EPNUM_HID_OUT     0x01
#define EPNUM_HID_IN      0x81
#define EPNUM_CDC_NOTIF   0x82
#define EPNUM_CDC_OUT     0x03
#define EPNUM_CDC_IN      0x83
#define EPNUM_BULK_NOTIF  0x84
#define EPNUM_BULK_OUT    0x05
#define EPNUM_BULK_IN     0x85
#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + TUD_HID_INOUT_DESC_LEN + 2 * TUD_CDC_DESC_LEN)

static uint8_t const desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),
    TUD_HID_INOUT_DESCRIPTOR(ITF_NUM_HID, 4, HID_ITF_PROTOCOL_NONE,
                             sizeof(desc_hid_report), EPNUM_HID_OUT, EPNUM_HID_IN, 64, 1),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 5, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64),
    /* large frames for a remote (rf_proto.h, bursts): records of 64 bytes, B5 <slot> <61 bytes> 00 */
    TUD_CDC_DESCRIPTOR(ITF_NUM_BULK, 6, EPNUM_BULK_NOTIF, 8, EPNUM_BULK_OUT, EPNUM_BULK_IN, 64),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_configuration;
}

static char const *string_desc_arr[] = {
    (const char[]){ 0x09, 0x04 },
    "Harmony-NG",
    "RF Host Dongle (nRF52840)",
    "HNG-RF-001",
    "Harmony-NG RF HID",
    "Harmony-NG Debug CDC",
    "Harmony-NG RF Bulk",
};

static uint16_t _desc_str[32 + 1];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    size_t chr_count;
    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;
        const char *str = string_desc_arr[index];
        chr_count = strlen(str);
        if (chr_count > 31) chr_count = 31;
        for (size_t i = 0; i < chr_count; i++) _desc_str[1 + i] = str[i];
    }
    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
