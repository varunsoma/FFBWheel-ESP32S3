/*
 * usbd_composite.c — USB composite device for ESP32-S3 (TinyUSB).
 *   Interfaces: CDC (config COM port, IF 0/1) + HID (FFB wheel, IF 2)
 *
 * Replaces the STM32 USBD middleware (usbd_composite/usbd_customhid/usbd_conf).
 * The configuration descriptor and the HID report descriptor are the same
 * bytes as the STM32 build, so the host sees an identical device.
 */

#include "usbd_composite.h"
#include "usb_hid_desc.h"
#include "ffb_engine.h"
#include "hal_compat.h"

#include "tinyusb.h"              /* esp_tinyusb: driver install            */
#include "tusb.h"
#include "class/hid/hid_device.h"
#include "class/cdc/cdc_device.h"
#include "esp_mac.h"

#include <string.h>
#include <stdio.h>

/* Implemented in main.c */
extern void USBD_HID_OutCallback(uint8_t report_id, uint8_t *buf, uint16_t len);
extern void CDC_ReceiveCallback(uint8_t *buf, uint32_t len);

/* Kept from the STM32 build so the existing Windows utility still finds the
   device. For a product, replace with your own VID/PID.                    */
#define USBD_VID  1155U     /* 0x0483 */
#define USBD_PID  22352U    /* 0x5750 */

#define LOBYTE(x)  ((uint8_t)((x) & 0xFFU))
#define HIBYTE(x)  ((uint8_t)(((x) >> 8) & 0xFFU))
#define COMPOSITE_CFGDESC_SIZE  107U
#define COMPOSITE_HID_DESC_OFFSET  84U

/* HID report types as TinyUSB names them (values match USB HID 1.11)     */
#define HID_RT_INPUT    HID_REPORT_TYPE_INPUT
#define HID_RT_OUTPUT   HID_REPORT_TYPE_OUTPUT
#define HID_RT_FEATURE  HID_REPORT_TYPE_FEATURE

/* ── Device descriptor ───────────────────────────────────────────────────── */
static const tusb_desc_device_t s_dev_desc = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USBD_VID,
    .idProduct          = USBD_PID,
    .bcdDevice          = 0x0200,
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01,
};

/* ── Configuration descriptor (identical layout to the STM32 build) ──────── */
static const uint8_t s_cfg_desc[] = {
    0x09, 0x02,
    LOBYTE(COMPOSITE_CFGDESC_SIZE), HIBYTE(COMPOSITE_CFGDESC_SIZE),
    0x03, 0x01, 0x00, 0xC0, 0x32,
    0x08, 0x0B, 0x00, 0x02, 0x02, 0x02, 0x01, 0x00,
    0x09, 0x04, CDC_CMD_IF_NUM, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, CDC_DATA_IF_NUM,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, CDC_CMD_IF_NUM, CDC_DATA_IF_NUM,
    0x07, 0x05, CDC_CMD_EP, 0x03, CDC_CMD_EP_SIZE, 0x00, CDC_CMD_BINTERVAL,
    0x09, 0x04, CDC_DATA_IF_NUM, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, CDC_IN_EP,  0x02, CDC_DATA_EP_SIZE, 0x00, 0x00,
    0x07, 0x05, CDC_OUT_EP, 0x02, CDC_DATA_EP_SIZE, 0x00, 0x00,
    0x09, 0x04, HID_IF_NUM, 0x00, 0x02, 0x03, 0x00, 0x00, 0x00,
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22,
    LOBYTE(HID_REPORT_DESC_SIZE), HIBYTE(HID_REPORT_DESC_SIZE),
    0x07, 0x05, HID_IN_EP,  0x03, HID_IN_EP_SIZE,  0x00, HID_FS_BINTERVAL,
    0x07, 0x05, HID_OUT_EP, 0x03, HID_OUT_EP_SIZE, 0x00, HID_FS_BINTERVAL,
};
_Static_assert(sizeof(s_cfg_desc) == COMPOSITE_CFGDESC_SIZE,
               "COMPOSITE_CFGDESC_SIZE does not match s_cfg_desc");

/* ── State ───────────────────────────────────────────────────────────────── */
static volatile uint8_t  s_cdc_dtr      = 0;   /* host app has port open */
static volatile uint32_t s_cdc_dtr_tick = 0;
static char              s_serial[13];

/* ── String descriptors ──────────────────────────────────────────────────── */
static uint16_t s_str_buf[32];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    const char *str;
    uint8_t n;

    if (index == 0) {
        s_str_buf[1] = 0x0409;               /* English (US) */
        n = 1;
    } else {
        switch (index) {
        case 1: str = "FFBWheel";            break;
        case 2: str = "FFB Steering Wheel";  break;
        case 3: str = s_serial;              break;
        default: return NULL;
        }
        for (n = 0; str[n] && n < 31; n++) s_str_buf[1 + n] = (uint16_t)str[n];
    }
    s_str_buf[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return s_str_buf;
}

/* ── TinyUSB descriptor callbacks ────────────────────────────────────────── */
uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_dev_desc;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return s_cfg_desc;
}

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return HID_ReportDescriptor;
}

/* ── HID class callbacks (GET/SET_REPORT, incl. PID feature reports) ─────── */
static uint16_t copy_out(uint8_t *dst, uint16_t reqlen, const void *src, uint16_t n)
{
    uint16_t c = (n < reqlen) ? n : reqlen;
    memcpy(dst, src, c);
    return c;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;

    if (report_type == HID_RT_INPUT && report_id == REPORT_ID_PID_STATE) {
        PID_State_t st;
        FFB_GetPidStateReport(&st);
        return copy_out(buffer, reqlen, &st, sizeof(st));
    }
    if (report_type == HID_RT_FEATURE && report_id == REPORT_ID_BLOCK_LOAD) {
        PID_BlockLoad_t bl;
        FFB_GetBlockLoadReport(&bl);
        return copy_out(buffer, reqlen, &bl, sizeof(bl));
    }
    if (report_type == HID_RT_FEATURE && report_id == REPORT_ID_PID_POOL) {
        PID_PoolReport_t pool;
        FFB_GetPidPoolReport(&pool);
        return copy_out(buffer, reqlen, &pool, sizeof(pool));
    }

    /* Zero-fill anything else so DirectInput never stalls */
    uint16_t c = (reqlen < 32) ? reqlen : 32;
    memset(buffer, 0, c);
    if (c > 0 && report_id != 0) buffer[0] = report_id;
    return c;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    if (report_type != HID_RT_OUTPUT && report_type != HID_RT_FEATURE) return;
    if (bufsize == 0 || buffer == NULL) return;

    /* The FFB code expects the report ID as byte 0 (same as the STM32 build).
       TinyUSB may hand us the payload with or without the ID; normalise it. */
    static uint8_t rx[65];
    uint16_t n;
    if (report_id != 0 && buffer[0] != report_id) {
        n = (bufsize < 64) ? bufsize : 64;
        rx[0] = report_id;
        memcpy(&rx[1], buffer, n);
        n += 1;
    } else {
        n = (bufsize < 65) ? bufsize : 65;
        memcpy(rx, buffer, n);
    }
    USBD_HID_OutCallback(rx[0], rx, n);
}

/* ── CDC callbacks ───────────────────────────────────────────────────────── */
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    (void)itf; (void)rts;
    s_cdc_dtr = dtr ? 1 : 0;
    if (s_cdc_dtr) s_cdc_dtr_tick = HAL_GetTick();
}

void tud_cdc_rx_cb(uint8_t itf)
{
    uint8_t buf[64];
    uint32_t n;
    (void)itf;
    while ((n = tud_cdc_read(buf, sizeof(buf))) > 0) {
        CDC_ReceiveCallback(buf, n);
    }
}

/* ══ PUBLIC API ═════════════════════════════════════════════════════════════ */

static void build_serial(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_serial, sizeof(s_serial), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

uint8_t USB_Device_Init(void)
{
    build_serial();
    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    return (tinyusb_driver_install(&tusb_cfg) == ESP_OK) ? 1 : 0;
}

uint8_t CDC_IsConnected(void)
{
    if (!s_cdc_dtr || !tud_mounted()) return 0;
    /* 100 ms after DTR rises, so the host app finishes opening the port   */
    return ((uint32_t)(HAL_GetTick() - s_cdc_dtr_tick) >= 100U) ? 1 : 0;
}

uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len)
{
    if (Buf == NULL) return 2;
    if (!s_cdc_dtr || !tud_mounted()) return 2;   /* port not open        */
    if (Len == 0) return 0;
    if (tud_cdc_write_available() < Len) return 5; /* FIFO full: retry    */

    uint32_t w = tud_cdc_write(Buf, Len);
    tud_cdc_write_flush();
    return (w == Len) ? 0 : 5;
}

uint8_t HID_SendReport_FS(uint8_t *report, uint16_t len)
{
    if (report == NULL || len < 1) return 2;
    if (!tud_mounted()) return 2;
    if (!tud_hid_ready()) return 1;               /* busy: retry         */

    /* report[0] is the report ID; TinyUSB prepends it itself             */
    return tud_hid_report(report[0], report + 1, len - 1) ? 0 : 1;
}
