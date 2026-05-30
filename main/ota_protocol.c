// Antenna Test Firmware — OTA receive/validate state machine.
//
// v1 does NOT flash the received image (out of Antenna's scope). It receives
// the bytes, tracks size, computes CRC32, and reports the result on OTA Control
// so OTAUpdater can be validated end-to-end (chunk fidelity + CRC math).
//
// Wire protocol (see Hardware/firmware-spec.md):
//   Start  : [0x01][u32 size LE][u32 crc LE]   -> ack [0x81,0x00] / nack [0x81,err]
//   Data   : raw bytes on OTA Data (8EC90005)
//   Commit : [0x02][u32 crc LE]                -> [0x82,result]
//   Abort  : [0x03]                            -> (no notification)

#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "antenna_gatt.h"

static const char *TAG = "ANTENNA_OTA";

#define ANTENNA_OTA_MAX_IMAGE  (512 * 1024)  // 512 KB cap

// Start nack error codes (low byte of [0x81, err]).
#define OTA_ERR_BAD_SIZE   0x01
#define OTA_ERR_NO_MEMORY  0x02
#define OTA_ERR_BUSY       0x03

// Commit result codes (low byte of [0x82, result]).
#define OTA_OK             0x00
#define OTA_CRC_MISMATCH   0x01
#define OTA_SIZE_MISMATCH  0x02
#define OTA_OVERRUN        0x03
#define OTA_INTERNAL       0xFF

typedef enum { OTA_IDLE, OTA_RECEIVING } ota_state_t;

static ota_state_t s_state = OTA_IDLE;
static uint8_t    *s_buf;
static uint32_t    s_expected_size;
static uint32_t    s_expected_crc;
static uint32_t    s_received;
static int         s_overrun;

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void notify_start_ack(uint8_t code)
{
    uint8_t f[2] = { 0x81, code };
    antenna_ota_ctrl_notify(f, sizeof(f));
}

static void notify_commit(uint8_t code)
{
    uint8_t f[2] = { 0x82, code };
    antenna_ota_ctrl_notify(f, sizeof(f));
}

void antenna_ota_reset(void)
{
    if (s_buf != NULL) {
        free(s_buf);
        s_buf = NULL;
    }
    s_state = OTA_IDLE;
    s_expected_size = 0;
    s_expected_crc = 0;
    s_received = 0;
    s_overrun = 0;
}

static void ota_start(const uint8_t *data, uint16_t len)
{
    if (len < 9) {
        ESP_LOGW(TAG, "start frame too short (%u)", len);
        notify_start_ack(OTA_ERR_BAD_SIZE);
        return;
    }
    if (s_state != OTA_IDLE) {
        antenna_ota_reset();  // restart cleanly on a new start
    }

    uint32_t size = read_u32_le(&data[1]);
    uint32_t crc  = read_u32_le(&data[5]);

    if (size == 0 || size > ANTENNA_OTA_MAX_IMAGE) {
        ESP_LOGW(TAG, "rejecting size %u", (unsigned)size);
        notify_start_ack(OTA_ERR_BAD_SIZE);
        return;
    }

    s_buf = malloc(size);
    if (s_buf == NULL) {
        s_buf = heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    }
    if (s_buf == NULL) {
        ESP_LOGE(TAG, "alloc %u bytes failed", (unsigned)size);
        notify_start_ack(OTA_ERR_NO_MEMORY);
        return;
    }

    s_expected_size = size;
    s_expected_crc = crc;
    s_received = 0;
    s_overrun = 0;
    s_state = OTA_RECEIVING;

    ESP_LOGI(TAG, "OTA start: size=%u crc=0x%08X", (unsigned)size, (unsigned)crc);
    notify_start_ack(0x00);
}

void antenna_ota_on_data_write(const uint8_t *data, uint16_t len)
{
    if (s_state != OTA_RECEIVING) {
        return;  // stray data outside a transfer — ignore
    }
    if (s_received + len > s_expected_size) {
        s_overrun = 1;
        len = (uint16_t)(s_expected_size - s_received);  // clamp
    }
    memcpy(s_buf + s_received, data, len);
    s_received += len;
}

static void ota_commit(const uint8_t *data, uint16_t len)
{
    if (s_state != OTA_RECEIVING) {
        notify_commit(OTA_INTERNAL);
        return;
    }
    if (s_overrun) {
        ESP_LOGW(TAG, "commit: buffer overrun");
        notify_commit(OTA_OVERRUN);
        antenna_ota_reset();
        return;
    }
    if (s_received != s_expected_size) {
        ESP_LOGW(TAG, "commit: size mismatch got=%u want=%u",
                 (unsigned)s_received, (unsigned)s_expected_size);
        notify_commit(OTA_SIZE_MISMATCH);
        antenna_ota_reset();
        return;
    }

    uint32_t supplied = (len >= 5) ? read_u32_le(&data[1]) : s_expected_crc;
    uint32_t actual = antenna_crc32(s_buf, s_received);

    if (actual != supplied) {
        ESP_LOGW(TAG, "commit: CRC mismatch actual=0x%08X supplied=0x%08X",
                 (unsigned)actual, (unsigned)supplied);
        notify_commit(OTA_CRC_MISMATCH);
        antenna_ota_reset();
        return;
    }

    ESP_LOGI(TAG, "OTA success: %u bytes, CRC 0x%08X verified",
             (unsigned)s_received, (unsigned)actual);
    notify_commit(OTA_OK);
    antenna_ota_reset();
}

void antenna_ota_on_ctrl_write(const uint8_t *data, uint16_t len)
{
    if (len < 1) {
        return;
    }
    switch (data[0]) {
    case 0x01: ota_start(data, len);  break;
    case 0x02: ota_commit(data, len); break;
    case 0x03: antenna_ota_reset();   break;  // abort, no notification
    default:
        ESP_LOGW(TAG, "unknown OTA opcode 0x%02X", data[0]);
        break;
    }
}
