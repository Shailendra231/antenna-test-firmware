// Antenna Test Firmware — GATT server: service tree, characteristic
// callbacks, notification helpers, and the CRC32 used by the OTA path.

#include <string.h>
#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "antenna_gatt.h"

static const char *TAG = "ANTENNA";

// --- UUID definitions -------------------------------------------------------
const ble_uuid128_t antenna_svc_uuid      = ANTENNA_UUID(0x00, 0x00);
const ble_uuid128_t antenna_counter_uuid  = ANTENNA_UUID(0x01, 0x00);
const ble_uuid128_t antenna_echo_uuid     = ANTENNA_UUID(0x02, 0x00);
const ble_uuid128_t antenna_notify_uuid   = ANTENNA_UUID(0x03, 0x00);
const ble_uuid128_t antenna_config_uuid   = ANTENNA_UUID(0x04, 0x00);
const ble_uuid128_t antenna_ota_data_uuid = ANTENNA_UUID(0x05, 0x00);
const ble_uuid128_t antenna_ota_ctrl_uuid = ANTENNA_UUID(0x06, 0x00);

// --- Connection + characteristic state -------------------------------------
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;

static uint16_t s_notify_val_handle;    // Notify Timer (8EC90003)
static uint16_t s_config_val_handle;    // Config (8EC90004)
static uint16_t s_ota_ctrl_val_handle;  // OTA Control (8EC90006)

static uint32_t s_counter;              // read-only auto-increment
static uint8_t  s_echo_buf[244];        // last bytes written to Echo
static uint16_t s_echo_len;
static uint32_t s_notify_tick;          // monotonically increasing tick
static uint16_t s_interval_ms = 1000;   // Notify Timer interval (100..10000)

// ---------------------------------------------------------------------------
// CRC32 — IEEE 802.3 / zlib, matches Antenna OTAUpdater.crc32 exactly.
// ---------------------------------------------------------------------------
uint32_t antenna_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

// ---------------------------------------------------------------------------
// Connection lifecycle
// ---------------------------------------------------------------------------
void antenna_set_conn_handle(uint16_t conn_handle)
{
    s_conn_handle = conn_handle;
    s_counter = 0;
    s_notify_tick = 0;
}

void antenna_clear_conn_handle(void)
{
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    antenna_ota_reset();
}

uint16_t antenna_get_conn_handle(void) { return s_conn_handle; }
int antenna_is_connected(void) { return s_conn_handle != BLE_HS_CONN_HANDLE_NONE; }
uint16_t antenna_notify_interval_ms(void) { return s_interval_ms; }

// ---------------------------------------------------------------------------
// Notification helpers
// ---------------------------------------------------------------------------
static void send_notify(uint16_t val_handle, const void *data, uint16_t len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || val_handle == 0) {
        return;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om != NULL) {
        ble_gatts_notify_custom(s_conn_handle, val_handle, om);
    }
}

void antenna_ota_ctrl_notify(const uint8_t *payload, uint16_t len)
{
    send_notify(s_ota_ctrl_val_handle, payload, len);
}

void antenna_counter_tick(void)
{
    if (antenna_is_connected()) {
        s_counter++;
    }
}

void antenna_notify_tick(void)
{
    if (!antenna_is_connected()) {
        return;
    }
    s_notify_tick++;
    uint32_t le = s_notify_tick;  // ESP32 is little-endian; raw copy is LE
    send_notify(s_notify_val_handle, &le, sizeof(le));
}

// ---------------------------------------------------------------------------
// Characteristic access callbacks
// ---------------------------------------------------------------------------
static int counter_cb(uint16_t conn, uint16_t attr,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint32_t v = s_counter;
    return os_mbuf_append(ctxt->om, &v, sizeof(v)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int echo_cb(uint16_t conn, uint16_t attr,
                   struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        return os_mbuf_append(ctxt->om, s_echo_buf, s_echo_len) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint16_t len = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, s_echo_buf, sizeof(s_echo_buf), &len);
        if (rc != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        s_echo_len = len;
        ESP_LOGI(TAG, "Echo stored %u bytes", len);
        return 0;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static int notify_cb(uint16_t conn, uint16_t attr,
                     struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint32_t v = s_notify_tick;
    return os_mbuf_append(ctxt->om, &v, sizeof(v)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int config_cb(uint16_t conn, uint16_t attr,
                     struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        return os_mbuf_append(ctxt->om, &s_interval_ms, sizeof(s_interval_ms)) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint16_t in = 0, len = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, &in, sizeof(in), &len);
        if (rc != 0 || len != sizeof(in)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (in < 100)   in = 100;
        if (in > 10000) in = 10000;
        s_interval_ms = in;
        ESP_LOGI(TAG, "Notify interval set to %u ms", s_interval_ms);
        send_notify(s_config_val_handle, &s_interval_ms, sizeof(s_interval_ms));
        return 0;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static int ota_data_cb(uint16_t conn, uint16_t attr,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    static uint8_t buf[256];
    uint16_t len = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len);
    if (rc != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    antenna_ota_on_data_write(buf, len);
    return 0;
}

static int ota_ctrl_cb(uint16_t conn, uint16_t attr,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t buf[16];
    uint16_t len = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len);
    if (rc != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    antenna_ota_on_ctrl_write(buf, len);
    return 0;
}

static int dis_cb(uint16_t conn, uint16_t attr,
                  struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    const char *str = NULL;
    if (ble_uuid_cmp(ctxt->chr->uuid, BLE_UUID16_DECLARE(0x2A29)) == 0) {
        str = ANTENNA_MANUFACTURER;
    } else if (ble_uuid_cmp(ctxt->chr->uuid, BLE_UUID16_DECLARE(0x2A26)) == 0) {
        str = ANTENNA_FW_REVISION;
    }
    if (str == NULL) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    return os_mbuf_append(ctxt->om, str, strlen(str)) == 0
               ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

// ---------------------------------------------------------------------------
// Service tree
// ---------------------------------------------------------------------------
static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &antenna_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &antenna_counter_uuid.u,
                .access_cb = counter_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = &antenna_echo_uuid.u,
                .access_cb = echo_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE
                       | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &antenna_notify_uuid.u,
                .access_cb = notify_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_notify_val_handle,
            },
            {
                .uuid = &antenna_config_uuid.u,
                .access_cb = config_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE
                       | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_config_val_handle,
            },
            {
                .uuid = &antenna_ota_data_uuid.u,
                .access_cb = ota_data_cb,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &antenna_ota_ctrl_uuid.u,
                .access_cb = ota_ctrl_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_ota_ctrl_val_handle,
            },
            { 0 }
        },
    },
    {
        // Standard Device Information Service.
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180A),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(0x2A29),  // Manufacturer Name
                .access_cb = dis_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = BLE_UUID16_DECLARE(0x2A26),  // Firmware Revision
                .access_cb = dis_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        },
    },
    { 0 }
};

int antenna_gatt_svr_init(void)
{
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc != 0) {
        return rc;
    }
    return ble_gatts_add_svcs(gatt_svcs);
}
