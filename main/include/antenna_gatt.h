#pragma once

#include <stdint.h>
#include <stddef.h>
#include "host/ble_hs.h"
#include "host/ble_uuid.h"

// ---------------------------------------------------------------------------
// UUIDs
//
// Display form of the custom service base: 8EC9xxxx-F315-4F60-9FB8-838830DAEA50
// NimBLE stores 128-bit UUIDs least-significant-byte first, so BLE_UUID128_INIT
// takes the bytes in reverse of the display order. b12/b13 select the two bytes
// that vary per characteristic (the "xxxx" field).
// ---------------------------------------------------------------------------
#define ANTENNA_UUID(b12, b13)                                                 \
    BLE_UUID128_INIT(0x50, 0xEA, 0xDA, 0x30, 0x88, 0x83, 0xB8, 0x9F,           \
                     0x60, 0x4F, 0x15, 0xF3, (b12), (b13), 0xC9, 0x8E)

extern const ble_uuid128_t antenna_svc_uuid;       // 8EC90000-...
extern const ble_uuid128_t antenna_counter_uuid;   // 8EC90001-...
extern const ble_uuid128_t antenna_echo_uuid;      // 8EC90002-...
extern const ble_uuid128_t antenna_notify_uuid;    // 8EC90003-...
extern const ble_uuid128_t antenna_config_uuid;    // 8EC90004-...
extern const ble_uuid128_t antenna_ota_data_uuid;  // 8EC90005-...
extern const ble_uuid128_t antenna_ota_ctrl_uuid;  // 8EC90006-...

// Device identity (also surfaced on the standard Device Information Service).
#define ANTENNA_DEVICE_NAME   "Antenna Test"
#define ANTENNA_MANUFACTURER  "Antenna Kit"
#define ANTENNA_FW_REVISION   "0.1.0"

// ---------------------------------------------------------------------------
// GATT server (gatt_handlers.c)
// ---------------------------------------------------------------------------
int  antenna_gatt_svr_init(void);
void antenna_gatt_svr_on_sync(void);

// Connection lifecycle — main.c forwards GAP events here.
void     antenna_set_conn_handle(uint16_t conn_handle);
void     antenna_clear_conn_handle(void);
uint16_t antenna_get_conn_handle(void);
int      antenna_is_connected(void);

// Periodic work driven by the main task.
void antenna_counter_tick(void);          // bump the read-only counter
void antenna_notify_tick(void);           // push a Notify Timer notification
uint16_t antenna_notify_interval_ms(void); // current configured interval

// Send a notification on the OTA Control characteristic (used by ota_protocol.c).
void antenna_ota_ctrl_notify(const uint8_t *payload, uint16_t len);

// ---------------------------------------------------------------------------
// CRC32 — IEEE 802.3 / zlib (init 0xFFFFFFFF, poly 0xEDB88320 reflected,
// final XOR 0xFFFFFFFF). Byte-for-byte identical to Antenna OTAUpdater.crc32.
// ---------------------------------------------------------------------------
uint32_t antenna_crc32(const uint8_t *data, size_t len);

// ---------------------------------------------------------------------------
// OTA protocol state machine (ota_protocol.c)
// ---------------------------------------------------------------------------
void antenna_ota_reset(void);
void antenna_ota_on_data_write(const uint8_t *data, uint16_t len);  // 8EC90005
void antenna_ota_on_ctrl_write(const uint8_t *data, uint16_t len);  // 8EC90006
