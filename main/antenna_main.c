// Antenna Test Firmware — entry point: NimBLE init, GAP advertising,
// connection events, and the periodic task driving Counter + Notify Timer.

#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "led_strip.h"

#include "antenna_gatt.h"

static const char *TAG = "ANTENNA";
static uint8_t s_own_addr_type;

// Onboard addressable RGB LED (WS2812). ESP32-S3-DevKitC-1 wires it to GPIO48.
// If your board stays dark, try 38 instead.
#define ANTENNA_LED_GPIO 48
static led_strip_handle_t s_led;

static void led_init(void)
{
    led_strip_config_t scfg = {
        .strip_gpio_num = ANTENNA_LED_GPIO,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rcfg = {
        .resolution_hz = 10 * 1000 * 1000,
    };
    if (led_strip_new_rmt_device(&scfg, &rcfg, &s_led) == ESP_OK) {
        led_strip_clear(s_led);
    } else {
        ESP_LOGW(TAG, "RGB LED init failed (GPIO%d)", ANTENNA_LED_GPIO);
    }
}

static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (s_led == NULL) {
        return;
    }
    led_strip_set_pixel(s_led, 0, r, g, b);
    led_strip_refresh(s_led);
}

static void start_advertising(void);

// ---------------------------------------------------------------------------
// GAP event handler
// ---------------------------------------------------------------------------
static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "Connected; conn_handle=%d", event->connect.conn_handle);
            antenna_set_conn_handle(event->connect.conn_handle);
            led_set(0, 48, 0);  // green = connected
        } else {
            ESP_LOGW(TAG, "Connection failed; status=%d", event->connect.status);
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected; reason=%d", event->disconnect.reason);
        antenna_clear_conn_handle();
        start_advertising();  // sets the LED back to advertising blue
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "Advertising complete; restarting");
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "Subscribe; attr_handle=%d notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU update; mtu=%d", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

// ---------------------------------------------------------------------------
// Advertising
// ---------------------------------------------------------------------------
static void start_advertising(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)ANTENNA_DEVICE_NAME;
    fields.name_len = strlen(ANTENNA_DEVICE_NAME);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields failed; rc=%d", rc);
        return;
    }

    // Put the 128-bit service UUID in the scan response (no room in adv pkt).
    struct ble_hs_adv_fields rsp = {0};
    rsp.uuids128 = (ble_uuid128_t *)&antenna_svc_uuid;
    rsp.num_uuids128 = 1;
    rsp.uuids128_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGW(TAG, "adv_rsp_set_fields failed; rc=%d", rc);
    }

    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_start failed; rc=%d", rc);
        return;
    }
    led_set(0, 0, 24);  // dim blue = advertising / ready
    ESP_LOGI(TAG, "Advertising as '%s'", ANTENNA_DEVICE_NAME);
}

// ---------------------------------------------------------------------------
// Host stack callbacks
// ---------------------------------------------------------------------------
static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure_addr failed; rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "infer_auto failed; rc=%d", rc);
        return;
    }
    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "Host reset; reason=%d", reason);
}

static void host_task(void *param)
{
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// ---------------------------------------------------------------------------
// Periodic ticks: Counter every 1 s, Notify Timer every configured interval.
// ---------------------------------------------------------------------------
static void ticker_task(void *param)
{
    const TickType_t step = pdMS_TO_TICKS(50);
    uint32_t counter_acc = 0;
    uint32_t notify_acc = 0;

    for (;;) {
        vTaskDelay(step);
        if (!antenna_is_connected()) {
            counter_acc = 0;
            notify_acc = 0;
            continue;
        }
        counter_acc += 50;
        notify_acc += 50;

        if (counter_acc >= 1000) {
            counter_acc = 0;
            antenna_counter_tick();
        }
        if (notify_acc >= antenna_notify_interval_ms()) {
            notify_acc = 0;
            antenna_notify_tick();
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    led_init();

    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ESP_ERROR_CHECK(ble_svc_gap_device_name_set(ANTENNA_DEVICE_NAME));

    int rc = antenna_gatt_svr_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "gatt_svr_init failed; rc=%d", rc);
        return;
    }

    nimble_port_freertos_init(host_task);
    xTaskCreate(ticker_task, "antenna_ticker", 3072, NULL, 5, NULL);

    ESP_LOGI(TAG, "Antenna Test Firmware %s ready", ANTENNA_FW_REVISION);
}
