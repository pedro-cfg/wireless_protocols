#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "esp_bt.h"

#include "redes.h"
#include "my_ble_beacon.h"

#define BEACON_MANUFACTURER_ID  0x02E5

static int ble_gap_event_handler(struct ble_gap_event *event, void *arg);

#if defined(ROLE_SENSOR)
static uint32_t s_tx_calls = 0;
static uint32_t s_was_active = 0;
static uint32_t s_start_err = 0;
static uint32_t s_adv_complete = 0;
static int64_t  s_last_start_us = 0;
static int64_t  s_sum_dur_us = 0;

static uint8_t s_adv_handle = 0;

static void ble_set_mfg_payload(const uint8_t *payload, uint8_t len) {
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN;

    uint8_t mfg_data[sizeof(test_packet_t) + 2];
    mfg_data[0] = (uint8_t)(BEACON_MANUFACTURER_ID & 0xFF);
    mfg_data[1] = (uint8_t)((BEACON_MANUFACTURER_ID >> 8) & 0xFF);
    memcpy(&mfg_data[2], payload, len);

    fields.mfg_data = mfg_data;
    fields.mfg_data_len = len + 2;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set BLE advertising fields: rc=%d", rc);
    }
}

#elif defined(ROLE_SINK)

static void start_sink_scanning(void) {
    struct ble_gap_disc_params disc_params;
    memset(&disc_params, 0, sizeof(disc_params));

    disc_params.passive = 1; 
    disc_params.itvl = 16;
    disc_params.window = 16; 
    disc_params.filter_duplicates = 0;

    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, &disc_params, ble_gap_event_handler, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "SINK in continuous Scanner mode (100%% duty cycle)");
    } else {
        ESP_LOGE(TAG, "Failed to start BLE scanning on SINK: rc=%d", rc);
    }
}

#endif

static int ble_gap_event_handler(struct ble_gap_event *event, void *arg) {
#if defined(ROLE_SINK)
    int64_t t_rx_us = esp_timer_get_time();

    if (event->type == BLE_GAP_EVENT_DISC) {
        const struct ble_gap_disc_desc *disc = &event->disc;
        struct ble_hs_adv_fields fields;

        if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) == 0) {
            if (fields.mfg_data != NULL && fields.mfg_data_len >= (sizeof(test_packet_t) + 2)) {
                uint16_t mfg_id = fields.mfg_data[0] | (fields.mfg_data[1] << 8);

                if (mfg_id == BEACON_MANUFACTURER_ID) {
                    test_packet_t packet;
                    memcpy(&packet, &fields.mfg_data[2], sizeof(test_packet_t));

                    int8_t rssi = disc->rssi;

                    sink_handle_packet_rx(packet.node_id, packet.seq_num, rssi, t_rx_us);
                }
            }
        }
    }
#endif
#if defined(ROLE_SENSOR)
    if (event->type == BLE_GAP_EVENT_ADV_COMPLETE) {
        s_adv_complete++;
        int64_t dur_us = esp_timer_get_time() - s_last_start_us;
        s_sum_dur_us += dur_us;
    }
#endif
    return 0;
}

static void ble_host_task(void *param) {
    ESP_LOGI(TAG, "NimBLE host task running.");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_app_on_sync(void) {
    ESP_LOGI(TAG, "NimBLE link layer synchronized.");
#if defined(ROLE_SINK)
    start_sink_scanning();
#endif
}

static esp_err_t ble_beacon_init(void) {
    ESP_ERROR_CHECK(nimble_port_init());
    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, BENCH_BLE_TX_POWER_LVL));
    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, BENCH_BLE_TX_POWER_LVL));

    ble_hs_cfg.sync_cb = ble_app_on_sync;
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "BLE Beacon driver initialized (+9 dBm).");
    return ESP_OK;
}

static esp_err_t ble_beacon_deinit(void) {
    ESP_LOGI(TAG, "Shutting down BLE Beacon driver...");
#if defined(ROLE_SENSOR)
    ble_gap_adv_stop();
#elif defined(ROLE_SINK)
    ble_gap_disc_cancel();
#endif

    int rc = nimble_port_stop();
    if (rc == 0) {
        nimble_port_deinit();
        ESP_LOGI(TAG, "NimBLE shut down successfully.");
    }
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

static esp_err_t ble_beacon_send_packet(const uint8_t *data, size_t len) {
#if defined(ROLE_SENSOR)
    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_NON;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min  = 32; 
    adv_params.itvl_max  = 32;

    s_tx_calls++;
    if (ble_gap_adv_active()) {
        s_was_active++;
        ble_gap_adv_stop();
    }

    ble_set_mfg_payload(data, len);

    s_last_start_us = esp_timer_get_time();
    int rc = ble_gap_adv_start(s_adv_handle, NULL, 25, &adv_params, ble_gap_event_handler, NULL);
    if (rc != 0) {
        s_start_err++;
        ESP_LOGW(TAG, "adv_start err rc=%d", rc);
        return ESP_FAIL;
    }

    if ((s_tx_calls % 50) == 0) {
        int64_t avg_dur = (s_adv_complete > 0) ? (s_sum_dur_us / s_adv_complete) : 0;
        ESP_LOGI(TAG, "[BEACON DIAG] calls=%lu was_active=%lu err=%lu complete=%lu avg_dur=%lld us",
                 s_tx_calls, s_was_active, s_start_err, s_adv_complete, avg_dur);
    }
    return ESP_OK;
#else
    return ESP_FAIL;
#endif
}

const net_driver_t ble_beacon_driver = {
    .tech              = TECH_BLE_BEACON,
    .name              = "BLE Beacon",
    .init              = ble_beacon_init,
    .deinit            = ble_beacon_deinit,
    .send_packet       = ble_beacon_send_packet,
};