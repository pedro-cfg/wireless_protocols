#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_random.h"
#include "esp_coexist.h"
#include "esp_phy_init.h"

#include "redes.h"
#include "my_esp_now.h"

static const uint8_t s_broadcast_mac[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

#if defined(ROLE_SENSOR) || defined(ROLE_REPEATER)

void espnow_unregister_rx(void) {
    esp_err_t err = esp_now_unregister_recv_cb();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Warm-up complete: RX callback unregistered (CPU freed for TX)");
    } else {
        ESP_LOGW(TAG, "Warning while unregistering recv_cb: %d", err);
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    if (len == sizeof(ctrl_start_packet_t)) {
        ctrl_start_packet_t ctrl;
        memcpy(&ctrl, data, sizeof(ctrl_start_packet_t));

        if (ctrl.cmd == CMD_START_EXPERIMENT && !experiment_active) {
            experiment_active = true;

            if (ctrl.ttl < MAX_TTL) {
                ctrl.ttl++;
                esp_now_send(s_broadcast_mac, (uint8_t *)&ctrl, sizeof(ctrl));
            }

            if (g_task_handle) {
                xTaskNotifyGive(g_task_handle);
            }
        }
    }
}

#elif defined(ROLE_SINK)

void send_flood_start_packet(void) {
    ctrl_start_packet_t start_pkt = {
        .cmd = CMD_START_EXPERIMENT,
        .ttl = 0,
    };
    esp_now_send(s_broadcast_mac, (uint8_t *)&start_pkt, sizeof(start_pkt));
	ESP_LOGI("SINK", "Start trigger sent! Starting timed stages...");
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
	int64_t t_rx_complete_us = esp_timer_get_time();

	if (!experiment_active) return; 

    if (len == sizeof(test_packet_t)) {
        test_packet_t packet;
        memcpy(&packet, data, sizeof(test_packet_t));

        int8_t rssi = recv_info->rx_ctrl->rssi;

		sink_handle_packet_rx(packet.node_id, packet.seq_num, rssi, t_rx_complete_us);
    } else {
        ESP_LOGW(TAG, "Unexpected packet size: %d bytes", len);
    }
}

#endif

static esp_err_t espnow_driver_init(void) {
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&cfg));
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(BENCH_WIFI_TX_POWER_QDBM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

	wifi_country_t country = {
        .cc     = "BR",
        .schan  = 1,
        .nchan  = 13,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    ESP_ERROR_CHECK(esp_wifi_set_channel(BENCH_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

	ESP_ERROR_CHECK(esp_now_init());
	ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));

	esp_now_peer_info_t peer_info = {0};
	memcpy(peer_info.peer_addr, s_broadcast_mac, ESP_NOW_ETH_ALEN);
	peer_info.channel = BENCH_WIFI_CHANNEL;
	peer_info.ifidx = WIFI_IF_STA;
	peer_info.encrypt = false;
	ESP_ERROR_CHECK(esp_now_add_peer(&peer_info));

	esp_now_rate_config_t rate_cfg = {
		.phymode = WIFI_PHY_MODE_11B,
		.rate    = WIFI_PHY_RATE_1M_L,
		.ersu    = false,
		.dcm     = false
	};
	ESP_ERROR_CHECK(esp_now_set_peer_rate_config(s_broadcast_mac, &rate_cfg));

	ESP_LOGI(TAG, "ESP-NOW initialized: Channel 13, 1 Mbps (802.11b)");
	return ESP_OK;
}

static esp_err_t espnow_driver_deinit(void) {
    ESP_LOGI(TAG, "Shutting down ESP-NOW driver...");
    esp_now_unregister_recv_cb();
    esp_now_deinit();
    esp_wifi_stop();
    esp_wifi_deinit();

    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

static esp_err_t espnow_driver_send_packet(const uint8_t *data, size_t len) {
    return esp_now_send(s_broadcast_mac, data, len);
}

const net_driver_t espnow_driver = {
	.tech 				= TECH_ESPNOW,
	.name 				= "ESP NOW",
	.init 				= espnow_driver_init,
	.deinit 			= espnow_driver_deinit,
	.send_packet 		= espnow_driver_send_packet,
};