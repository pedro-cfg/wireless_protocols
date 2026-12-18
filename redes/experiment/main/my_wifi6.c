#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "driver/gpio.h"

#include "redes.h"
#include "my_wifi6.h"

#define WIFI6_SSID       "TESTBENCH_WIFI"
#define WIFI6_PASS       "12345678"
#define WIFI6_CHANNEL    BENCH_WIFI_CHANNEL
#define WIFI6_UDP_PORT   5005

#define SINK_AP_IP       "192.168.4.1"
#define SINK_AP_GW       "192.168.4.1"
#define SINK_AP_NETMASK  "255.255.255.0"

#if CONFIG_IDF_TARGET_ESP32C6
    #define BENCH_WIFI_PROTOCOLS (WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_11AX)
    #define BENCH_WIFI_TECH_NAME "Wi-Fi 6 AX"
#else
    #define BENCH_WIFI_PROTOCOLS (WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N)
    #define BENCH_WIFI_TECH_NAME "Wi-Fi 4 N"
#endif

static int s_sock_fd = -1;
static esp_netif_t *s_netif = NULL;
static volatile TaskHandle_t s_rx_task_handle = NULL;
static volatile bool s_rx_running = false;

#if defined(ROLE_SENSOR)
static EventGroupHandle_t s_wifi_event_group = NULL;
#define WIFI_CONNECTED_BIT BIT0

static esp_event_handler_instance_t s_wifi_handler_instance = NULL;
static esp_event_handler_instance_t s_ip_handler_instance = NULL;
static struct sockaddr_in s_dest_addr = {0};

static void wifi6_sta_event_handler(void* arg, esp_event_base_t event_base,
                                    int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_wifi_event_group) {
            xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }
        if (s_rx_running) {
            esp_wifi_connect();
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ESP_LOGI(TAG, "%s connected with static IP!", BENCH_WIFI_TECH_NAME);
        if (s_wifi_event_group) {
            xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }
    }
}
#endif

#if defined(ROLE_SINK)
static wifi_sta_list_t s_sta_list_cache = {0};
static int64_t s_last_sta_update_us = 0;

static int8_t get_rssi_for_node(uint16_t node_id, int64_t now_us) {
    if ((now_us - s_last_sta_update_us) >= 500000LL) {
        s_last_sta_update_us = now_us;
        if (esp_wifi_ap_get_sta_list(&s_sta_list_cache) != ESP_OK) {
            s_sta_list_cache.num = 0;
        }
    }

    if (s_sta_list_cache.num == 0) {
        return -127;
    }

    const uint8_t *target_mac = NULL;
    for (int i = 0; i < MAX_NODES; i++) {
        if (MAC_MAP[i].node_id == node_id) {
            target_mac = MAC_MAP[i].mac;
            break;
        }
    }

    if (target_mac != NULL) {
        for (int i = 0; i < s_sta_list_cache.num; i++) {
            if (memcmp(s_sta_list_cache.sta[i].mac, target_mac, ESP_NOW_ETH_ALEN) == 0) {
                return s_sta_list_cache.sta[i].rssi;
            }
        }
    }

    return -127;
}

static void wifi6_rx_task(void *pvParameter) {
    uint8_t rx_buffer[sizeof(test_packet_t) + 32];
    struct sockaddr_in client_addr;

    ESP_LOGI(TAG, "%s UDP RX task listening on port %d...", BENCH_WIFI_TECH_NAME, WIFI6_UDP_PORT);

    while (s_rx_running) {
        socklen_t addr_len = sizeof(client_addr);
        int len = recvfrom(s_sock_fd, rx_buffer, sizeof(rx_buffer), 0,
                           (struct sockaddr *)&client_addr, &addr_len);

        if (len == sizeof(test_packet_t)) {
            int64_t t_rx_complete_us = esp_timer_get_time();
            test_packet_t packet;
            memcpy(&packet, rx_buffer, sizeof(test_packet_t));

            int8_t rssi = get_rssi_for_node(packet.node_id, t_rx_complete_us);
            sink_handle_packet_rx(packet.node_id, packet.seq_num, rssi, t_rx_complete_us);
        } else if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            break;
        }
    }

    s_rx_task_handle = NULL;
    vTaskDelete(NULL);
}
#endif

static esp_err_t wifi6_driver_init(void) {
    ESP_LOGI(TAG, "Starting %s driver...", BENCH_WIFI_TECH_NAME);
    s_rx_running = true;

#if defined(ROLE_SINK)
    s_last_sta_update_us = 0;
    memset(&s_sta_list_cache, 0, sizeof(s_sta_list_cache));

    s_netif = esp_netif_create_default_wifi_ap();

    esp_netif_ip_info_t ip_info;
    inet_pton(AF_INET, SINK_AP_IP, &ip_info.ip);
    inet_pton(AF_INET, SINK_AP_GW, &ip_info.gw);
    inet_pton(AF_INET, SINK_AP_NETMASK, &ip_info.netmask);
    esp_netif_dhcps_stop(s_netif);
    esp_netif_set_ip_info(s_netif, &ip_info);
    esp_netif_dhcps_start(s_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

	wifi_country_t country = {
        .cc     = "BR",
        .schan  = 1,
        .nchan  = 13,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI6_SSID,
            .ssid_len = strlen(WIFI6_SSID),
            .channel = WIFI6_CHANNEL,
            .password = WIFI6_PASS,
            .max_connection = 15,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_AP, BENCH_WIFI_PROTOCOLS));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(BENCH_WIFI_TX_POWER_QDBM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    s_sock_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct timeval tv = {
        .tv_sec = 0,
        .tv_usec = 200000,
    };
    setsockopt(s_sock_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in server_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(WIFI6_UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    bind(s_sock_fd, (struct sockaddr *)&server_addr, sizeof(server_addr));

    xTaskCreate(wifi6_rx_task, "wifi6_rx", 6144, NULL, 6, (TaskHandle_t *)&s_rx_task_handle);

#elif defined(ROLE_SENSOR)
    s_wifi_event_group = xEventGroupCreate();
    s_netif = esp_netif_create_default_wifi_sta();

    esp_netif_dhcpc_stop(s_netif);
    char node_ip[16];
    snprintf(node_ip, sizeof(node_ip), "192.168.4.%u", 10 + self_node_id);

    esp_netif_ip_info_t ip_info;
    inet_pton(AF_INET, node_ip, &ip_info.ip);
    inet_pton(AF_INET, SINK_AP_GW, &ip_info.gw);
    inet_pton(AF_INET, SINK_AP_NETMASK, &ip_info.netmask);
    esp_netif_set_ip_info(s_netif, &ip_info);

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi6_sta_event_handler, NULL, &s_wifi_handler_instance));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi6_sta_event_handler, NULL, &s_ip_handler_instance));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

	wifi_country_t country = {
        .cc     = "BR",
        .schan  = 1,
        .nchan  = 13,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI6_SSID,
            .password = WIFI6_PASS,
            .channel = WIFI6_CHANNEL,
        },
    };

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, BENCH_WIFI_PROTOCOLS));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(BENCH_WIFI_TX_POWER_QDBM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_LOGI(TAG, "Waiting for association to %s AP...", BENCH_WIFI_TECH_NAME);
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(10000));

    memset(&s_dest_addr, 0, sizeof(s_dest_addr));
    s_dest_addr.sin_family = AF_INET;
    s_dest_addr.sin_port = htons(WIFI6_UDP_PORT);
    inet_pton(AF_INET, SINK_AP_IP, &s_dest_addr.sin_addr);

    s_sock_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
#endif

    ESP_LOGI(TAG, "%s ready for the experiment!", BENCH_WIFI_TECH_NAME);
    return ESP_OK;
}

static esp_err_t wifi6_driver_deinit(void) {
    ESP_LOGI(TAG, "Safely shutting down %s driver...", BENCH_WIFI_TECH_NAME);

    s_rx_running = false;

#if defined(ROLE_SINK)
    int wait_ms = 0;
    while (s_rx_task_handle != NULL && wait_ms < 1000) {
        vTaskDelay(pdMS_TO_TICKS(20));
        wait_ms += 20;
    }
#endif

    if (s_sock_fd >= 0) {
        close(s_sock_fd);
        s_sock_fd = -1;
    }

#if defined(ROLE_SENSOR)
    if (s_wifi_handler_instance) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, s_wifi_handler_instance);
        s_wifi_handler_instance = NULL;
    }
    if (s_ip_handler_instance) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, s_ip_handler_instance);
        s_ip_handler_instance = NULL;
    }
#endif

#if defined(ROLE_SINK) || defined(ROLE_SENSOR)
    esp_wifi_stop();
    esp_wifi_deinit();

    if (s_netif) {
        esp_wifi_clear_default_wifi_driver_and_handlers(s_netif);
        esp_netif_destroy(s_netif);
        s_netif = NULL;
    }
#endif

#if defined(ROLE_SENSOR)
    if (s_wifi_event_group) {
        vEventGroupDelete(s_wifi_event_group);
        s_wifi_event_group = NULL;
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(300));
    ESP_LOGI(TAG, "%s deinitialized successfully.", BENCH_WIFI_TECH_NAME);
    return ESP_OK;
}

static esp_err_t wifi6_driver_send_packet(const uint8_t *data, size_t len) {
#if defined(ROLE_SENSOR)
    if (s_sock_fd < 0) return ESP_FAIL;

    int err = sendto(s_sock_fd, data, len, 0, (struct sockaddr *)&s_dest_addr, sizeof(s_dest_addr));
    return (err < 0) ? ESP_FAIL : ESP_OK;
#else
    return ESP_FAIL;
#endif
}

const net_driver_t wifi6_driver = {
    .tech        = TECH_WIFI_RAW,
    .name        = BENCH_WIFI_TECH_NAME,
    .init        = wifi6_driver_init,
    .deinit      = wifi6_driver_deinit,
    .send_packet = wifi6_driver_send_packet,
};