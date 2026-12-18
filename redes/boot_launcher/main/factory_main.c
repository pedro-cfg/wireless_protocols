#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "cJSON.h"
#include "led_strip.h"

// #define ROLE_SINK
#define ROLE_SENSOR
// #define ROLE_REPEATER

static const char *TAG = "BOOT_LAUNCHER";

#define OTA_WIFI_SSID       "WIFI"
#define OTA_WIFI_PASS       "PASSWORD"
#define OTA_SERVER_BASE_URL "http://192.168.1.1:8080"
#define OTA_MANIFEST_URL    OTA_SERVER_BASE_URL "/manifest.json"

#if CONFIG_IDF_TARGET_ESP32S3
    #define LED_STRIP_GPIO   GPIO_NUM_48
#else
    #define LED_STRIP_GPIO   GPIO_NUM_8
#endif

static led_strip_handle_t s_led_strip = NULL;

static EventGroupHandle_t s_wifi_event_group = NULL;
static esp_netif_t *s_sta_netif = NULL;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1

static void led_init(void) {
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
    };
    led_strip_new_rmt_device(&strip_config, &rmt_config, &s_led_strip);
    led_strip_clear(s_led_strip);
}

static void led_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    if (s_led_strip) {
        led_strip_set_pixel(s_led_strip, 0, r, g, b);
        led_strip_refresh(s_led_strip);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_wifi_event_group) xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        if (s_wifi_event_group) xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static esp_err_t wifi_init_sta(void) {
    s_wifi_event_group = xEventGroupCreate();
    s_sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_wifi;
    esp_event_handler_instance_t instance_ip;
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_wifi);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_ip);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = OTA_WIFI_SSID,
            .password = OTA_WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .capable = true, .required = false },
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                          WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                          pdFALSE, pdFALSE, pdMS_TO_TICKS(8000));

    esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_ip);
    esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_wifi);

    return (bits & WIFI_CONNECTED_BIT) ? ESP_OK : ESP_FAIL;
}

static void wifi_stop_sta(void) {
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();
    if (s_sta_netif) {
        esp_netif_destroy(s_sta_netif);
        s_sta_netif = NULL;
    }
    if (s_wifi_event_group) {
        vEventGroupDelete(s_wifi_event_group);
        s_wifi_event_group = NULL;
    }
}

static void boot_into_experiment(const esp_partition_t *ota_part) {
    ESP_LOGI(TAG, "Starting experiment application in 'ota_0'...");
    led_set_rgb(0, 0, 0);
    wifi_stop_sta();

    esp_ota_set_boot_partition(ota_part);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

void app_main(void) {
    led_init();
    led_set_rgb(20, 20, 20); 

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    const esp_partition_t *ota_part = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
    if (!ota_part) {
        ESP_LOGE(TAG, "Partition ota_0 not found in layout!");
        return;
    }

    esp_app_desc_t current_app_info;
    bool has_valid_app = (esp_ota_get_partition_description(ota_part, &current_app_info) == ESP_OK);
    if (has_valid_app) {
        ESP_LOGI(TAG, "Installed version in experiment (ota_0): %s", current_app_info.version);
    } else {
        ESP_LOGW(TAG, "Partition ota_0 is empty or corrupted.");
    }

    if (wifi_init_sta() != ESP_OK) {
        ESP_LOGW(TAG, "Network unavailable. Skipping check...");
        if (has_valid_app) boot_into_experiment(ota_part);
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    char *buffer = malloc(1024);
    if (!buffer) {
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }
    memset(buffer, 0, 1024);

    esp_http_client_config_t http_cfg = { .url = OTA_MANIFEST_URL, .timeout_ms = 3000 };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    esp_err_t err = esp_http_client_open(client, 0);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA server unreachable.");
        esp_http_client_cleanup(client);
        free(buffer);
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }

    esp_http_client_fetch_headers(client);
    int read_len = esp_http_client_read_response(client, buffer, 1023);
    esp_http_client_cleanup(client);

    cJSON *json = (read_len > 0) ? cJSON_Parse(buffer) : NULL;
    free(buffer);

    if (!json) {
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }

    const cJSON *ver_item = cJSON_GetObjectItemCaseSensitive(json, "version");
    if (!cJSON_IsString(ver_item) || !ver_item->valuestring) {
        cJSON_Delete(json);
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }

    // Se já estiver na versão mais recente, pula direto para o experimento
    if (has_valid_app && strcmp(current_app_info.version, ver_item->valuestring) == 0) {
        ESP_LOGI(TAG, "Firmware is already at version %s.", ver_item->valuestring);
        cJSON_Delete(json);
        boot_into_experiment(ota_part);
        return;
    }

    const char *bin_key = "sensor_bin";
#if defined(ROLE_SINK)
    bin_key = "sink_bin";
#elif defined(ROLE_REPEATER)
    bin_key = "repeater_bin";
#endif

    const cJSON *bin_item = cJSON_GetObjectItemCaseSensitive(json, bin_key);
    if (!cJSON_IsString(bin_item) || !bin_item->valuestring) {
        cJSON_Delete(json);
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }

    char download_url[256];
    snprintf(download_url, sizeof(download_url), "%s%s", OTA_SERVER_BASE_URL, bin_item->valuestring);
    cJSON_Delete(json);

    ESP_LOGW(TAG, "Downloading new version [%s] from: %s", ver_item->valuestring, download_url);
    led_set_rgb(255, 50, 0);

    esp_http_client_config_t http_ota_cfg = {
        .url = download_url,
        .timeout_ms = 15000,
        .keep_alive_enable = true,
    };
    esp_http_client_handle_t ota_client = esp_http_client_init(&http_ota_cfg);
    if (esp_http_client_open(ota_client, 0) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open binary stream.");
        esp_http_client_cleanup(ota_client);
        led_set_rgb(0, 0, 0);
        if (has_valid_app) boot_into_experiment(ota_part);
        return;
    }

    esp_http_client_fetch_headers(ota_client);

    esp_ota_handle_t ota_handle = 0;
    err = esp_ota_begin(ota_part, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        esp_http_client_close(ota_client);
        esp_http_client_cleanup(ota_client);
        return;
    }

    char *data_buf = malloc(4096);
    int total_bytes = 0;
    while (1) {
        int read_bytes = esp_http_client_read(ota_client, data_buf, 4096);
        if (read_bytes < 0) {
            esp_ota_abort(ota_handle);
            free(data_buf);
            esp_http_client_close(ota_client);
            esp_http_client_cleanup(ota_client);
            return;
        } else if (read_bytes > 0) {
            esp_ota_write(ota_handle, (const void *)data_buf, read_bytes);
            total_bytes += read_bytes;
        } else {
            break;
        }
    }
    free(data_buf);
    esp_http_client_close(ota_client);
    esp_http_client_cleanup(ota_client);

    esp_ota_end(ota_handle);
    esp_ota_set_boot_partition(ota_part);

    ESP_LOGI(TAG, "Write completed: %d bytes in 'ota_0'.", total_bytes);

    led_set_rgb(255, 10, 120);
    wifi_stop_sta();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
