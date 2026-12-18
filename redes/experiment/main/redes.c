#include <stdio.h>
#include <stdarg.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "driver/usb_serial_jtag.h"
#include "led_strip.h"
#include "esp_random.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"

#include "redes.h"
#include "my_esp_now.h"
#include "my_ble_beacon.h"
#include "my_wifi6.h"
#include "my_ble_mesh.h"
#include "poisson_seeds.h"

#if CONFIG_SOC_IEEE802154_SUPPORTED
#include "my_zigbee.h"
#endif

const mac_node_map_t MAC_MAP[MAX_NODES] = {
	//Sensors
    { {0x7C, 0x0C, 0x5F, 0x5A, 0x2F, 0xE4}, 1 },
    { {0x7C, 0x0C, 0x5F, 0x59, 0x76, 0xF0}, 2 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x6B, 0x8C}, 3 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x80, 0xE0}, 4 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x36, 0x48}, 5 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xD5, 0xFC}, 6 },
    { {0xB8, 0x1F, 0x3F, 0xCF, 0xAD, 0x44}, 7 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x7C, 0xF4}, 8 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x8A, 0x5C}, 9 },
    { {0x7C, 0x0C, 0x5F, 0x56, 0x96, 0x48}, 10 },
    { {0xB8, 0x1F, 0x3F, 0xCF, 0x96, 0xBC}, 11 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x4B, 0xE8}, 12 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xCF, 0xB8}, 13 },
    { {0x7C, 0x0C, 0x5F, 0x59, 0xC2, 0x34}, 14 },
    { {0x7C, 0x0C, 0x5F, 0x56, 0x84, 0x00}, 15 },
    { {0x7C, 0x0C, 0x5F, 0x58, 0xAD, 0x68}, 16 },
    { {0x98, 0xC3, 0x77, 0xA0, 0x40, 0x7C}, 17 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x7E, 0x64}, 18 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xE6, 0x88}, 19 },
    { {0x98, 0xC3, 0x77, 0xB5, 0x18, 0xD0}, 20 },
    { {0x7C, 0x0C, 0x5F, 0x57, 0x51, 0x9C}, 21 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xE7, 0xCC}, 22 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xD0, 0x18}, 23 },
    { {0x98, 0xC3, 0x77, 0xB5, 0xD2, 0x2C}, 24 },
    { {0xB8, 0x1F, 0x3F, 0xCF, 0xAE, 0x7C}, 25 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x31, 0xDC}, 26 },
    { {0x7C, 0x0C, 0x5F, 0x57, 0x7A, 0x7C}, 27 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x98, 0xF0}, 28 },
    { {0x7C, 0x0C, 0x5F, 0x5A, 0x6D, 0xEC}, 29 },
    { {0x7C, 0x0C, 0x5F, 0x56, 0x89, 0xCC}, 30 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x33, 0x08}, 31 },
    { {0x98, 0xC3, 0x77, 0xB3, 0xCF, 0xD0}, 32 },
    { {0x7C, 0x0C, 0x5F, 0x5A, 0x33, 0x1C}, 33 },
    { {0x98, 0xC3, 0x77, 0xB5, 0x27, 0xF0}, 34 },
    { {0x7C, 0x0C, 0x5F, 0x5A, 0x66, 0xD8}, 35 },
	
	//Relays
    { {0x7C, 0x0C, 0x5F, 0x58, 0xA3, 0x34}, 101 },
    { {0x98, 0xC3, 0x77, 0xB4, 0x31, 0xE0}, 102 },
    { {0x7C, 0x0C, 0x5F, 0x5A, 0x64, 0x4C}, 103 },
    { {0x7C, 0x0C, 0x5F, 0x59, 0xB6, 0x68}, 104 },
};

#if defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
uint16_t self_node_id = 0;
TaskHandle_t g_task_handle = NULL;

static uint16_t get_self_node_id(void) {
	   uint8_t self_mac[ESP_NOW_ETH_ALEN] = {0};

	   esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, self_mac);
	   if (err != ESP_OK) {
	       ESP_LOGE(TAG, "Failed to get local MAC address: %d", err);
	       return 0;
	   }

	   self_node_id = 0;
	for (size_t i = 0; i < sizeof(MAC_MAP) / sizeof(MAC_MAP[0]); i++) {
	       if (memcmp(MAC_MAP[i].mac, self_mac, ESP_NOW_ETH_ALEN) == 0) {
	           self_node_id = MAC_MAP[i].node_id;
	       }
	   }

	   if (self_node_id != 0) {
	       ESP_LOGI(TAG, "Identified with Node ID: %u", self_node_id);
	   } else {
	       ESP_LOGW(TAG, "MAC not found in MAC_MAP! Using default ID (0)");
	   }

	   return self_node_id;
}

#endif

#if defined(ROLE_SENSOR)

volatile bool g_is_transmitting = false;

void led_blink_task(void *pvParameter) {
    while (1) {
		if(experiment_active) {
			if (g_is_transmitting) {
				board_led_set_rgb(0, 30, 0);
				vTaskDelay(pdMS_TO_TICKS(100));
				board_led_set_rgb(0, 0, 0);
				vTaskDelay(pdMS_TO_TICKS(100));
			} else {
				board_led_set_rgb(0, 30, 0);
				vTaskDelay(pdMS_TO_TICKS(500));
			}
		}
		else {
			vTaskDelay(pdMS_TO_TICKS(500));
		}
    }
}

void tx_task(void *pvParameter) {
    const uint32_t total_ms   = STAGE_DURATION_S * 1000;
    const uint32_t warmup_ms  = (uint32_t)(total_ms * 0.15f);

    test_packet_t packet = {
        .seq_num = 0,
        .node_id = self_node_id
    };
    memset(packet.payload, PACKET_PAYLOAD, sizeof(packet.payload));

    ESP_LOGI("SENSOR", "Waiting for START signal from SINK...");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	board_led_set_rgb(0, 30, 0);
	vTaskDelay(pdMS_TO_TICKS(500));

    for (int t = 0; t < TECH_MAX_COUNT; t++) {
        const net_driver_t *driver = g_net_drivers[t];
        if (driver == NULL) continue;

		// if (driver->tech == TECH_ESPNOW) {
		// 	driver->deinit();
		// 	vTaskDelay(pdMS_TO_TICKS(500));
		// }
		// if (t != 1) continue;

        if (t > 0 && driver->init) {
            driver->init();
        }

        ESP_LOGI(TAG, "==================================================");
        ESP_LOGI(TAG, "STARTING TECHNOLOGY: %s", driver->name);
        ESP_LOGI(TAG, "==================================================");

        for (int stage = 0; stage < POISSON_NUM_STAGES; stage++) {
			uint32_t pps = POISSON_RATES[driver->tech][stage];
			uint32_t total_packets = POISSON_PACKET_COUNTS[driver->tech][stage];

            int64_t stage_start_us  = esp_timer_get_time();
            int64_t active_start_us = stage_start_us + (int64_t)warmup_ms * 1000LL;
            int64_t active_end_us   = active_start_us + (int64_t)POISSON_WINDOW_MS * 1000LL;
            int64_t stage_end_us    = stage_start_us + (int64_t)total_ms * 1000LL;

            poisson_prng_t prng;
			poisson_init(&prng, (uint8_t)driver->tech, (uint8_t)self_node_id, (uint8_t)stage);

            packet.seq_num = 0;
            uint32_t current_seq = 0;

            ESP_LOGI(TAG, "=== STARTING STAGE %d/%d: %" PRIu32 " pkt/s ===",
                     stage + 1, POISSON_NUM_STAGES, pps);

            int64_t now_us = esp_timer_get_time();
            if (active_start_us > now_us) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((active_start_us - now_us) / 1000LL)));
            }

            if (stage == 0 && driver->tech == TECH_ESPNOW) {
                espnow_unregister_rx();
            }

            ESP_LOGI(TAG, "Phase 2/3: Transmission started! Expected packets: %" PRIu32, total_packets);
            int64_t next_tx_us = esp_timer_get_time();
            g_is_transmitting = true;

            while (current_seq < total_packets && esp_timer_get_time() < active_end_us) {
				packet.seq_num = current_seq;

				gpio_set_level(PROBE_GPIO, 1);
				esp_rom_delay_us(100);
				gpio_set_level(PROBE_GPIO, 0);

				driver->send_packet((uint8_t *)&packet, sizeof(packet));

                uint16_t delay_ms = poisson_next_interval_ms(&prng, (float)pps);
                next_tx_us += (int64_t)delay_ms * 1000LL;

                now_us = esp_timer_get_time();
                if (next_tx_us > now_us) {
                    int64_t sleep_us = (next_tx_us < active_end_us ? next_tx_us : active_end_us) - now_us;
					if (sleep_us >= 1000) {
						vTaskDelay(pdMS_TO_TICKS((uint32_t)(sleep_us / 1000LL)));
					} else if (sleep_us > 0) {
						esp_rom_delay_us((uint32_t)sleep_us);
					}
                }
                current_seq++;
            }

            g_is_transmitting = false;

            now_us = esp_timer_get_time();
            uint32_t rem_cooldown_ms = (stage_end_us > now_us)
                                       ? (uint32_t)((stage_end_us - now_us) / 1000LL)
                                       : 0;

            ESP_LOGI(TAG, "Phase 3/3: Transmission ended (Sent: %" PRIu32 "/%" PRIu32 "). Cooldown of %" PRIu32 " ms...",
                     current_seq, total_packets, rem_cooldown_ms);

            if (rem_cooldown_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(rem_cooldown_ms));
            }
        }

        if (driver->deinit) {
            driver->deinit();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    ESP_LOGI(TAG, "Experiment finished on sensor.");
    experiment_active = false;
    vTaskDelay(pdMS_TO_TICKS(500));
    board_led_set_rgb(0, 0, 0);

    vTaskDelete(NULL);
}

#elif defined(ROLE_SINK)

static const gpio_num_t s_lat_pins[NUM_LATENCY_CHANNELS] = LATENCY_INPUT_PINS;
static const uint16_t   s_lat_ref_nodes[NUM_LATENCY_CHANNELS] = LATENCY_REF_NODES;

latency_entry_t g_lat_table[NUM_LATENCY_CHANNELS][LATENCY_MAP_SIZE] = {0};
node_stats_t node_stats_table[MAX_NODES] = {0};
volatile uint32_t g_isr_seq_counter[NUM_LATENCY_CHANNELS] = {0};

static volatile int64_t s_rise_us[NUM_LATENCY_CHANNELS] = {0};
static volatile bool    s_in_pulse[NUM_LATENCY_CHANNELS] = {0};
static volatile int64_t s_last_valid_us[NUM_LATENCY_CHANNELS] = {0};

static volatile int64_t  s_stage_active_start_us = 0;
static volatile uint32_t s_usb_log_drops = 0;

QueueHandle_t g_usb_log_queue = NULL;

static void send_usb_marker(const char *fmt, ...) {
    char buf[64];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len > 0) {
        usb_serial_jtag_write_bytes(buf, len, pdMS_TO_TICKS(50));
    }
}

static void usb_telemetry_init(void) {
    usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
        .tx_buffer_size = 4096,
        .rx_buffer_size = 256,
    };

    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_serial_jtag_config));

    g_usb_log_queue = xQueueCreate(USB_LOG_QUEUE_LEN, sizeof(usb_log_item_t));
}

static void IRAM_ATTR gpio_latency_isr_handler(void *arg) {
    if (!experiment_active) return;

    int64_t now = esp_timer_get_time();
    uint32_t ch = (uint32_t)(uintptr_t)arg;
    int level = gpio_get_level(s_lat_pins[ch]);

    if (level == 1) {
        s_rise_us[ch] = now;
        s_in_pulse[ch] = true;
    } else if (s_in_pulse[ch]) {
        s_in_pulse[ch] = false;
        int64_t width_us = now - s_rise_us[ch];

		if (width_us >= 70 && width_us <= 600 && (now - s_last_valid_us[ch]) >= 250) {
            s_last_valid_us[ch] = now;
            uint32_t seq = g_isr_seq_counter[ch]++;
            uint32_t idx = seq & (LATENCY_MAP_SIZE - 1);
            g_lat_table[ch][idx].timestamp_us = now; 
            g_lat_table[ch][idx].seq_num = seq;
            g_lat_table[ch][idx].valid = true;
        }
    }
}

static void latency_gpio_init(void) {
    uint64_t pin_mask = 0;
    for (int ch = 0; ch < NUM_LATENCY_CHANNELS; ch++) {
        pin_mask |= (1ULL << s_lat_pins[ch]);
    }

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    for (uint32_t ch = 0; ch < NUM_LATENCY_CHANNELS; ch++) {
        ESP_ERROR_CHECK(gpio_isr_handler_add(s_lat_pins[ch], gpio_latency_isr_handler, (void *)(uintptr_t)ch));
    }
}

void usb_logger_task(void *pvParameter) {
    usb_log_item_t item;
    char line_buf[96];

    while (1) {
        if (xQueueReceive(g_usb_log_queue, &item, portMAX_DELAY) == pdTRUE) {
            int len = snprintf(line_buf, sizeof(line_buf),
                               "L,%u,%" PRIu32 ",%" PRIu32 ",%d,%" PRId32 ",%u\r\n",
                               item.node_id, item.seq_num, item.latency_us,
                               (int)item.rssi, item.t_rel_ms, (unsigned)item.hops);

            if (len > 0) {
                usb_serial_jtag_write_bytes(line_buf, len, pdMS_TO_TICKS(10));
            }
        }
    }
}

void sink_handle_packet_rx_ex(uint16_t node_id, uint32_t seq_num, int8_t rssi,
                              int64_t t_rx_us, uint8_t hops) {
    if (!experiment_active) return;

    int lat_ch = -1;
    for (int ch = 0; ch < NUM_LATENCY_CHANNELS; ch++) {
        if (s_lat_ref_nodes[ch] == node_id) {
            lat_ch = ch;
            break;
        }
    }

    if (lat_ch >= 0) {
        if (seq_num >= g_isr_seq_counter[lat_ch]) {
            g_isr_seq_counter[lat_ch] = seq_num + 1;
        } else {
            uint32_t idx = seq_num & (LATENCY_MAP_SIZE - 1);
            if (g_lat_table[lat_ch][idx].valid && g_lat_table[lat_ch][idx].seq_num == seq_num) {
                int64_t t_tx = g_lat_table[lat_ch][idx].timestamp_us;
                if (t_rx_us >= t_tx) {
                    uint32_t latency_us = (uint32_t)(t_rx_us - t_tx);
                    if (g_usb_log_queue) {
                        usb_log_item_t item = {
                            .node_id    = node_id,
                            .seq_num    = seq_num,
                            .latency_us = latency_us,
                            .rssi       = rssi,
                            .t_rel_ms   = (int32_t)((t_rx_us - s_stage_active_start_us) / 1000LL),
                            .hops       = hops,
                        };
                        if (xQueueSend(g_usb_log_queue, &item, 0) != pdTRUE) {
                            s_usb_log_drops++;
                        }
                    }
                }
                g_lat_table[lat_ch][idx].valid = false;
            }
        }
    }

    if (node_id > 0 && node_id <= MAX_NODES) {
        node_stats_t *s = &node_stats_table[node_id - 1];
        bool is_new_unique = false;

        if (!s->is_active) {
            s->node_id = node_id;
            s->max_seq_num = seq_num;
            s->unique_rx = 0;
            s->duplicate_rx = 0;
            s->rx_history_mask = 1ULL;
            s->is_active = true;
            is_new_unique = true;
        } else if (seq_num > s->max_seq_num) {
            uint32_t diff = seq_num - s->max_seq_num;
            s->rx_history_mask = (diff >= 64) ? 0ULL : (s->rx_history_mask << diff);
            s->rx_history_mask |= 1ULL;
            s->max_seq_num = seq_num;
            is_new_unique = true;
        } else {
            uint32_t diff = s->max_seq_num - seq_num;
            if (diff < 64 && (s->rx_history_mask & (1ULL << diff)) == 0) {
                s->rx_history_mask |= (1ULL << diff);
                is_new_unique = true;
            } else {
                s->duplicate_rx++;
            }
        }

        if (is_new_unique) {
            s->unique_rx++;
            s->sum_rssi += rssi;
            s->sum_rssi_sq += (int64_t)rssi * (int64_t)rssi;
            if (hops > 0) {
                s->relayed_rx++;
                s->sum_hops += hops;
            }
        }
    }
}

void sink_supervisor_task(void *pvParameter) {
    vTaskDelay(pdMS_TO_TICKS(5000));
    board_led_set_rgb(30, 0, 0);

    ESP_LOGI(TAG, "Experiment started.");

    for (int t = 0; t < TECH_MAX_COUNT; t++) {
        const net_driver_t *driver = g_net_drivers[t];
        if (driver == NULL) continue;

		if (driver->tech == TECH_ESPNOW) {
			send_flood_start_packet();
			vTaskDelay(pdMS_TO_TICKS(500));
			// driver->deinit();
			// vTaskDelay(pdMS_TO_TICKS(500));
		}
		// if (t != 1) continue;

        if (t > 0 && driver->init) {
            driver->init();
        }

        send_usb_marker("M,TECH,%s\r\n", driver->name);
        ESP_LOGI(TAG, "Starting technology sequence: %s. Each stage lasts %d seconds...", 
                 driver->name, STAGE_DURATION_S);

		const uint32_t total_ms     = STAGE_DURATION_S * 1000;
        const uint32_t warmup_ms    = (uint32_t)(total_ms * 0.15f);
        const uint32_t cooldown_ms  = total_ms - warmup_ms - POISSON_WINDOW_MS;
        const uint32_t pre_grace_ms = (warmup_ms > 3000) ? 3000 : warmup_ms;
        const uint32_t post_grace_ms = (cooldown_ms > 3000) ? 3000 : cooldown_ms;

        for (int stage = 0; stage < POISSON_NUM_STAGES; stage++) {
            uint32_t pps = POISSON_RATES[driver->tech][stage];
            uint32_t expected_pkts = POISSON_PACKET_COUNTS[driver->tech][stage];

            int64_t stage_start_us = esp_timer_get_time();
			s_stage_active_start_us = stage_start_us + (int64_t)warmup_ms * 1000LL;
			s_usb_log_drops = 0;

            int64_t rx_open_us     = stage_start_us + (int64_t)(warmup_ms - pre_grace_ms) * 1000LL;
            int64_t rx_close_us    = stage_start_us + (int64_t)(warmup_ms + POISSON_WINDOW_MS + post_grace_ms) * 1000LL;
            int64_t stage_end_us   = stage_start_us + (int64_t)total_ms * 1000LL;

            experiment_active = false;
            send_usb_marker("M,START,%lu\r\n", pps);
            ESP_LOGI(TAG, "Stage %lu pps started (silent warmup)...", pps);

            int64_t now_us = esp_timer_get_time();
            if (rx_open_us > now_us) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((rx_open_us - now_us) / 1000LL)));
            }

            memset(node_stats_table, 0, sizeof(node_stats_table));
            memset(g_lat_table, 0, sizeof(g_lat_table));
            memset((void *)g_isr_seq_counter, 0, sizeof(g_isr_seq_counter));
            memset((void *)s_rise_us, 0, sizeof(s_rise_us));
            memset((void *)s_in_pulse, 0, sizeof(s_in_pulse));
            memset((void *)s_last_valid_us, 0, sizeof(s_last_valid_us));

            experiment_active = true;

            now_us = esp_timer_get_time();
            if (rx_close_us > now_us) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((rx_close_us - now_us) / 1000LL)));
            }

            experiment_active = false;

            while (g_usb_log_queue && uxQueueMessagesWaiting(g_usb_log_queue) > 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }

            if (s_usb_log_drops > 0) {
				ESP_LOGW(TAG, "Stage %lu pps: %" PRIu32 " L samples dropped due to full USB queue", pps, s_usb_log_drops);
			}

			char line_buf[128];
			for (int i = 0; i < MAX_NODES; i++) {
				node_stats_t *s = &node_stats_table[i];
				if (i < ACTIVE_SENSORS || s->is_active) {
					uint16_t nid  = s->is_active ? s->node_id : (uint16_t)(i + 1);
					uint32_t rx   = s->unique_rx;
					uint32_t lost = (expected_pkts > rx) ? (expected_pkts - rx) : 0;
					float pdr     = (expected_pkts > 0) ? ((float)rx / (float)expected_pkts) * 100.0f : 100.0f;

					float avg_rssi = 0.0f;
					float std_rssi = 0.0f;
					float avg_hops = 0.0f;
					if (rx > 0) {
						avg_rssi = (float)s->sum_rssi / (float)rx;
						float mean_sq = (float)s->sum_rssi_sq / (float)rx;
						float var = mean_sq - (avg_rssi * avg_rssi);
						std_rssi = (var > 0.0f) ? sqrtf(var) : 0.0f;
						avg_hops = (float)s->sum_hops / (float)rx;
					}

					int len = snprintf(line_buf, sizeof(line_buf),
									   "R,%u,%" PRIu32 ",%" PRIu32 ",%.4f,%.2f,%.2f,%" PRIu32 ",%" PRIu32 ",%.3f\r\n",
									   nid, rx, lost, pdr, avg_rssi, std_rssi,
									   s->duplicate_rx, s->relayed_rx, avg_hops);

					if (len > 0) {
						usb_serial_jtag_write_bytes(line_buf, len, pdMS_TO_TICKS(10));
					}
				}
			}

            now_us = esp_timer_get_time();
            if (stage_end_us > now_us) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((stage_end_us - now_us) / 1000LL)));
            }
        }

        if (driver->deinit) {
            driver->deinit();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    send_usb_marker("M,FINISHED\r\n");
    ESP_LOGI(TAG, "Experiment completed!");

    board_led_set_rgb(0, 0, 0);
    vTaskDelete(NULL);
}

#elif defined(ROLE_REPEATER)

void repeater_task(void *pvParameter) {
    const uint32_t total_ms     = STAGE_DURATION_S * 1000;
    const uint32_t warmup_ms    = (uint32_t)(total_ms * 0.15f);
    const uint32_t active_ms    = (uint32_t)(total_ms * 0.70f);
    const uint32_t cooldown_ms  = total_ms - warmup_ms - active_ms;

    ESP_LOGI("REPEATER", "Waiting for START signal from SINK...");
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); 
	vTaskDelay(pdMS_TO_TICKS(500));
	
    board_led_set_rgb(0, 0, 30);

    for (int t = 0; t < TECH_MAX_COUNT; t++) {
        const net_driver_t *driver = g_net_drivers[t];
        if (driver == NULL) continue;

		// if (driver->tech == TECH_ESPNOW) {
		// 	driver->deinit();
		// 	vTaskDelay(pdMS_TO_TICKS(500));
		// }
		// if (t != 1) continue;

        if (t > 0 && driver->init) {
            driver->init();
        }

        ESP_LOGI("REPEATER", "==================================================");
        ESP_LOGI("REPEATER", "ACTIVE TECHNOLOGY: %s (PASSIVE / RELAY MODE)", driver->name);
        ESP_LOGI("REPEATER", "==================================================");

        for (int stage = 0; stage < POISSON_NUM_STAGES; stage++) {
			uint32_t pps = POISSON_RATES[driver->tech][stage];
            ESP_LOGI("REPEATER", "=== STAGE %d/%d (%lu pps) ===", stage + 1, POISSON_NUM_STAGES, pps);

            vTaskDelay(pdMS_TO_TICKS(warmup_ms));

            ESP_LOGI("REPEATER", "Waiting for active window of %" PRIu32 " ms...", active_ms);
            vTaskDelay(pdMS_TO_TICKS(active_ms));

            vTaskDelay(pdMS_TO_TICKS(cooldown_ms));
        }

        if (driver->deinit) {
            driver->deinit();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    ESP_LOGI("REPEATER", "Experiment finished on Repeater.");
    experiment_active = false;

	board_led_set_rgb(0, 0, 0);
    vTaskDelete(NULL);
}

#endif

static led_strip_handle_t s_led_strip = NULL;
volatile bool experiment_active = false;

const net_driver_t* g_net_drivers[TECH_MAX_COUNT] = {
    [TECH_ESPNOW]     = &espnow_driver,
    [TECH_BLE_BEACON] = &ble_beacon_driver,
    [TECH_WIFI_RAW]   = &wifi6_driver,
    [TECH_BLE_MESH]   = &ble_mesh_driver,
#if CONFIG_SOC_IEEE802154_SUPPORTED
    [TECH_ZIGBEE]     = &zigbee_driver,
#endif
};

void board_led_init(void) {
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = 1, 
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false,
        }
    };

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, 
        .flags = {
            .with_dma = false,
        }
    };

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &s_led_strip));
    led_strip_clear(s_led_strip);
}

void board_led_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    if (s_led_strip) {
        led_strip_set_pixel(s_led_strip, 0, r, g, b);
        led_strip_refresh(s_led_strip);
    }
}

void app_main(void) {

	const esp_partition_t *factory_part = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (factory_part) {
        esp_ota_set_boot_partition(factory_part);
    }

    board_led_init();

#if defined(ROLE_SENSOR)
    gpio_reset_pin(PROBE_GPIO);
    gpio_set_direction(PROBE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(PROBE_GPIO, 0);
    board_led_set_rgb(20, 15, 0);
#elif defined(ROLE_SINK)
    latency_gpio_init();
    usb_telemetry_init();
    board_led_set_rgb(0, 0, 0);
#elif defined(ROLE_REPEATER)
    board_led_set_rgb(0, 20, 10);
#endif

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

#if defined(ROLE_SENSOR)
    board_led_set_rgb(20, 15, 0);
#elif defined(ROLE_SINK)
    board_led_set_rgb(0, 0, 0);
#elif defined(ROLE_REPEATER)
    board_led_set_rgb(0, 20, 10);
#endif

    if (g_net_drivers[0] && g_net_drivers[0]->init) {
        g_net_drivers[0]->init();
    }

#if defined(ROLE_SENSOR)
    xTaskCreate(led_blink_task, "led_blink", 2048, NULL, 1, NULL);
    ESP_LOGI(TAG, "Starting in SENSOR (TX) mode");
    get_self_node_id();
    xTaskCreate(tx_task, "tx_task", 8192, NULL, 5, &g_task_handle);
#elif defined(ROLE_SINK)
    ESP_LOGI(TAG, "Starting in SINK (RX) mode - Waiting for packets...");
    xTaskCreate(usb_logger_task, "usb_logger", 3072, NULL, 1, NULL);
    xTaskCreate(sink_supervisor_task, "sink_supervisor", 8192, NULL, 5, NULL);
#elif defined(ROLE_REPEATER)
    ESP_LOGI(TAG, "Starting in REPEATER mode");
    get_self_node_id();
    xTaskCreate(repeater_task, "repeater_task", 8192, NULL, 5, &g_task_handle);
#endif
}