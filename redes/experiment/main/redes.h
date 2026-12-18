#ifndef REDES_H
#define REDES_H

#include <stdint.h>
#include "esp_now.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

// #define ROLE_SENSOR
// #define ROLE_SINK
// #define ROLE_REPEATER

#define PAYLOAD_SIZE		2
#define MAX_SENSORS         35
#define MAX_REPEATERS       4
#define MAX_NODES           (MAX_SENSORS + MAX_REPEATERS)
#define CMD_START_EXPERIMENT 0xA1

#define BENCH_WIFI_CHANNEL       13
#define BENCH_WIFI_TX_POWER_QDBM 36             
#define BENCH_BLE_TX_POWER_LVL   ESP_PWR_LVL_P9 

#if CONFIG_IDF_TARGET_ESP32S3
    #define LED_STRIP_GPIO   GPIO_NUM_48
#else
    #define LED_STRIP_GPIO   GPIO_NUM_8
#endif

#if defined(ROLE_SENSOR)
	#define PROBE_GPIO      GPIO_NUM_4 
	#define TAG             "SENSOR"
	#define DEFAULT_NODE_ID  1
	#define MAX_TTL 5
	#define PACKET_PAYLOAD 	0xAA
#elif defined(ROLE_SINK)
	#define TAG             "SINK"
	#define NUM_LATENCY_CHANNELS 3
	#define LATENCY_INPUT_PINS  { GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7 }
	#define LATENCY_MAP_SIZE 	512
	#define USB_LOG_QUEUE_LEN  	512
	#define LATENCY_REF_NODES   { 1, 8, 15 }
	#define MESH_EXPECTED_NODES	19
	#define ACTIVE_SENSORS      15
#elif defined (ROLE_REPEATER)
	#define TAG             "REPEATER"
	#define MAX_TTL 5
#endif

typedef struct {
    uint8_t mac[ESP_NOW_ETH_ALEN];
    uint16_t node_id;
} mac_node_map_t;

extern const mac_node_map_t MAC_MAP[MAX_NODES];

#if defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
extern uint16_t self_node_id;
#endif

#if defined(ROLE_SENSOR) || defined (ROLE_REPEATER)

extern TaskHandle_t g_task_handle;

#elif defined(ROLE_SINK)

typedef struct {
    uint16_t node_id;
    uint32_t unique_rx;        
    uint32_t duplicate_rx;    
    uint32_t max_seq_num;   
    uint64_t rx_history_mask;  
    int32_t  sum_rssi;  
    int64_t  sum_rssi_sq;  
    uint32_t relayed_rx; 
    uint32_t sum_hops; 
    bool     is_active;  
} node_stats_t;

typedef struct {
    int64_t timestamp_us;
    uint32_t seq_num;
    bool valid;
} latency_entry_t;

typedef struct {
    uint16_t node_id;
    uint32_t seq_num;
    uint32_t latency_us;
    int8_t   rssi;
    int32_t  t_rel_ms;         
    uint8_t  hops;     
} usb_log_item_t;

void sink_handle_packet_rx_ex(uint16_t node_id, uint32_t seq_num, int8_t rssi, int64_t t_rx_us, uint8_t hops);

static inline void sink_handle_packet_rx(uint16_t node_id, uint32_t seq_num,
                                         int8_t rssi, int64_t t_rx_us) {
    sink_handle_packet_rx_ex(node_id, seq_num, rssi, t_rx_us, 0);
}

#endif

typedef enum {
    TECH_ESPNOW = 0,
    TECH_BLE_BEACON,
    TECH_WIFI_RAW,
    TECH_BLE_MESH,
#if CONFIG_SOC_IEEE802154_SUPPORTED
    TECH_ZIGBEE,
#endif
    TECH_MAX_COUNT
} net_technology_t;

typedef struct {
    net_technology_t tech;
    const char *name;
    esp_err_t (*init)(void);
    esp_err_t (*deinit)(void);
    esp_err_t (*send_packet)(const uint8_t *data, size_t len);
} net_driver_t;

typedef struct __attribute__((packed)) {
    uint16_t node_id;
    uint32_t seq_num;
    uint8_t  payload[PAYLOAD_SIZE];
} test_packet_t;

_Static_assert(sizeof(test_packet_t) == 8, "Payload must be exactly 8 bytes");


typedef struct __attribute__((packed)) {
    uint8_t  cmd;    
    uint8_t  ttl;    
} ctrl_start_packet_t;

extern const net_driver_t* g_net_drivers[TECH_MAX_COUNT];
extern volatile bool experiment_active;

void board_led_init(void);
void board_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);

#ifdef __cplusplus
}
#endif

#endif