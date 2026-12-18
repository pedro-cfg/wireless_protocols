#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_bt.h"

#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_generic_model_api.h"

#include "ble_mesh_example_init.h"
#include "redes.h"
#include "my_ble_mesh.h"

#define TAG_MESH "BLE_MESH"

#define CID_ESP              0x02E5
#define VENDOR_MODEL_ID      0x0000

#define ESP_BLE_MESH_VND_MODEL_OP_SEND    ESP_BLE_MESH_MODEL_OP_3(0xC0, CID_ESP)
#define ESP_BLE_MESH_VND_MODEL_OP_STATUS  ESP_BLE_MESH_MODEL_OP_3(0xC1, CID_ESP)

#define PROV_OWN_ADDR        0x0001
#define PROV_START_ADDR      0x0005
#define MSG_SEND_TTL         3
#define MSG_TIMEOUT          0
#define MSG_ROLE             ROLE_PROVISIONER
#define COMP_DATA_PAGE_0     0x00

#define APP_KEY_IDX          0x0000
#define APP_KEY_OCTET        0x12

static bool s_mesh_initialized = false;
static SemaphoreHandle_t s_mesh_ready_sem = NULL;

static uint8_t dev_uuid[16];

#if defined(ROLE_SINK)
#define EXPECTED_NODES MESH_EXPECTED_NODES
static int s_nodes_bound_count = 0;
static volatile bool s_prov_busy = false;
static volatile bool s_prov_phys_done = false;
static uint16_t s_pending_cfg_unicast = ESP_BLE_MESH_ADDR_UNASSIGNED;
static uint8_t s_active_prov_uuid[16] = {0};
static esp_timer_handle_t s_next_prov_timer = NULL;

typedef struct {
    uint8_t  uuid[16];
    uint16_t unicast;
    uint8_t  elem_num;
    uint8_t  onoff;
} esp_ble_mesh_node_info_t;

typedef struct {
    uint8_t  uuid[16];
    uint8_t  addr[BD_ADDR_LEN];
    esp_ble_mesh_addr_type_t addr_type;
    uint16_t oob_info;
    esp_ble_mesh_prov_bearer_t bearer;
    bool     used;
    bool     done;
} pending_prov_dev_t;

static esp_ble_mesh_node_info_t nodes[CONFIG_BLE_MESH_MAX_PROV_NODES] = {0};
static pending_prov_dev_t s_prov_queue[CONFIG_BLE_MESH_MAX_PROV_NODES] = {0};

static struct esp_ble_mesh_key {
    uint16_t net_idx;
    uint16_t app_idx;
    uint8_t  app_key[16];
} prov_key;

static esp_ble_mesh_client_t config_client;
#endif

static esp_ble_mesh_cfg_srv_t config_server = {
    .net_transmit = ESP_BLE_MESH_TRANSMIT(2, 20),
#if defined(ROLE_REPEATER)
    .relay = ESP_BLE_MESH_RELAY_ENABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
#else
    .relay = ESP_BLE_MESH_RELAY_DISABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
#endif
    .beacon = ESP_BLE_MESH_BEACON_ENABLED,
#if defined(CONFIG_BLE_MESH_GATT_PROXY_SERVER)
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
#else
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_NOT_SUPPORTED,
#endif
#if defined(CONFIG_BLE_MESH_FRIEND)
    .friend_state = ESP_BLE_MESH_FRIEND_ENABLED,
#else
    .friend_state = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
#endif
    .default_ttl = 7,
};

static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&config_server),
#if defined(ROLE_SINK)
    ESP_BLE_MESH_MODEL_CFG_CLI(&config_client),
#endif
};

static esp_ble_mesh_model_op_t vnd_op[] = {
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SEND, sizeof(test_packet_t)),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_STATUS, 0),
    ESP_BLE_MESH_MODEL_OP_END,
};

static esp_ble_mesh_model_t vnd_models[] = {
    ESP_BLE_MESH_VENDOR_MODEL(CID_ESP, VENDOR_MODEL_ID, vnd_op, NULL, NULL),
};

static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, vnd_models),
};

static esp_ble_mesh_comp_t composition = {
    .cid = CID_ESP,
    .element_count = ARRAY_SIZE(elements),
    .elements = elements,
};

#if defined(ROLE_SINK)
static esp_ble_mesh_prov_t provision = {
    .prov_uuid           = dev_uuid,
    .uuid                = dev_uuid,
    .prov_unicast_addr   = PROV_OWN_ADDR,
    .prov_start_address  = PROV_START_ADDR,
    .prov_attention      = 0x00,
    .prov_algorithm      = 0x00,
    .prov_pub_key_oob    = 0x00,
    .prov_static_oob_val = NULL,
    .prov_static_oob_len = 0x00,
    .flags               = 0x00,
    .iv_index            = 0x00,
};
#elif defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
static esp_ble_mesh_prov_t provision = {
    .uuid                = dev_uuid,
};
#endif

#if defined(ROLE_SINK)
static void try_prov_next_in_queue(void);

static void next_prov_timer_cb(void *arg)
{
    try_prov_next_in_queue();
}

static void schedule_next_prov(uint32_t delay_ms)
{
    if (s_next_prov_timer) {
        esp_timer_stop(s_next_prov_timer);
        esp_timer_start_once(s_next_prov_timer, (uint64_t)delay_ms * 1000ULL);
    } else {
        try_prov_next_in_queue();
    }
}

static void try_prov_next_in_queue(void)
{
    if (s_prov_busy || s_nodes_bound_count >= EXPECTED_NODES) {
        return;
    }

    for (int i = 0; i < ARRAY_SIZE(s_prov_queue); i++) {
        if (s_prov_queue[i].used && !s_prov_queue[i].done) {
            esp_ble_mesh_unprov_dev_add_t add_dev = {0};
            memcpy(add_dev.addr, s_prov_queue[i].addr, BD_ADDR_LEN);
            add_dev.addr_type = s_prov_queue[i].addr_type;
            memcpy(add_dev.uuid, s_prov_queue[i].uuid, 16);
            add_dev.oob_info = s_prov_queue[i].oob_info;
            add_dev.bearer = s_prov_queue[i].bearer;

            esp_err_t err = esp_ble_mesh_provisioner_add_unprov_dev(&add_dev,
                (esp_ble_mesh_dev_add_flag_t)(ADD_DEV_RM_AFTER_PROV_FLAG | ADD_DEV_START_PROV_NOW_FLAG | ADD_DEV_FLUSHABLE_DEV_FLAG));

            if (err == ESP_OK) {
                s_prov_busy = true;
                s_prov_phys_done = false;
                memcpy(s_active_prov_uuid, s_prov_queue[i].uuid, 16);
                ESP_LOGI(TAG_MESH, "Starting provisioning of Node ID %u (queue[%d])...",
                         s_prov_queue[i].uuid[2], i);
            } else {
                ESP_LOGW(TAG_MESH, "add_unprov_dev failed (ID %u): 0x%x",
                         s_prov_queue[i].uuid[2], err);
                schedule_next_prov(350);
            }
            return;
        }
    }
}

static void mark_queue_dev_done(const uint8_t uuid[16])
{
    for (int i = 0; i < ARRAY_SIZE(s_prov_queue); i++) {
        if (s_prov_queue[i].used && memcmp(s_prov_queue[i].uuid, uuid, 16) == 0) {
            s_prov_queue[i].done = true;
            break;
        }
    }
}

static esp_err_t example_ble_mesh_store_node_info(const uint8_t uuid[16], uint16_t unicast,
                                                  uint8_t elem_num, uint8_t onoff_state)
{
    if (!uuid || !ESP_BLE_MESH_ADDR_IS_UNICAST(unicast)) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int i = 0; i < ARRAY_SIZE(nodes); i++) {
        if (!memcmp(nodes[i].uuid, uuid, 16)) {
            nodes[i].unicast = unicast;
            nodes[i].elem_num = elem_num;
            nodes[i].onoff = onoff_state;
            return ESP_OK;
        }
    }

    for (int i = 0; i < ARRAY_SIZE(nodes); i++) {
        if (nodes[i].unicast == ESP_BLE_MESH_ADDR_UNASSIGNED) {
            memcpy(nodes[i].uuid, uuid, 16);
            nodes[i].unicast = unicast;
            nodes[i].elem_num = elem_num;
            nodes[i].onoff = onoff_state;
            return ESP_OK;
        }
    }
    return ESP_FAIL;
}

static esp_ble_mesh_node_info_t *example_ble_mesh_get_node_info(uint16_t unicast)
{
    if (!ESP_BLE_MESH_ADDR_IS_UNICAST(unicast)) return NULL;

    for (int i = 0; i < ARRAY_SIZE(nodes); i++) {
        if (nodes[i].unicast != ESP_BLE_MESH_ADDR_UNASSIGNED &&
            nodes[i].unicast <= unicast &&
            nodes[i].unicast + nodes[i].elem_num > unicast) {
            return &nodes[i];
        }
    }
    return NULL;
}

static esp_err_t example_ble_mesh_set_msg_common(esp_ble_mesh_client_common_param_t *common,
                                                 esp_ble_mesh_node_info_t *node,
                                                 esp_ble_mesh_model_t *model, uint32_t opcode)
{
    if (!common || !node || !model) return ESP_ERR_INVALID_ARG;

    common->opcode = opcode;
    common->model = model;
    common->ctx.net_idx = prov_key.net_idx;
    common->ctx.app_idx = prov_key.app_idx;
    common->ctx.addr = node->unicast;
    common->ctx.send_ttl = MSG_SEND_TTL;
    common->msg_timeout = MSG_TIMEOUT;
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 2, 0)
    common->msg_role = MSG_ROLE;
#endif
    return ESP_OK;
}

static esp_err_t start_node_configuration(uint16_t unicast)
{
    esp_ble_mesh_node_info_t *node = example_ble_mesh_get_node_info(unicast);
    if (!node) {
        ESP_LOGE(TAG_MESH, "Unicast node 0x%04x not found for configuration", unicast);
        return ESP_FAIL;
    }

    esp_ble_mesh_client_common_param_t common = {0};
    esp_ble_mesh_cfg_client_get_state_t get_state = {0};

    example_ble_mesh_set_msg_common(&common, node, config_client.model, ESP_BLE_MESH_MODEL_OP_COMPOSITION_DATA_GET);
    get_state.comp_data_get.page = COMP_DATA_PAGE_0;

    return esp_ble_mesh_config_client_get_state(&common, &get_state);
}

static esp_err_t prov_complete(int node_idx, const esp_ble_mesh_octet16_t uuid,
                               uint16_t unicast, uint8_t elem_num, uint16_t net_idx)
{
    char name[11] = {0};
    snprintf(name, sizeof(name), "NODE-%d", node_idx);
    esp_ble_mesh_provisioner_set_node_name(node_idx, name);

    if (example_ble_mesh_store_node_info(uuid, unicast, elem_num, 0) != ESP_OK) {
        s_prov_busy = false;
        schedule_next_prov(350);
        return ESP_FAIL;
    }

    s_prov_phys_done = true;
    s_pending_cfg_unicast = unicast; 
    return ESP_OK;
}

static void prov_link_open(esp_ble_mesh_prov_bearer_t bearer)
{
    s_prov_phys_done = false;
    s_pending_cfg_unicast = ESP_BLE_MESH_ADDR_UNASSIGNED;
    ESP_LOGI(TAG_MESH, "PB-ADV link open (ID %u, node %d/%d)",
             s_active_prov_uuid[2], s_nodes_bound_count + 1, EXPECTED_NODES);
}

static void prov_link_close(esp_ble_mesh_prov_bearer_t bearer, uint8_t reason)
{
    ESP_LOGW(TAG_MESH, "PB-ADV link close, reason 0x%02x (phys_done=%d, ID=%u)",
             reason, s_prov_phys_done, s_active_prov_uuid[2]);

    if (s_prov_phys_done && s_pending_cfg_unicast != ESP_BLE_MESH_ADDR_UNASSIGNED) {
        uint16_t addr = s_pending_cfg_unicast;
        s_pending_cfg_unicast = ESP_BLE_MESH_ADDR_UNASSIGNED;
        if (start_node_configuration(addr) != ESP_OK) {
            s_prov_busy = false;
            schedule_next_prov(350);
        }
    } else if (!s_prov_phys_done) {
        esp_ble_mesh_device_delete_t del = { .flag = DEL_DEV_UUID_FLAG };
        memcpy(del.uuid, s_active_prov_uuid, 16);
        esp_ble_mesh_provisioner_delete_dev(&del);

        s_prov_busy = false;
        schedule_next_prov(350);
    }
}

static void recv_unprov_adv_pkt(uint8_t dev_uuid_in[16], uint8_t addr[BD_ADDR_LEN],
                                esp_ble_mesh_addr_type_t addr_type, uint16_t oob_info,
                                uint8_t adv_type, esp_ble_mesh_prov_bearer_t bearer)
{
    for (int i = 0; i < ARRAY_SIZE(s_prov_queue); i++) {
        if (s_prov_queue[i].used && memcmp(s_prov_queue[i].uuid, dev_uuid_in, 16) == 0) {
            memcpy(s_prov_queue[i].addr, addr, BD_ADDR_LEN);
            s_prov_queue[i].addr_type = addr_type;
            try_prov_next_in_queue();
            return;
        }
    }

    for (int i = 0; i < ARRAY_SIZE(s_prov_queue); i++) {
        if (!s_prov_queue[i].used) {
            memcpy(s_prov_queue[i].uuid, dev_uuid_in, 16);
            memcpy(s_prov_queue[i].addr, addr, BD_ADDR_LEN);
            s_prov_queue[i].addr_type = addr_type;
            s_prov_queue[i].oob_info = oob_info;
            s_prov_queue[i].bearer = bearer;
            s_prov_queue[i].used = true;
            s_prov_queue[i].done = false;
            ESP_LOGI(TAG_MESH, "Node ID %u discovered and saved to local queue [%d].", dev_uuid_in[2], i);
            try_prov_next_in_queue();
            return;
        }
    }
    ESP_LOGE(TAG_MESH, "Local queue full when discovering Node ID %u!", dev_uuid_in[2]);
}

static void example_ble_mesh_config_client_cb(esp_ble_mesh_cfg_client_cb_event_t event,
                                              esp_ble_mesh_cfg_client_cb_param_t *param)
{
    esp_ble_mesh_client_common_param_t common = {0};
    esp_ble_mesh_node_info_t *node = NULL;
    uint32_t opcode = param->params->opcode;
    uint16_t addr = param->params->ctx.addr;

    if (param->error_code) {
        ESP_LOGE(TAG_MESH, "Config client error (0x%04" PRIx32 ") on unicast 0x%04x: code %d",
                 opcode, addr, param->error_code);
        s_prov_busy = false;
        schedule_next_prov(350);
        return;
    }

    node = example_ble_mesh_get_node_info(addr);
    if (!node) return;

    switch (event) {
    case ESP_BLE_MESH_CFG_CLIENT_GET_STATE_EVT:
        if (opcode == ESP_BLE_MESH_MODEL_OP_COMPOSITION_DATA_GET) {
            esp_ble_mesh_cfg_client_set_state_t set_state = {0};
            example_ble_mesh_set_msg_common(&common, node, config_client.model, ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD);
            set_state.app_key_add.net_idx = prov_key.net_idx;
            set_state.app_key_add.app_idx = prov_key.app_idx;
            memcpy(set_state.app_key_add.app_key, prov_key.app_key, 16);
            esp_ble_mesh_config_client_set_state(&common, &set_state);
        }
        break;

    case ESP_BLE_MESH_CFG_CLIENT_SET_STATE_EVT:
        if (opcode == ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD) {
            esp_ble_mesh_cfg_client_set_state_t set_state = {0};
            example_ble_mesh_set_msg_common(&common, node, config_client.model, ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND);
            set_state.model_app_bind.element_addr = node->unicast;
            set_state.model_app_bind.model_app_idx = prov_key.app_idx;
            set_state.model_app_bind.model_id = VENDOR_MODEL_ID;
            set_state.model_app_bind.company_id = CID_ESP;
            esp_ble_mesh_config_client_set_state(&common, &set_state);

        } else if (opcode == ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND) {
            mark_queue_dev_done(node->uuid);
            s_nodes_bound_count++;
            s_prov_busy = false;

            ESP_LOGI(TAG_MESH, ">>> Unicast node 0x%04x (ID %u) configured (%d/%d ready)",
                     node->unicast, node->uuid[2], s_nodes_bound_count, EXPECTED_NODES);

            if (s_nodes_bound_count >= EXPECTED_NODES) {
                if (s_mesh_ready_sem) {
                    xSemaphoreGive(s_mesh_ready_sem);
                }
            } else {
                schedule_next_prov(350);
            }
        }
        break;

    case ESP_BLE_MESH_CFG_CLIENT_TIMEOUT_EVT:
        ESP_LOGW(TAG_MESH, "Configuration timeout (opcode 0x%04" PRIx32 ") on unicast 0x%04x. Resending...",
                 opcode, addr);
        if (opcode == ESP_BLE_MESH_MODEL_OP_COMPOSITION_DATA_GET) {
            start_node_configuration(addr);
        } else if (opcode == ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD) {
            esp_ble_mesh_cfg_client_set_state_t set_state = {0};
            example_ble_mesh_set_msg_common(&common, node, config_client.model, ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD);
            set_state.app_key_add.net_idx = prov_key.net_idx;
            set_state.app_key_add.app_idx = prov_key.app_idx;
            memcpy(set_state.app_key_add.app_key, prov_key.app_key, 16);
            esp_ble_mesh_config_client_set_state(&common, &set_state);
        } else if (opcode == ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND) {
            esp_ble_mesh_cfg_client_set_state_t set_state = {0};
            example_ble_mesh_set_msg_common(&common, node, config_client.model, ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND);
            set_state.model_app_bind.element_addr = node->unicast;
            set_state.model_app_bind.model_app_idx = prov_key.app_idx;
            set_state.model_app_bind.model_id = VENDOR_MODEL_ID;
            set_state.model_app_bind.company_id = CID_ESP;
            esp_ble_mesh_config_client_set_state(&common, &set_state);
        }
        break;

    default:
        break;
    }
}

static void example_ble_mesh_provisioning_cb(esp_ble_mesh_prov_cb_event_t event,
                                             esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_PROVISIONER_RECV_UNPROV_ADV_PKT_EVT:
        recv_unprov_adv_pkt(param->provisioner_recv_unprov_adv_pkt.dev_uuid, param->provisioner_recv_unprov_adv_pkt.addr,
                            param->provisioner_recv_unprov_adv_pkt.addr_type, param->provisioner_recv_unprov_adv_pkt.oob_info,
                            param->provisioner_recv_unprov_adv_pkt.adv_type, param->provisioner_recv_unprov_adv_pkt.bearer);
        break;
    case ESP_BLE_MESH_PROVISIONER_PROV_LINK_OPEN_EVT:
        prov_link_open(param->provisioner_prov_link_open.bearer);
        break;
    case ESP_BLE_MESH_PROVISIONER_PROV_LINK_CLOSE_EVT:
        prov_link_close(param->provisioner_prov_link_close.bearer, param->provisioner_prov_link_close.reason);
        break;
    case ESP_BLE_MESH_PROVISIONER_PROV_COMPLETE_EVT:
        prov_complete(param->provisioner_prov_complete.node_idx, param->provisioner_prov_complete.device_uuid,
                      param->provisioner_prov_complete.unicast_addr, param->provisioner_prov_complete.element_num,
                      param->provisioner_prov_complete.netkey_idx);
        break;
    case ESP_BLE_MESH_PROVISIONER_ADD_LOCAL_APP_KEY_COMP_EVT:
        if (param->provisioner_add_app_key_comp.err_code == ESP_OK) {
            prov_key.app_idx = param->provisioner_add_app_key_comp.app_idx;
            esp_ble_mesh_provisioner_bind_app_key_to_local_model(PROV_OWN_ADDR, prov_key.app_idx,
                                                                 VENDOR_MODEL_ID, CID_ESP);
        }
        break;
    default:
        break;
    }
}
#endif

#if defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
static void example_ble_mesh_config_server_cb(esp_ble_mesh_cfg_server_cb_event_t event,
                                              esp_ble_mesh_cfg_server_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT) {
        if (param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND) {
            ESP_LOGI(TAG_MESH, "Model App Bind complete! Waiting for mesh start signal...");
        }
    }
}

static void example_ble_mesh_provisioning_cb(esp_ble_mesh_prov_cb_event_t event,
                                             esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_NODE_PROV_LINK_OPEN_EVT:
        ESP_LOGI(TAG_MESH, "PB-ADV link opened by Sink!");
        break;
    case ESP_BLE_MESH_NODE_PROV_LINK_CLOSE_EVT:
        ESP_LOGW(TAG_MESH, "PB-ADV link closed (reason 0x%02x)", param->node_prov_link_close.reason);
        break;
    case ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG_MESH, "Node provisioned with unicast 0x%04x!", param->node_prov_complete.addr);
        break;
    default:
        break;
    }
}

#endif

static void example_ble_mesh_custom_model_cb(esp_ble_mesh_model_cb_event_t event,
                                             esp_ble_mesh_model_cb_param_t *param)
{
#if defined(ROLE_SINK)
    if (event == ESP_BLE_MESH_MODEL_OPERATION_EVT && param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SEND) {
        int64_t t_rx_us = esp_timer_get_time();

        if (param->model_operation.length == sizeof(test_packet_t)) {
            test_packet_t packet;
            memcpy(&packet, param->model_operation.msg, sizeof(test_packet_t));

            uint8_t recv_ttl = param->model_operation.ctx->recv_ttl;
            uint8_t hops = (MSG_SEND_TTL >= recv_ttl) ? (MSG_SEND_TTL - recv_ttl) : 0;

            sink_handle_packet_rx_ex(packet.node_id, packet.seq_num,
                                     param->model_operation.ctx->recv_rssi, t_rx_us, hops);
        }
    }
#elif defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
    if (event == ESP_BLE_MESH_MODEL_OPERATION_EVT && param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_STATUS) {
        if (s_mesh_ready_sem) {
            xSemaphoreGive(s_mesh_ready_sem);
        }
    }
#endif
}

static esp_err_t ble_mesh_init(void)
{
    esp_err_t err;

    if (s_mesh_initialized) return ESP_OK;

    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    if (s_mesh_ready_sem == NULL) {
        s_mesh_ready_sem = xSemaphoreCreateBinary();
    }
    xSemaphoreTake(s_mesh_ready_sem, 0);

	err = bluetooth_init();
    if (err) return err;

    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, BENCH_BLE_TX_POWER_LVL));
    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, BENCH_BLE_TX_POWER_LVL));

    ble_mesh_get_dev_uuid(dev_uuid);

#if defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
    dev_uuid[0] = 0xDD;
    dev_uuid[1] = 0xDD;
    dev_uuid[2] = (uint8_t)self_node_id;
#endif

    esp_ble_mesh_register_prov_callback(example_ble_mesh_provisioning_cb);
    esp_ble_mesh_register_custom_model_callback(example_ble_mesh_custom_model_cb);

#if defined(ROLE_SINK)
    memset(nodes, 0, sizeof(nodes));
    memset(s_prov_queue, 0, sizeof(s_prov_queue));
    memset(s_active_prov_uuid, 0, sizeof(s_active_prov_uuid));
    s_nodes_bound_count = 0;
    s_prov_busy = false;
    s_prov_phys_done = false;
    s_pending_cfg_unicast = ESP_BLE_MESH_ADDR_UNASSIGNED;

    if (s_next_prov_timer == NULL) {
        const esp_timer_create_args_t timer_args = {
            .callback = &next_prov_timer_cb,
            .name = "next_prov_timer",
        };
        esp_timer_create(&timer_args, &s_next_prov_timer);
    }

    prov_key.net_idx = ESP_BLE_MESH_KEY_PRIMARY;
    prov_key.app_idx = APP_KEY_IDX;
    memset(prov_key.app_key, APP_KEY_OCTET, sizeof(prov_key.app_key));
    esp_ble_mesh_register_config_client_callback(example_ble_mesh_config_client_cb);
#elif defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
    esp_ble_mesh_register_config_server_callback(example_ble_mesh_config_server_cb);
#endif

    err = esp_ble_mesh_init(&provision, &composition);
    if (err != ESP_OK) return err;

#if defined(ROLE_SINK)
    uint8_t match[2] = {0xDD, 0xDD};
    for (int i = 0; i < EXPECTED_NODES; i++) {
        uint16_t addr = PROV_START_ADDR + i;
        if (esp_ble_mesh_provisioner_get_node_with_addr(addr) != NULL) {
            esp_ble_mesh_provisioner_delete_node_with_addr(addr);
        }
    }
    esp_ble_mesh_provisioner_set_dev_uuid_match(match, sizeof(match), 0x0, false);
    esp_ble_mesh_provisioner_prov_enable(ESP_BLE_MESH_PROV_ADV);
    esp_ble_mesh_provisioner_add_local_app_key(prov_key.app_key, prov_key.net_idx, prov_key.app_idx);
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGW(TAG_MESH, "Waiting for %d nodes to be provisioned and configured...", EXPECTED_NODES);
    xSemaphoreTake(s_mesh_ready_sem, portMAX_DELAY);

    vTaskDelay(pdMS_TO_TICKS(300));
	for (int i = 0; i < EXPECTED_NODES; i++) {
		esp_ble_mesh_msg_ctx_t sync_ctx = {
			.net_idx  = prov_key.net_idx,
			.app_idx  = prov_key.app_idx,
			.addr     = PROV_START_ADDR + i,
			.send_ttl = MSG_SEND_TTL,
		};
		esp_ble_mesh_server_model_send_msg(&vnd_models[0], &sync_ctx, ESP_BLE_MESH_VND_MODEL_OP_STATUS, 0, NULL);
		vTaskDelay(pdMS_TO_TICKS(30));
	}
    ESP_LOGI(TAG_MESH, "MESH READY ON SINK WITH ALL %d NODES!", EXPECTED_NODES);

#elif defined(ROLE_SENSOR) || defined(ROLE_REPEATER)
    if (esp_ble_mesh_node_is_provisioned()) {
        esp_ble_mesh_node_local_reset();
    }
    uint32_t slot = (self_node_id >= 100) ? (self_node_id - 100) : (self_node_id + 4);
    vTaskDelay(pdMS_TO_TICKS(500 + (slot * 250)));
    esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV);
    ESP_LOGW(TAG_MESH, "Waiting for provisioning and sync signal...");
    xSemaphoreTake(s_mesh_ready_sem, portMAX_DELAY);
    ESP_LOGI(TAG_MESH, "MESH READY ON NODE!");
#endif

    s_mesh_initialized = true;
    return ESP_OK;
}

static esp_err_t ble_mesh_deinit(void)
{
    if (!s_mesh_initialized) return ESP_OK;

#if defined(ROLE_SINK)
    if (s_next_prov_timer) {
        esp_timer_stop(s_next_prov_timer);
    }
#endif

    esp_ble_mesh_deinit_param_t param = { .erase_flash = true };
    esp_ble_mesh_deinit(&param);

    s_mesh_initialized = false;
    return ESP_OK;
}

static esp_err_t ble_mesh_send_packet(const uint8_t *data, size_t len)
{
#if defined(ROLE_SENSOR)
    if (len > sizeof(test_packet_t)) return ESP_ERR_INVALID_SIZE;

    esp_ble_mesh_msg_ctx_t ctx = {0};
    ctx.net_idx = 0x0000;
    ctx.app_idx = 0x0000;
    ctx.addr = PROV_OWN_ADDR;
    ctx.send_ttl = MSG_SEND_TTL;

    return esp_ble_mesh_server_model_send_msg(
        &vnd_models[0],
        &ctx,
        ESP_BLE_MESH_VND_MODEL_OP_SEND,
        len,
        (uint8_t *)data
    );
#else
    return ESP_FAIL;
#endif
}

const net_driver_t ble_mesh_driver = {
    .tech        = TECH_BLE_MESH,
    .name        = "BLE Mesh",
    .init        = ble_mesh_init,
    .deinit      = ble_mesh_deinit,
    .send_packet = ble_mesh_send_packet,
};