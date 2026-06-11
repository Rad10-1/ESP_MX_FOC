#include "ble_control.h"
#include "DengFOC.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_defs.h"
#include "esp_gatts_api.h"

#include <string.h>
#include <stdio.h>

static const char *TAG = "BLE_CONTROL";

// 最大数据长度
#define BLE_MAX_LEN 256

// GATT ID
#define GATTS_NUM_HANDLE_TEST   4
#define TEST_DEVICE_NAME        "ESP_FOC_Motor"
#define TEST_APP_ID             0x55

// 16-bit UUID定义
#define GATTS_SERVICE_UUID_TEST      0x00FF
#define GATTS_CHAR_UUID_CMD          0xFF01
#define GATTS_CHAR_UUID_STATUS       0xFF02
#define GATTS_DESCR_UUID_TEST        0x2902

static uint16_t gatts_handle_table[GATTS_NUM_HANDLE_TEST + 1];
static bool ble_connected = false;
static uint16_t conn_id = 0;
static esp_gatt_if_t gatts_if = (esp_gatt_if_t)0;
static bool gatts_if_valid = false;
static bool ble_notify_enabled = false;  // CCCD通知使能状态
static bool ble_running = false;  // BLE运行状态

// 广播参数
static esp_ble_adv_params_t adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x40,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// 处理接收到的BLE命令
static void handle_ble_command(const uint8_t *data, uint16_t len) {
    if (data == NULL || len == 0) return;

    char cmd[256];
    uint16_t copy_len = (len < sizeof(cmd) - 1) ? len : sizeof(cmd) - 1;
    memcpy(cmd, data, copy_len);
    cmd[copy_len] = '\0';

    ESP_LOGI(TAG, "收到BLE命令: %s", cmd);
    processSerialCommandText(cmd);
}

// GAP事件处理
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            ESP_LOGI(TAG, "广播数据设置完成, 开始广播...");
            {
                esp_err_t ret = esp_ble_gap_start_advertising(&adv_params);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "启动广播失败: %s", esp_err_to_name(ret));
                }
            }
            break;
        case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
            if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                ble_running = true;
                ESP_LOGI(TAG, "BLE广播已启动成功!");
            } else {
                ESP_LOGE(TAG, "BLE广播启动失败, status: %d", param->adv_start_cmpl.status);
            }
            break;
        default:
            break;
    }
}

// GATTS事件处理
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatt_if,
                                 esp_ble_gatts_cb_param_t *param) {
    switch (event) {
        case ESP_GATTS_REG_EVT: {
            ESP_LOGI(TAG, "GATT服务器注册完成, app_id: %d", TEST_APP_ID);
            gatts_if = gatt_if;
            gatts_if_valid = true;

            esp_err_t ret = esp_ble_gap_set_device_name(TEST_DEVICE_NAME);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "设置设备名称失败: %s", esp_err_to_name(ret));
            }

            esp_ble_adv_data_t adv_data = {
                .set_scan_rsp = false,
                .include_name = true,
                .include_txpower = true,
                .min_interval = 0x0006,
                .max_interval = 0x0010,
                .appearance = 0x00,
                .manufacturer_len = 0,
                .p_manufacturer_data = NULL,
                .service_data_len = 0,
                .p_service_data = NULL,
                .service_uuid_len = 0,
                .p_service_uuid = NULL,
                .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
            };
            ret = esp_ble_gap_config_adv_data(&adv_data);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "配置广播数据失败: %s", esp_err_to_name(ret));
            } else {
                ESP_LOGI(TAG, "广播数据配置请求已发送");
            }

            esp_gatt_srvc_id_t service_id;
            memset(&service_id, 0, sizeof(service_id));
            service_id.is_primary = true;
            service_id.id.inst_id = 0x00;
            service_id.id.uuid.len = ESP_UUID_LEN_16;
            service_id.id.uuid.uuid.uuid16 = GATTS_SERVICE_UUID_TEST;
            ret = esp_ble_gatts_create_service(gatts_if, &service_id, GATTS_NUM_HANDLE_TEST);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "创建服务失败: %s", esp_err_to_name(ret));
            } else {
                ESP_LOGI(TAG, "服务创建请求已发送");
            }
            break;
        }

        case ESP_GATTS_CONNECT_EVT: {
            ESP_LOGI(TAG, "BLE客户端已连接, conn_id: %d", param->connect.conn_id);
            ble_connected = true;
            conn_id = param->connect.conn_id;
            break;
        }

        case ESP_GATTS_DISCONNECT_EVT: {
            ESP_LOGI(TAG, "BLE客户端已断开");
            ble_connected = false;
            ESP_LOGI(TAG, "重新开始广播...");
            esp_ble_gap_start_advertising(&adv_params);
            break;
        }

        case ESP_GATTS_CREATE_EVT: {
            ESP_LOGI(TAG, "服务创建完成, handle: %d", param->create.service_handle);
            gatts_handle_table[0] = param->create.service_handle;

            esp_err_t ret = esp_ble_gatts_start_service(gatts_handle_table[0]);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "启动服务失败: %s", esp_err_to_name(ret));
            }

            esp_bt_uuid_t cmd_uuid;
            cmd_uuid.len = ESP_UUID_LEN_16;
            cmd_uuid.uuid.uuid16 = GATTS_CHAR_UUID_CMD;
            ret = esp_ble_gatts_add_char(gatts_handle_table[0], &cmd_uuid,
                                    ESP_GATT_PERM_WRITE,
                                    ESP_GATT_CHAR_PROP_BIT_WRITE,
                                    NULL, NULL);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "添加命令特征值失败: %s", esp_err_to_name(ret));
            }
            break;
        }

        case ESP_GATTS_ADD_CHAR_EVT: {
            ESP_LOGI(TAG, "特征值添加完成, handle: %d", param->add_char.attr_handle);

            if (gatts_handle_table[1] == 0) {
                gatts_handle_table[1] = param->add_char.attr_handle;
                ESP_LOGI(TAG, "命令特征值已添加, handle: %d", gatts_handle_table[1]);

                esp_bt_uuid_t status_uuid;
                status_uuid.len = ESP_UUID_LEN_16;
                status_uuid.uuid.uuid16 = GATTS_CHAR_UUID_STATUS;
                esp_ble_gatts_add_char(gatts_handle_table[0], &status_uuid,
                                        ESP_GATT_PERM_READ,
                                        ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                                        NULL, NULL);
            } else if (gatts_handle_table[2] == 0) {
                gatts_handle_table[2] = param->add_char.attr_handle;
                ESP_LOGI(TAG, "状态特征值已添加, handle: %d", gatts_handle_table[2]);

                esp_bt_uuid_t descr_uuid;
                descr_uuid.len = ESP_UUID_LEN_16;
                descr_uuid.uuid.uuid16 = GATTS_DESCR_UUID_TEST;
                esp_ble_gatts_add_char_descr(gatts_handle_table[0], &descr_uuid,
                                              ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, NULL, NULL);
            }
            break;
        }

        case ESP_GATTS_ADD_CHAR_DESCR_EVT: {
            gatts_handle_table[3] = param->add_char_descr.attr_handle;
            ESP_LOGI(TAG, "描述符添加完成, handle: %d", param->add_char_descr.attr_handle);
            ESP_LOGI(TAG, "BLE服务初始化完成!");

            // 打印服务信息
            ESP_LOGI(TAG, "Service UUID: 0x%04X", GATTS_SERVICE_UUID_TEST);
            ESP_LOGI(TAG, "CMD Char UUID: 0x%04X (Write)", GATTS_CHAR_UUID_CMD);
            ESP_LOGI(TAG, "STATUS Char UUID: 0x%04X (Read/Notify)", GATTS_CHAR_UUID_STATUS);
            break;
        }

        case ESP_GATTS_WRITE_EVT: {
            if (!param->write.is_prep) {
                ESP_LOGI(TAG, "收到GATT写入, handle: %d, 长度: %d",
                         param->write.handle, param->write.len);

                // 命令特征值写入
                if (param->write.handle == gatts_handle_table[1]) {
                    handle_ble_command(param->write.value, param->write.len);
                }
                // CCCD描述符写入（通知使能/禁用）
                else if (param->write.handle == gatts_handle_table[3]) {
                    if (param->write.len == 2) {
                        uint16_t cccd_value = param->write.value[0] | (param->write.value[1] << 8);
                        ble_notify_enabled = (cccd_value & 0x0001) != 0;
                        ESP_LOGI(TAG, "CCCD写入: 通知%s", ble_notify_enabled ? "已启用" : "已禁用");
                    }
                }

                esp_gatt_rsp_t rsp;
                memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
                rsp.attr_value.handle = param->write.handle;
                rsp.attr_value.len = 4;
                rsp.attr_value.value[0] = 0xde;
                rsp.attr_value.value[1] = 0xed;
                rsp.attr_value.value[2] = 0xbe;
                rsp.attr_value.value[3] = 0xef;
                esp_ble_gatts_send_response(gatt_if, param->write.conn_id,
                                             param->write.trans_id,
                                             (esp_gatt_status_t)ESP_OK, &rsp);
            }
            break;
        }

        case ESP_GATTS_READ_EVT:
        case ESP_GATTS_MTU_EVT:
        case ESP_GATTS_UNREG_EVT:
        case ESP_GATTS_DELETE_EVT:
        case ESP_GATTS_STOP_EVT:
        case ESP_GATTS_OPEN_EVT:
        case ESP_GATTS_CLOSE_EVT:
        case ESP_GATTS_CANCEL_OPEN_EVT:
        case ESP_GATTS_CONF_EVT:
        case ESP_GATTS_EXEC_WRITE_EVT:
        case ESP_GATTS_START_EVT:
        case ESP_GATTS_LISTEN_EVT:
        case ESP_GATTS_CONGEST_EVT:
        case ESP_GATTS_RESPONSE_EVT:
        case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        case ESP_GATTS_SET_ATTR_VAL_EVT:
        case ESP_GATTS_SEND_SERVICE_CHANGE_EVT:
        case ESP_GATTS_ADD_INCL_SRVC_EVT:
        default:
            break;
    }
}

// 初始化BLE控制模块
esp_err_t ble_control_init(void) {
    esp_err_t ret;

    // NVS已在WiFi初始化时初始化，这里跳过
    // 如果WiFi未初始化，这里会失败，但不影响BLE功能

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(TAG, "BT控制器初始化失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(TAG, "BT控制器使能失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(TAG, "Bluedroid初始化失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(TAG, "Bluedroid使能失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_ble_gatts_register_callback(gatts_event_handler);
    if (ret) {
        ESP_LOGE(TAG, "GATT回调注册失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret) {
        ESP_LOGE(TAG, "GAP回调注册失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_ble_gatts_app_register(TEST_APP_ID);
    if (ret) {
        ESP_LOGE(TAG, "GATT应用注册失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "BLE初始化完成，设备名称: %s", TEST_DEVICE_NAME);
    ESP_LOGI(TAG, "请使用nRF Connect或BLE Scanner等APP连接");
    ESP_LOGI(TAG, "支持命令: pos/vel/cur <数值>, mode <模式>, stop, pid, print on/off");

    return ESP_OK;
}

// 发送状态到BLE客户端（通知）
void ble_control_send_status(const char *status) {
    if (ble_connected && ble_notify_enabled && status && gatts_if_valid) {
        uint16_t len = strlen(status);
        if (len > BLE_MAX_LEN) len = BLE_MAX_LEN;

        esp_ble_gatts_send_indicate(gatts_if, conn_id,
                                     gatts_handle_table[2],
                                     len, (uint8_t *)status, false);
    }
}

// 发送电机状态（格式化后通知）
void ble_send_motor_status(float current, float angle, float velocity, float target) {
    if (ble_connected && ble_notify_enabled && gatts_if_valid) {
        char buf[64];
        int len = snprintf(buf, sizeof(buf), "%.2f,%.2f,%.2f,%.2f\n",
            (double)current, (double)angle, (double)velocity, (double)target);
        if (len > 0) {
            esp_ble_gatts_send_indicate(gatts_if, conn_id,
                                         gatts_handle_table[2],
                                         len, (uint8_t *)buf, false);
        }
    }
}

// 检查BLE是否已连接
bool ble_control_is_connected(void) {
    return ble_connected;
}

// 检查BLE通知是否已启用
bool ble_notify_is_enabled(void) {
    return ble_notify_enabled;
}

// BLE开启控制（开始广播）
esp_err_t ble_control_start(void) {
    if (ble_running) {
        ESP_LOGI(TAG, "BLE已在运行");
        return ESP_OK;
    }
    esp_err_t ret = esp_ble_gap_start_advertising(&adv_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE广播启动失败: %s", esp_err_to_name(ret));
        return ret;
    }
    ble_running = true;
    ESP_LOGI(TAG, "BLE广播已启动");
    return ESP_OK;
}

// BLE关闭控制（停止广播）
esp_err_t ble_control_stop(void) {
    if (!ble_running) {
        ESP_LOGI(TAG, "BLE已停止");
        return ESP_OK;
    }
    esp_err_t ret = esp_ble_gap_stop_advertising();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE广播停止失败: %s", esp_err_to_name(ret));
        return ret;
    }
    ble_running = false;
    ESP_LOGI(TAG, "BLE广播已停止");
    return ESP_OK;
}

// 检查BLE是否在运行
bool ble_is_running(void) {
    return ble_running;
}
