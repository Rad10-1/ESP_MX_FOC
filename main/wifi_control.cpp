#include "wifi_control.h"
#include "DengFOC.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "lwip/err.h"
#include "lwip/sys.h"

#include <string.h>
#include <stdio.h>

static const char *TAG = "WIFI_CONTROL";

static bool wifi_connected = false;
static httpd_handle_t server = NULL;
static bool wifi_running = false;

// ==================== HTML控制页面 ====================
static const char html_page[] =
"<!DOCTYPE html>"
"<html>"
"<head>"
"<meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1'>"
"<title>ESP FOC Motor Control</title>"
"<style>"
"body{font-family:Arial;margin:20px;background:#f5f5f5}"
".card{background:#fff;padding:20px;border-radius:8px;margin:10px 0;box-shadow:0 2px 4px rgba(0,0,0,.1)}"
"h1{color:#333;margin-bottom:20px}"
".btn{padding:10px 20px;margin:5px;border:none;border-radius:4px;cursor:pointer;font-size:14px}"
".btn-primary{background:#007bff;color:#fff}"
".btn-danger{background:#dc3545;color:#fff}"
".btn-success{background:#28a745;color:#fff}"
".btn-warning{background:#ffc107;color:#000}"
".slider{width:100%;margin:10px 0}"
".status{font-size:18px;color:#666}"
".input-group{margin:10px 0}"
"input[type='number']{padding:8px;width:150px;border:1px solid #ddd;border-radius:4px}"
"</style>"
"</head>"
"<body>"
"<h1>ESP32 FOC Motor Control</h1>"
"<div class='card'>"
"<h3>Motor Status</h3>"
"<div class='status' id='status'>Waiting for data...</div>"
"</div>"
"<div class='card'>"
"<h3>Control Mode</h3>"
"<button class='btn btn-primary' onclick='setMode(0)'>Torque</button>"
"<button class='btn btn-primary' onclick='setMode(1)'>Velocity</button>"
"<button class='btn btn-primary' onclick='setMode(2)'>Position</button>"
"<button class='btn btn-danger' onclick='stopMotor()'>STOP</button>"
"</div>"
"<div class='card'>"
"<h3>Target Value</h3>"
"<div class='input-group'>"
"<input type='number' id='target' value='0' step='0.1'>"
"<button class='btn btn-success' onclick='setTarget()'>Set Target</button>"
"</div>"
"<input type='range' class='slider' id='slider' min='-100' max='100' value='0' oninput='updateSlider()'>"
"</div>"
"<div class='card'>"
"<h3>Quick Commands</h3>"
"<button class='btn btn-warning' onclick='sendCmd(\"pid\")'>Show PID</button>"
"<button class='btn btn-warning' onclick='sendCmd(\"print on\")'>Enable Print</button>"
"<button class='btn btn-warning' onclick='sendCmd(\"print off\")'>Disable Print</button>"
"</div>"
"<div class='card'>"
"<h3>Communication</h3>"
"<button class='btn btn-primary' onclick='sendCmd(\"wifi on\")'>WiFi ON</button>"
"<button class='btn btn-danger' onclick='sendCmd(\"wifi off\")'>WiFi OFF</button>"
"<span id='wifiStatus' style='margin-left:10px'>WiFi: --</span>"
"<br><br>"
"<button class='btn btn-primary' onclick='sendCmd(\"ble on\")'>BLE ON</button>"
"<button class='btn btn-danger' onclick='sendCmd(\"ble off\")'>BLE OFF</button>"
"<span id='bleStatus' style='margin-left:10px'>BLE: --</span>"
"</div>"
"<script>"
"function setMode(m){"
"var modes=['torque','velocity','position'];"
"fetch('/cmd?c=mode '+modes[m]);"
"}"
"function stopMotor(){fetch('/cmd?c=stop');}"
"function setTarget(){"
"var v=document.getElementById('target').value;"
"fetch('/cmd?c='+v);"
"}"
"function updateSlider(){"
"var v=document.getElementById('slider').value;"
"document.getElementById('target').value=v;"
"fetch('/cmd?c='+v);"
"}"
"function sendCmd(c){fetch('/cmd?c='+encodeURIComponent(c));}"
"function updateStatus(){"
"fetch('/status').then(r=>r.text()).then(t=>{"
"document.getElementById('status').innerHTML=t;"
"}).catch(e=>{});"
"}"
"setInterval(updateStatus,200);"
"</script>"
"</body>"
"</html>";

// ==================== HTTP处理函数 ====================
// 主页面
static esp_err_t http_root_handler(httpd_req_t *req) {
    httpd_resp_send(req, html_page, strlen(html_page));
    return ESP_OK;
}

// 简单的URL解码函数
static void url_decode(char *str) {
    char *dst = str;
    while (*str) {
        if (*str == '%' && str[1] && str[2]) {
            char hex1 = str[1];
            char hex2 = str[2];
            *dst = ((hex1 >= 'A' ? (hex1 & 0xDF) - 'A' + 10 : (hex1 - '0')) << 4) |
                   ((hex2 >= 'A' ? (hex2 & 0xDF) - 'A' + 10 : (hex2 - '0')));
            str += 3;
            dst++;
        } else if (*str == '+') {
            *dst = ' ';
            str++;
            dst++;
        } else {
            *dst = *str;
            str++;
            dst++;
        }
    }
    *dst = '\0';
}

// 命令处理
static esp_err_t http_cmd_handler(httpd_req_t *req) {
    char cmd[256];
    if (httpd_req_get_url_query_str(req, cmd, sizeof(cmd)) == ESP_OK) {
        // 解析参数 c=xxx
        char value[128];
        if (httpd_query_key_value(cmd, "c", value, sizeof(value)) == ESP_OK) {
            // URL解码
            url_decode(value);
            ESP_LOGI(TAG, "Web命令: %s", value);
            processSerialCommandText(value);
        }
    }
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

// 状态查询
static esp_err_t http_status_handler(httpd_req_t *req) {
    char buf[64];
    snprintf(buf, sizeof(buf), "Current: %.2f | Angle: %.2f | Velocity: %.2f | Target: %.2f",
        (double)DFOC_M0_Current(), (double)DFOC_M0_Angle(),
        (double)DFOC_M0_Velocity(), (double)serial_motor_target());
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_OK;
}

// ==================== HTTP服务器启动 ====================
static httpd_handle_t start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;

    if (httpd_start(&server, &config) == ESP_OK) {
        // 注册URI处理
        httpd_uri_t root = {
            .uri = "/", .method = HTTP_GET, .handler = http_root_handler, .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &root);

        httpd_uri_t cmd = {
            .uri = "/cmd", .method = HTTP_GET, .handler = http_cmd_handler, .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &cmd);

        httpd_uri_t status = {
            .uri = "/status", .method = HTTP_GET, .handler = http_status_handler, .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &status);

        ESP_LOGI(TAG, "Web服务器已启动");
        return server;
    }
    ESP_LOGE(TAG, "Web服务器启动失败");
    return NULL;
}

// ==================== WiFi事件处理 ====================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    switch (event_id) {
        case WIFI_EVENT_AP_STACONNECTED: {
            (void)event_data;  // 消除未使用警告
            ESP_LOGI(TAG, "客户端已连接");
            wifi_connected = true;
            break;
        }
        case WIFI_EVENT_AP_STADISCONNECTED: {
            (void)event_data;  // 消除未使用警告
            ESP_LOGI(TAG, "客户端已断开");
            wifi_connected = false;
            break;
        }
        default:
            break;
    }
}

// ==================== WiFi初始化 ====================
esp_err_t wifi_control_init(void) {
    esp_err_t ret;

    // 初始化NVS
    ret = nvs_flash_init();
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            // NVS需要擦除重建
            ESP_LOGW(TAG, "NVS需要重新初始化，擦除中...");
            ret = nvs_flash_erase();
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "NVS擦除失败: %s", esp_err_to_name(ret));
                return ret;
            }
            ret = nvs_flash_init();
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "NVS重新初始化失败: %s", esp_err_to_name(ret));
                return ret;
            }
        } else {
            ESP_LOGE(TAG, "NVS初始化失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    // 初始化TCP/IP协议栈
    ret = esp_netif_init();
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_INVALID_STATE) {
            ESP_LOGI(TAG, "netif已初始化，跳过");
        } else {
            ESP_LOGE(TAG, "netif初始化失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    // 创建默认事件循环（如果不存在）
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_INVALID_STATE) {
            ESP_LOGI(TAG, "事件循环已存在，跳过");
        } else {
            ESP_LOGE(TAG, "事件循环创建失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    // 创建默认AP网络接口
    esp_netif_create_default_wifi_ap();

    // 初始化WiFi
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_INVALID_STATE) {
            ESP_LOGI(TAG, "WiFi已初始化，跳过");
        } else {
            ESP_LOGE(TAG, "WiFi初始化失败: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    // 注册事件处理
    ret = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "事件注册失败: %s", esp_err_to_name(ret));
        return ret;
    }

    // 配置AP模式
    wifi_config_t wifi_config = {0};
    strcpy((char *)wifi_config.ap.ssid, WIFI_AP_SSID);
    strcpy((char *)wifi_config.ap.password, WIFI_AP_PASSWORD);
    wifi_config.ap.ssid_len = strlen(WIFI_AP_SSID);
    wifi_config.ap.channel = WIFI_AP_CHANNEL;
    wifi_config.ap.max_connection = WIFI_AP_MAX_CONN;
    wifi_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;

    ret = esp_wifi_set_mode(WIFI_MODE_AP);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "设置AP模式失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "设置WiFi配置失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_wifi_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi启动失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "WiFi AP已启动: SSID=%s, Password=%s", WIFI_AP_SSID, WIFI_AP_PASSWORD);
    wifi_running = true;

    // 启动Web服务器
    start_webserver();

    ESP_LOGI(TAG, "WiFi Web控制已就绪，请连接WiFi并打开浏览器访问 http://192.168.4.1");

    return ESP_OK;
}

// 发送状态到Web客户端（通过HTTP轮询自动获取）
void wifi_send_status(float current, float angle, float velocity, float target) {
    // Web客户端通过/status接口自动轮询获取状态，这里不需要主动推送
}

// 检查WiFi是否有客户端连接
bool wifi_is_connected(void) {
    return wifi_connected;
}

// WiFi开启控制
esp_err_t wifi_control_start(void) {
    if (wifi_running) {
        ESP_LOGI(TAG, "WiFi已在运行");
        return ESP_OK;
    }
    esp_err_t ret = esp_wifi_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi启动失败: %s", esp_err_to_name(ret));
        return ret;
    }
    if (server == NULL) {
        start_webserver();
    }
    wifi_running = true;
    ESP_LOGI(TAG, "WiFi已启动");
    return ESP_OK;
}

// WiFi关闭控制
esp_err_t wifi_control_stop(void) {
    if (!wifi_running) {
        ESP_LOGI(TAG, "WiFi已停止");
        return ESP_OK;
    }
    esp_err_t ret = esp_wifi_stop();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi停止失败: %s", esp_err_to_name(ret));
        return ret;
    }
    if (server != NULL) {
        httpd_stop(server);
        server = NULL;
    }
    wifi_running = false;
    wifi_connected = false;
    ESP_LOGI(TAG, "WiFi已停止");
    return ESP_OK;
}

// 检查WiFi是否在运行
bool wifi_is_running(void) {
    return wifi_running;
}