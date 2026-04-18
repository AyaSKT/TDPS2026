/**
 * @file wifi_time.c
 * @brief 开机一次性网络授时（WiFi + SNTP）实现
 *
 * 实现要点：
 *   1. 先做一次主动扫描（esp_wifi_scan_start），看看哪个候选 SSID 在
 *   2. 按配置里给的优先级挑一个去 connect
 *   3. 通过事件组等待 "拿到 IP" 或 "超时"
 *   4. 用 esp_netif_sntp_init 启动 SNTP，wait_for_completion
 *   5. 无论成功失败，最后都 disconnect + deinit wifi，把资源还回去
 *
 * 说明：
 *   - 只在 app_main 最开头跑一次，跑完就关，不再占用
 *   - 如果现场完全没有可用网络，函数返回 ESP_ERR_TIMEOUT，
 *     主流程继续往下走；此时 time() 仍是 1970 基准，但
 *     lora_send_match_packet 里基于 esp_timer 的 elapsed 仍正确
 */

#include "wifi_time.h"
#include "app_config.h"

#include <string.h>
#include <time.h>
#include <stdbool.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_wifi.h"
#include "esp_sntp.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

static const char *TAG = "WIFI_TIME";

/* 事件组位定义 */
#define BIT_GOT_IP        BIT0
#define BIT_CONNECT_FAIL  BIT1

static EventGroupHandle_t s_wifi_event_group = NULL;
static bool s_time_synced = 0;

/* -------------------- 事件处理 -------------------- */

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* 连接失败或掉线 */
        xEventGroupSetBits(s_wifi_event_group, BIT_CONNECT_FAIL);
        ESP_LOGW(TAG, "WiFi 断开/连接失败");
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "获取到 IP: " IPSTR, IP2STR(&evt->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, BIT_GOT_IP);
    }
}

/* -------------------- WiFi 初始化 -------------------- */

static esp_err_t wifi_stack_init(esp_netif_t **netif_out)
{
    /* NVS：WiFi 栈要用 */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init 失败: %s", esp_err_to_name(err));
        return err;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    /* 事件循环：如果 main.c 后续还要用可以提前 create；这里幂等 */
    esp_err_t le = esp_event_loop_create_default();
    if (le != ESP_OK && le != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(le);
    }

    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    if (!sta_netif) return ESP_FAIL;
    if (netif_out) *netif_out = sta_netif;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    return ESP_OK;
}

/* -------------------- 扫描并挑一个 SSID -------------------- */

typedef struct {
    const char *ssid;
    const char *pass;
} wifi_cand_t;

static const wifi_cand_t s_candidates[] = {
    { APP_WIFI1_SSID, APP_WIFI1_PASS },
    { APP_WIFI2_SSID, APP_WIFI2_PASS },
};

/**
 * 扫描后，返回第一个既在候选列表里、又被扫描到的 AP 索引；
 * 没找到返回 -1。
 */
static int pick_available_ssid(void)
{
    wifi_scan_config_t scan_cfg = { 0 };  /* 全通道扫描 */
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, 1 /* block */);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "扫描失败: %s", esp_err_to_name(err));
        return -1;
    }

    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    if (ap_num == 0) {
        ESP_LOGW(TAG, "未扫描到任何 AP");
        return -1;
    }
    if (ap_num > 32) ap_num = 32;

    wifi_ap_record_t records[32];
    esp_wifi_scan_get_ap_records(&ap_num, records);

    ESP_LOGI(TAG, "扫到 %u 个 AP", ap_num);

    /* 按候选优先级匹配 */
    for (size_t c = 0; c < sizeof(s_candidates) / sizeof(s_candidates[0]); c++) {
        for (uint16_t i = 0; i < ap_num; i++) {
            if (strcmp((const char *)records[i].ssid, s_candidates[c].ssid) == 0) {
                ESP_LOGI(TAG, "命中候选[%u] SSID=%s RSSI=%d",
                         (unsigned)c, s_candidates[c].ssid, records[i].rssi);
                return (int)c;
            }
        }
    }
    ESP_LOGW(TAG, "候选 SSID 均未在扫描结果中");
    return -1;
}

/* -------------------- 连接某个候选 SSID -------------------- */

static esp_err_t connect_to(const wifi_cand_t *cand, int timeout_ms)
{
    wifi_config_t wcfg = { 0 };
    strncpy((char *)wcfg.sta.ssid,     cand->ssid, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, cand->pass, sizeof(wcfg.sta.password) - 1);
    /* 开放/WPA2 都兼容：不强制 threshold，让 WiFi 驱动自协商 */
    wcfg.sta.threshold.authmode = WIFI_AUTH_OPEN;

    xEventGroupClearBits(s_wifi_event_group, BIT_GOT_IP | BIT_CONNECT_FAIL);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));

    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect 失败: %s", esp_err_to_name(err));
        return err;
    }

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        BIT_GOT_IP | BIT_CONNECT_FAIL,
        pdFALSE, pdFALSE,
        pdMS_TO_TICKS(timeout_ms));

    if (bits & BIT_GOT_IP) return ESP_OK;
    ESP_LOGW(TAG, "连接 SSID=%s 超时/失败", cand->ssid);
    return ESP_ERR_TIMEOUT;
}

/* -------------------- SNTP 同步 -------------------- */

static esp_err_t do_sntp_sync(int timeout_ms)
{
    /* 设置时区 */
    setenv("TZ", APP_TZ_STRING, 1);
    tzset();

    /* 默认 CONFIG_LWIP_SNTP_MAX_SERVERS = 1，这里只用首选服务器。
     * 若同步失败，可以手动在 sdkconfig 把 LWIP_SNTP_MAX_SERVERS 调高，
     * 再换成 ESP_NETIF_SNTP_DEFAULT_CONFIG_MULTIPLE 多服务器。
     *
     * 这里不直接用 ESP_NETIF_SNTP_DEFAULT_CONFIG 宏，是因为该宏在
     * 展开中直接使用了裸 true/false 字面量，某些 IntelliSense 解析
     * 器在宏展开上下文里识别不到 <stdbool.h> 中的定义会误报；
     * 改成显式字段初始化最稳。 */
    esp_sntp_config_t cfg = {
        .smooth_sync                = 0,
        .server_from_dhcp           = 0,
        .wait_for_sync              = 1,
        .start                      = 1,
        .sync_cb                    = NULL,
        .renew_servers_after_new_IP = 0,
        .ip_event_to_renew          = IP_EVENT_STA_GOT_IP,
        .index_of_first_server      = 0,
        .num_of_servers             = 1,
        .servers                    = { APP_NTP_SERVER_1 },
    };

    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_sntp_init 失败: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_netif_sntp_sync_wait(pdMS_TO_TICKS(timeout_ms));
    if (err == ESP_OK) {
        time_t now = time(NULL);
        struct tm tm_w;
        localtime_r(&now, &tm_w);
        char buf[32];
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_w);
        ESP_LOGI(TAG, "NTP 同步成功，当前时间: %s", buf);
    } else {
        ESP_LOGW(TAG, "NTP 同步超时: %s", esp_err_to_name(err));
    }

    /* 停掉 SNTP 任务；已经同步过一次就够了 */
    esp_netif_sntp_deinit();
    return err;
}

/* -------------------- 对外主接口 -------------------- */

bool wifi_time_is_synced(void) { return s_time_synced; }

esp_err_t wifi_time_sync_blocking(int timeout_ms)
{
    TickType_t t0 = xTaskGetTickCount();

    if (!s_wifi_event_group) {
        s_wifi_event_group = xEventGroupCreate();
    }

    esp_netif_t *sta_netif = NULL;
    esp_err_t err = wifi_stack_init(&sta_netif);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "WiFi 栈初始化失败");
        return err;
    }

    esp_err_t result = ESP_ERR_TIMEOUT;

    /* 1. 扫描 */
    int idx = pick_available_ssid();
    if (idx >= 0) {
        /* 2. 连接选中的 SSID */
        int spent = (int)pdTICKS_TO_MS(xTaskGetTickCount() - t0);
        int remain = timeout_ms - spent;
        if (remain < 3000) remain = 3000;

        if (connect_to(&s_candidates[idx], remain) == ESP_OK) {
            /* 3. SNTP 同步 */
            spent  = (int)pdTICKS_TO_MS(xTaskGetTickCount() - t0);
            remain = timeout_ms - spent;
            if (remain < 3000) remain = 3000;

            if (do_sntp_sync(remain) == ESP_OK) {
                s_time_synced = 1;
                result = ESP_OK;
            }
        }
    }

    /* 4. 无论成败，关 WiFi，把资源释放掉 */
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();
    if (sta_netif) esp_netif_destroy_default_wifi(sta_netif);
    ESP_LOGI(TAG, "WiFi 已关闭（授时结束）");

    return result;
}
