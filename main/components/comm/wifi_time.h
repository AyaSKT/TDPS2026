/**
 * @file wifi_time.h
 * @brief 开机一次性网络授时模块
 *
 * 功能：
 *   1. 使用 ESP32-S3 内置 WiFi（STA 模式）扫描周围 AP
 *   2. 依次尝试连接 app_config.h 里定义的两个候选 SSID
 *      （实际比赛场地里两个网络不会同时出现，只会有一个）
 *   3. 获取 IP 后启动 SNTP，将墙钟时间同步为北京时间 (UTC+8)
 *   4. 同步完成后立刻断开 WiFi 并关闭射频，避免占用 CPU / 产生
 *      额外干扰
 *
 * 设计目的：
 *   - 上电时立刻授时一次（避免比赛过程中有网络延迟），之后所有
 *     `time(NULL)` 返回的就是真实墙钟时间
 *   - LoRa 发包里的时间戳因此是准确的
 *   - 比赛持续时间很短（几分钟），不需要周期性再同步
 */

#ifndef WIFI_TIME_H
#define WIFI_TIME_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阻塞式做一次网络授时
 *
 * 内部流程：
 *   init nvs -> init netif -> init wifi(STA) -> scan ->
 *   connect one of the candidates -> wait IP -> SNTP sync ->
 *   disconnect -> deinit wifi
 *
 * @param timeout_ms 整体超时（毫秒）；超时则放弃
 * @return
 *   - ESP_OK           同步成功，time(NULL) 已可信
 *   - ESP_ERR_TIMEOUT  超时（WiFi 找不到 / 连不上 / NTP 没响应）
 *   - 其他 ESP 错误码
 */
esp_err_t wifi_time_sync_blocking(int timeout_ms);

/**
 * @brief 查询本次开机是否完成过网络授时
 */
bool wifi_time_is_synced(void);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_TIME_H */
