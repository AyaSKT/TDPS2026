/**
 * @file lora_ewm22a.h
 * @brief 亿佰特 EWM22A-900BWL22S LoRa 模块驱动
 *
 * 驱动思路（详见实现说明）：
 *   - 使用 ESP32-S3 UART0 与模块通讯，波特率 115200 8N1
 *   - WAKE 拉高默认，仅在需要唤醒深度休眠时短暂拉低
 *   - AUX 作为"就绪指示"：低=忙（上电自检 / 发送中 / 接收缓冲未清空）
 *   - LINK 作为 BLE/WIFI 连接状态指示（LoRa 任务不关心）
 *   - 通过 AT 指令（datasheet 第 5 章）配置模块：
 *       * AT+HMODE=0   进入配置模式
 *       * AT+HMODE=1   进入 UART/LoRa 透传模式
 *     配置成功后，任何写入 UART0 的数据将被自动走 LoRa 发出。
 *
 * 比赛数据发送接口：
 *   - lora_send_match_packet() 组装"队伍编号 / 队伍名称 / 时间 /
 *     比赛经过时间(minutes:seconds)"文本并透传发送。
 *
 * 说明：
 *   - 模块默认参数（信道 0x12 -> 868.125MHz, 22dBm, 2.4Kbps, 0x0000 地址）
 *     若与接收端不同，需在出厂前用 AT 命令一次性配置好；本驱动默认不改动
 *     这些无线参数，只负责切换工作模式到透传。
 */

#ifndef LORA_EWM22A_H
#define LORA_EWM22A_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 LoRa 驱动
 *        - 初始化 UART0、AUX / LINK / WAKE 引脚
 *        - 通过 WAKE 引脚做一次唤醒
 *        - 尝试发送 "AT+HMODE=1" 切换到 UART/LoRa 透传模式
 *          （若模块已经处于透传模式，该 AT 文本会被当作数据发出，无害）
 *
 * @return ESP_OK / 错误码
 */
esp_err_t lora_init(void);

/**
 * @brief 标记比赛开始时刻（记录 esp_timer 的当前值）
 *        后续发送 payload 时会据此计算 minutes:seconds。
 *        如果不调用，默认比赛开始 = app_main 启动时刻。
 */
void lora_match_mark_start(void);

/**
 * @brief 发送一条符合比赛要求的数据帧
 *        文本格式（示例）：
 *            "TIME=2026-04-17 10:12:34;TEAM=Team-01;NAME=TDPS_Team_Name;ELAPSED=02:31\n"
 *        队伍编号 / 名称来自 app_config.h，时间由 esp_timer 生成。
 *
 * @note 如果需要通过 arch 的接收器做精确触发，可在小车过 arch 前后
 *       多次调用本函数。
 *
 * @return ESP_OK / 错误码
 */
esp_err_t lora_send_match_packet(void);

/**
 * @brief 透传发送任意字节 buf 到 LoRa 空中
 *        内部会等待 AUX 变为高电平后再发，避免覆盖模块缓冲。
 */
esp_err_t lora_send_raw(const uint8_t *buf, size_t len);

/**
 * @brief 读取 AUX 当前电平（1=空闲 0=忙）
 */
int lora_read_aux(void);

/**
 * @brief 读取 LINK 当前电平
 */
int lora_read_link(void);

#ifdef __cplusplus
}
#endif

#endif /* LORA_EWM22A_H */
