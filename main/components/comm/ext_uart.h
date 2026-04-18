/**
 * @file ext_uart.h
 * @brief 预留 UART 接口（未来与第二主机通讯）
 *
 * 连接：ESP32-S3 UART1 (TX=GPIO17, RX=GPIO18)，波特率 115200 8N1
 * 当前阶段：
 *   - 完成 UART 初始化
 *   - 提供发送/接收示例函数
 *   - 预留一个后台任务（默认不启动），作为将来实现协议的位置
 */

#ifndef EXT_UART_H
#define EXT_UART_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化预留 UART（UART1 @ 115200 8N1） */
esp_err_t ext_uart_init(void);

/** 同步发送一串字节 */
esp_err_t ext_uart_send(const uint8_t *data, size_t len);

/**
 * @brief 同步读取最多 max_len 字节，超时返回实际读到的字节数
 * @param buf        输出缓冲
 * @param max_len    缓冲大小
 * @param timeout_ms 超时
 * @return 实际读取字节数（0 代表超时无数据，-1 代表错误）
 */
int ext_uart_read(uint8_t *buf, size_t max_len, int timeout_ms);

/**
 * @brief 启动一个简单的后台任务，循环打印接收的数据（调试用）
 *        用户可基于此扩展成完整的协议解析。
 */
void ext_uart_start_echo_task(void);

#ifdef __cplusplus
}
#endif

#endif /* EXT_UART_H */
