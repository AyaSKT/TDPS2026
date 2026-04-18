/**
 * @file app_config.h
 * @brief 项目全局配置集中管理
 *
 * 本文件集中存放所有可配置的"编译期常量"：
 *   - 比赛相关信息（队伍编号、队伍名称）
 *   - 两个模块用到的 GPIO 引脚
 *   - 两个模块所使用的 UART 端口编号 / 波特率
 *   - 预留 UART 的 GPIO 引脚
 *
 * 修改本文件即可调整全工程的接口映射，无需去翻具体驱动源码。
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "driver/uart.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================
 *                比赛 / 队伍相关配置（LoRa 上报内容）
 * 这些字段最终会组装到 LoRa 数据帧里，通过 arch 下方的接收
 * 器接收。比赛现场可以直接改这几个宏即可。
 * ========================================================== */

/** 队伍编号（字符串形式，便于直接拼 payload） */
#define APP_TEAM_ID_STR     "Team-26"

/** 队伍名称 */
#define APP_TEAM_NAME_STR   "Galgame"

/* ==========================================================
 *                WiFi + SNTP 网络授时配置
 * 开机后用 WiFi 通过 NTP 获取真实墙钟时间；同步完立刻关 WiFi。
 * 可配置两个候选 SSID（比赛现场这两个网络不会同时出现，代码会
 * 自动扫描并连接能找到的那一个；都找不到则跳过授时，后续时间
 * 戳仍是 1970 基准，但 elapsed 仍正确）。
 * ========================================================== */

/* 候选 WiFi 1（优先尝试） */
#define APP_WIFI1_SSID      "SYL"
#define APP_WIFI1_PASS      ""   /* 如果有密码请填这里 */

/* 候选 WiFi 2 */
#define APP_WIFI2_SSID      "SHQ-Public"
#define APP_WIFI2_PASS      ""   /* 公共 wifi，一般无密码；如有请填 */

/* NTP 服务器（国内优先阿里云，失败 fallback 到公共池） */
#define APP_NTP_SERVER_1    "ntp.aliyun.com"
#define APP_NTP_SERVER_2    "cn.pool.ntp.org"
#define APP_NTP_SERVER_3    "pool.ntp.org"

/* 时区：北京 / 中国大陆 UTC+8 */
#define APP_TZ_STRING       "CST-8"

/* 授时总超时（扫描 + 连 WiFi + NTP 同步），单位 ms */
#define APP_WIFI_TIME_TIMEOUT_MS   20000

/* ==========================================================
 *                HLK-LD2451 24GHz 雷达配置
 * 连接：
 *   ESP32-S3 GPIO9  -> 雷达 RX (即 ESP TX)
 *   ESP32-S3 GPIO10 -> 雷达 TX (即 ESP RX)
 *   ESP32-S3 GPIO11 -> 雷达 OT1 (目标指示引脚，高电平=有目标靠近)
 * UART：使用 UART2 (ESP32-S3 共有 UART0/1/2 三个控制器)
 * 波特率：115200 8N1（datasheet 默认）
 * ========================================================== */

#define RADAR_UART_PORT     UART_NUM_2
#define RADAR_UART_BAUD     115200
#define RADAR_UART_TX_GPIO  GPIO_NUM_9     /* ESP TX -> 雷达 RX */
#define RADAR_UART_RX_GPIO  GPIO_NUM_10    /* ESP RX <- 雷达 TX */
#define RADAR_OT1_GPIO      GPIO_NUM_11    /* OT1 输入，3.3V 电平 */

/* 雷达参数默认配置（详见 datasheet 1.2.3 章节）。
 * 比赛场景障碍物距离很近，这里默认配一个合理值：
 *   - 最远检测距离 10m
 *   - 方向：靠近+远离都检测
 *   - 最小运动速度 0 km/h（场景内可能静止/极低速）
 *   - 无目标延迟 2s
 */
#define RADAR_DEF_MAX_DISTANCE_M    10      /* 范围 0x0A~0xFF */
#define RADAR_DEF_DIRECTION         0x02    /* 0:远离 1:靠近 2:两者 */
#define RADAR_DEF_MIN_SPEED_KMH     0       /* 0~0x78 */
#define RADAR_DEF_NO_TARGET_DELAY_S 2       /* 0~0xFF */

/* 灵敏度默认值（详见 datasheet 1.2.5 章节） */
#define RADAR_DEF_TRIGGER_TIMES     1       /* 1~0x0A，默认 1 */
#define RADAR_DEF_SNR_LEVEL         0       /* 0=程序默认(4)；3~8 可配 */

/* ==========================================================
 *                EWM22A-900BWL22S LoRa 模块配置
 * 连接：
 *   ESP32-S3 UART0 -> LoRa UART (默认 TX=GPIO43 RX=GPIO44)
 *   ESP32-S3 GPIO5 -> LoRa AUX  (输入)
 *   ESP32-S3 GPIO6 -> LoRa LINK (输入)
 *   ESP32-S3 GPIO7 -> LoRa WAKE (输出，低电平唤醒深度休眠)
 * 波特率：115200 8N1（datasheet 默认）
 *
 * 注意：ESP-IDF 的控制台日志已通过 sdkconfig 切到 USB Serial/JTAG
 *       所以 UART0 可完全供 LoRa 使用，不会被 ESP_LOG 污染。
 * ========================================================== */

#define LORA_UART_PORT      UART_NUM_0
#define LORA_UART_BAUD      115200
#define LORA_UART_TX_GPIO   GPIO_NUM_43    /* ESP32-S3 UART0 默认 TX */
#define LORA_UART_RX_GPIO   GPIO_NUM_44    /* ESP32-S3 UART0 默认 RX */

#define LORA_PIN_AUX        GPIO_NUM_5     /* 输入：模块忙/就绪指示 */
#define LORA_PIN_LINK       GPIO_NUM_6     /* 输入：BLE/WIFI 连接状态 */
#define LORA_PIN_WAKE       GPIO_NUM_7     /* 输出：低电平唤醒深度休眠 */

/* ==========================================================
 *                预留串口（未来第二主机通讯用）
 * 连接：
 *   ESP32-S3 UART1 -> 外部主机 (TX=GPIO17 RX=GPIO18)
 * ========================================================== */

#define EXT_UART_PORT       UART_NUM_1
#define EXT_UART_BAUD       115200
#define EXT_UART_TX_GPIO    GPIO_NUM_17
#define EXT_UART_RX_GPIO    GPIO_NUM_18

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_H */
