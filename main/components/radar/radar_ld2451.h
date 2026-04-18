/**
 * @file radar_ld2451.h
 * @brief HLK-LD2451 24GHz 车辆状态检测雷达驱动（ESP-IDF）
 *
 * 本驱动严格按《HLK-LD2451 串口通信协议 V1.03》+《HLK-LD2451 使用手册 V1.03》实现：
 *   - 配置命令帧格式：FD FC FB FA | len(2B) | data | 04 03 02 01
 *   - ACK 帧格式：    FD FC FB FA | len(2B) | data | 04 03 02 01
 *   - 上报数据帧：    F4 F3 F2 F1 | len(2B) | data | F8 F7 F6 F5
 *
 * 驱动能力：
 *   - 初始化 UART2 和 OT1 GPIO
 *   - 下发"使能配置/结束配置/设置检测参数/灵敏度/读版本"等命令
 *   - 后台任务持续接收并解析上报帧，回调给业务层
 *   - 提供轮询 OT1 目标指示电平的辅助函数
 *
 * 当前阶段：目标左右识别算法 **尚未实现**，驱动只把解析结果
 *           （目标数量、每个目标的角度/距离/速度方向/速度/SNR）
 *           送到回调/打印，便于后续上层实现识别算法。
 */

#ifndef RADAR_LD2451_H
#define RADAR_LD2451_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 单个目标信息（对应 datasheet 1.3.1 中的 5 字节"目标 N 信息"） */
typedef struct {
    int8_t   angle_deg;        /* 角度，原始值-0x80，单位：度 */
    uint8_t  distance_m;       /* 距离，单位：米，0~100 */
    uint8_t  speed_direction;  /* 0:远离 1:靠近 */
    uint8_t  speed_kmh;        /* 速度，单位 km/h，0~120 */
    uint8_t  snr;              /* 信噪比，0~255 */
} ld2451_target_t;

/** LD2451 上报的一帧解析结果 */
typedef struct {
    uint8_t         alarm;           /* 报警信息：0 无靠近 / 1 有靠近 */
    uint8_t         target_count;    /* 目标数量 */
    ld2451_target_t targets[8];      /* datasheet 未明确最大数量，8 足够比赛使用 */
} ld2451_report_t;

/** 目标数据帧回调：后台接收任务每收到一帧完整报文就回调一次 */
typedef void (*ld2451_report_cb_t)(const ld2451_report_t *report);

/**
 * @brief 初始化 LD2451 驱动
 *        - 安装 UART2 驱动
 *        - 配置 OT1 GPIO 为输入
 *        - 启动后台接收任务
 *
 * @param cb   目标数据回调（可传 NULL，则只做内部日志）
 * @return     ESP_OK / ESP 错误码
 */
esp_err_t ld2451_init(ld2451_report_cb_t cb);

/**
 * @brief 使能配置模式（发送任何配置命令前必须先调用）
 * @return 成功返回 ESP_OK
 */
esp_err_t ld2451_enable_config(void);

/**
 * @brief 结束配置模式，雷达恢复上报数据
 */
esp_err_t ld2451_end_config(void);

/**
 * @brief 下发目标检测参数（命令字 0x0002）
 * @param max_distance_m       最远检测距离 (0x0A~0xFF, 单位 m)
 * @param direction            0:仅远离 1:仅靠近 2:都检测
 * @param min_speed_kmh        最小运动速度 (0~0x78)
 * @param no_target_delay_s    无目标延迟 (0~0xFF, 单位 s)
 */
esp_err_t ld2451_set_detect_params(uint8_t max_distance_m,
                                   uint8_t direction,
                                   uint8_t min_speed_kmh,
                                   uint8_t no_target_delay_s);

/**
 * @brief 下发灵敏度参数（命令字 0x0003）
 * @param trigger_times  累积触发次数 1~0x0A
 * @param snr_level      信噪比阈值 0(程序默认=4) 或 3~8
 */
esp_err_t ld2451_set_sensitivity(uint8_t trigger_times, uint8_t snr_level);

/**
 * @brief 查询固件版本（命令字 0x00A0），仅将结果打印到日志
 */
esp_err_t ld2451_query_firmware(void);

/**
 * @brief 读取 OT1 当前电平（1 = 有目标靠近， 0 = 无）
 *        datasheet 明确：OT1 首次启动时会连续输出 3 次高低电平，
 *        上层若要用此信号需自行过滤启动脉冲。
 */
int ld2451_read_ot1(void);

#ifdef __cplusplus
}
#endif

#endif /* RADAR_LD2451_H */
