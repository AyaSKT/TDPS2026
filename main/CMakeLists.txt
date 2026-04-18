# ==================================================================
# main 组件注册
# 源码按功能分组，放在 components/ 子目录下：
#   components/radar  -> HLK-LD2451 24GHz 雷达驱动
#   components/comm   -> 无线/有线通讯相关 (LoRa + 预留 UART + WiFi授时)
# 头文件所在目录都加入 INCLUDE_DIRS，main.c 内可以直接
# #include "radar_ld2451.h" / "lora_ewm22a.h" / "ext_uart.h" / "wifi_time.h"
# ==================================================================

idf_component_register(
    SRCS
        "main.c"
        "components/radar/radar_ld2451.c"
        "components/comm/lora_ewm22a.c"
        "components/comm/ext_uart.c"
        "components/comm/wifi_time.c"
    INCLUDE_DIRS
        "."
        "components/radar"
        "components/comm"
    REQUIRES
        esp_driver_uart
        esp_driver_gpio
        esp_timer
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        lwip
        log
        freertos
)
