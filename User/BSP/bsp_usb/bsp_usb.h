/**
 * @file drv_usb.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的USB通信初始化与配置流程
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2025-08-13 1.1 适配达妙MC02板
 *
 * @copyright USTC-RoboWalker (c) 2023-2025
 *
 */

/**
 * 双缓冲接收部分位于usbd_cdc_if.c中, 需要在usbd_cdc_if.c中, 如有需要可在此处修改
 * 具体函数为 static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)
 * 此外, 为保证编译通过, user-include部分中, 需要额外声明 typedef int bool
 */

#pragma once

/* Includes ------------------------------------------------------------------*/
#include "bsp_dwt.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx_hal.h"
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

/* Exported macros -----------------------------------------------------------*/

// 缓冲区字节长度
#define USB_BUFFER_SIZE 512

// USB发送队列深度与单帧最大字节数(全速Bulk单包上限64B)
#define USB_TX_QUEUE_DEPTH 8U
#define USB_TX_FRAME_MAX_SIZE 64U

/* Exported types ------------------------------------------------------------*/

/**
 * @brief UART通信接收回调函数数据类型
 *
 */
typedef void (*usb_callback)(uint8_t *buffer, uint16_t length);

/**
 * @brief USB通信处理结构体
 */
struct struct_usb_manage_object
{
    UART_HandleTypeDef *uart_handler;
    usb_callback callback_function;

    // 双缓冲适配的缓冲区以及当前激活的缓冲区
    uint8_t rx_buffer_0[USB_BUFFER_SIZE];
    uint8_t rx_buffer_1[USB_BUFFER_SIZE];
    uint8_t *rx_buffer_active;
    uint8_t *rx_buffer_ready; // 另一个缓冲区, 用于接收数据时切换

    // 接收时间戳
    uint64_t rx_time_stamp;
};

/**
 * @brief USB发送队列运行统计(供调试/EmberProbe观测)
 */
typedef struct
{
    volatile uint32_t accepted;   // 成功入队帧数(含队列满时淘汰旧帧后接收的新帧)
    volatile uint32_t overflow;   // 队列满时丢弃最旧帧的次数
    volatile uint32_t dropped;    // 总丢帧次数(含overflow/未就绪/非法参数)
    volatile uint32_t started;    // 成功启动USB传输次数
    volatile uint32_t busy;       // CDC_Transmit_HS返回忙或失败的次数
    volatile uint32_t completed;  // USB发送完成回调次数
    volatile uint8_t  depth;      // 当前排队槽位数(不含在途帧)
    volatile uint8_t  max_depth;  // 历史最大排队深度
    volatile uint8_t  in_flight;  // 是否存在在途传输
} usb_tx_stats_t;

/**
 * @brief bsp_usb_transmit返回值标志(位掩码)
 * @note 0x01表示无异常; 其余位表示异常, 可组合
 */
typedef enum
{
    USB_Tx_Status_Ok = 0x01,            // 正常入队
    USB_Tx_Status_USB_Not_Ready = 0x02, // USB未枚举/未就绪, 未入队
    USB_Tx_Status_Queue_Overflow = 0x04,// 队列满, 淘汰最旧帧后入队
    USB_Tx_Status_Invalid_Param = 0x08, // 参数非法, 未入队
    USB_Tx_Status_CDC_Busy = 0x10,      // CDC启动忙/失败, 帧留在队列稍后重试
} usb_tx_status_e;

/* Exported variables --------------------------------------------------------*/

extern bool init_finished;

extern struct struct_usb_manage_object usb0_manage_object;

extern usb_tx_stats_t usb_tx_stats;

/* Exported function declarations --------------------------------------------*/
// 本头文件被C(usbd_cdc_if.c)与C++文件共同包含, 需C链接保证跨语言调用
#ifdef __cplusplus
extern "C" {
#endif

void bsp_usb_init(usb_callback callback_function);

uint8_t bsp_usb_transmit(uint8_t *data, uint16_t length);

// 返回值: USB_Tx_Status_* 位掩码组合, 0x01表示正常入队

void bsp_usb_receive_callback(uint16_t size);

void bsp_usb_tx_reset(void);

void bsp_usb_tx_complete(void);

#ifdef __cplusplus
}
#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/