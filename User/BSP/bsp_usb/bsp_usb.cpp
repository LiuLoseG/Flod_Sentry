/**
 * @file drv_usb.cpp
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
 * 由于Cube中 usbd_cdc_if.c 文件为C, 而我们用的是C++, 所以需将该文件扩展名改为cpp
 * static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len) 函数为实际接收回调函数, 在该文件中
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_usb.h"

static_assert(USB_TX_FRAME_MAX_SIZE == CDC_DATA_FS_MAX_PACKET_SIZE,
              "USB_TX_FRAME_MAX_SIZE与全速CDC Bulk最大包长不一致");

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/**
 * @brief USB发送队列单帧结构
 */
typedef struct
{
    uint8_t data[USB_TX_FRAME_MAX_SIZE];
    uint16_t len;
} usb_tx_frame_t;

/* Private variables ---------------------------------------------------------*/

struct_usb_manage_object usb0_manage_object = {nullptr};
usb_tx_stats_t usb_tx_stats = {0};

static usb_tx_frame_t usb_tx_queue[USB_TX_QUEUE_DEPTH];
static usb_tx_frame_t usb_tx_active;
static volatile uint8_t usb_tx_head = 0U;
static volatile uint8_t usb_tx_tail = 0U;
static volatile uint8_t usb_tx_queue_count = 0U;
static volatile uint8_t usb_tx_in_flight = 0U;

// USB设备句柄, 由 usbd_cdc_if.c 中定义
extern USBD_HandleTypeDef hUsbDeviceHS;
// USB接收缓冲区, 由 usbd_cdc_if.c 中定义(注意大小写: UserRxBufferHS)
extern uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/* Private function declarations ---------------------------------------------*/

static uint32_t usb_tx_lock(void);
static void usb_tx_unlock(uint32_t primask);
static bool usb_tx_ready(void);
static uint8_t usb_tx_kick_locked(void);

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 进入USB发送队列临界区(保存/恢复PRIMASK, 任务与USB中断共用)
 */
static uint32_t usb_tx_lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 * @brief 退出USB发送队列临界区
 */
static void usb_tx_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 * @brief 判断USB CDC是否已枚举并配置完成, 避免未枚举时访问空pClassData
 */
static bool usb_tx_ready(void)
{
    return (hUsbDeviceHS.pClassData != nullptr) &&
           (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED);
}

/**
 * @brief 在临界区内尝试启动队列头帧的USB传输
 * @note 调用前需持有usb_tx_lock; 帧先拷贝到独立在途缓冲区, 使队列槽位可在满队列时可回收
 * @retval 0: 无需启动或启动成功; 1: CDC启动忙/失败
 */
static uint8_t usb_tx_kick_locked(void)
{
    if ((usb_tx_in_flight != 0U) || (usb_tx_queue_count == 0U))
    {
        return 0U;
    }
    if (!usb_tx_ready())
    {
        return 0U;
    }

    const usb_tx_frame_t *frame = &usb_tx_queue[usb_tx_head];
    memcpy(&usb_tx_active, frame, sizeof(usb_tx_frame_t));

    const uint8_t result = CDC_Transmit_HS(usb_tx_active.data, usb_tx_active.len);
    if (result == USBD_OK)
    {
        usb_tx_in_flight = 1U;
        usb_tx_head = (uint8_t)((usb_tx_head + 1U) % USB_TX_QUEUE_DEPTH);
        usb_tx_queue_count--;
        usb_tx_stats.started++;
        usb_tx_stats.depth = usb_tx_queue_count;
        usb_tx_stats.in_flight = 1U;
        return 0U;
    }

    // 启动失败时不弹出队首, 等待下次入队或完成回调重试
    usb_tx_stats.busy++;
    return 1U;
}

/**
 * @brief 初始化USB
 *
 * @param Callback_Function 处理回调函数
 */
void bsp_usb_init(usb_callback callback_function)
{
    usb0_manage_object.callback_function = callback_function;

    usb0_manage_object.rx_buffer_active = UserRxBufferHS;

    bsp_usb_tx_reset();
}

/**
 * @brief 将数据帧加入USB发送队列(非阻塞)
 *
 * @param data 被发送的数据指针
 * @param length 数据长度, 不超过USB_TX_FRAME_MAX_SIZE
 * @retval USB_Tx_Status_* 位掩码组合, 0x01表示正常入队
 * @note 队列满时丢弃最旧排队帧并接收最新帧, 被保留的帧保持先进先出顺序
 */
uint8_t bsp_usb_transmit(uint8_t *data, uint16_t length)
{
    if ((data == nullptr) || (length == 0U) || (length > USB_TX_FRAME_MAX_SIZE))
    {
        const uint32_t primask = usb_tx_lock();
        usb_tx_stats.dropped++;
        usb_tx_unlock(primask);
        return USB_Tx_Status_Invalid_Param;
    }

    uint8_t result = 0U;
    const uint32_t primask = usb_tx_lock();
    if (!usb_tx_ready())
    {
        usb_tx_stats.dropped++;
        usb_tx_unlock(primask);
        return USB_Tx_Status_USB_Not_Ready;
    }

    if (usb_tx_queue_count >= USB_TX_QUEUE_DEPTH)
    {
        // 丢弃最旧排队帧, 为新帧腾出槽位, 避免主机恢复后发送过期数据
        usb_tx_head = (uint8_t)((usb_tx_head + 1U) % USB_TX_QUEUE_DEPTH);
        usb_tx_queue_count--;
        usb_tx_stats.overflow++;
        usb_tx_stats.dropped++;
        result |= USB_Tx_Status_Queue_Overflow;
    }

    usb_tx_frame_t *slot = &usb_tx_queue[usb_tx_tail];
    memcpy(slot->data, data, length);
    slot->len = length;
    usb_tx_tail = (uint8_t)((usb_tx_tail + 1U) % USB_TX_QUEUE_DEPTH);
    usb_tx_queue_count++;
    usb_tx_stats.accepted++;
    usb_tx_stats.depth = usb_tx_queue_count;
    if (usb_tx_queue_count > usb_tx_stats.max_depth)
    {
        usb_tx_stats.max_depth = usb_tx_queue_count;
    }

    if (usb_tx_kick_locked() != 0U)
    {
        result |= USB_Tx_Status_CDC_Busy;
    }
    usb_tx_unlock(primask);

    if (result == 0U)
    {
        result = USB_Tx_Status_Ok;
    }
    return result;
}

/**
 * @brief 清空USB发送队列及统计(初始化/重新枚举时调用)
 */
void bsp_usb_tx_reset(void)
{
    const uint32_t primask = usb_tx_lock();
    usb_tx_head = 0U;
    usb_tx_tail = 0U;
    usb_tx_queue_count = 0U;
    usb_tx_in_flight = 0U;
    usb_tx_stats.accepted = 0U;
    usb_tx_stats.overflow = 0U;
    usb_tx_stats.dropped = 0U;
    usb_tx_stats.started = 0U;
    usb_tx_stats.busy = 0U;
    usb_tx_stats.completed = 0U;
    usb_tx_stats.depth = 0U;
    usb_tx_stats.max_depth = 0U;
    usb_tx_stats.in_flight = 0U;
    usb_tx_unlock(primask);
}

/**
 * @brief USB发送完成回调, 用于续传队列中的下一帧
 * @note 由CDC_TransmitCplt_HS调用(USB中断上下文)
 */
void bsp_usb_tx_complete(void)
{
    const uint32_t primask = usb_tx_lock();
    if (usb_tx_in_flight != 0U)
    {
        usb_tx_in_flight = 0U;
        usb_tx_stats.in_flight = 0U;
        usb_tx_stats.completed++;
    }

    // 无论是否为队列帧的完成回调, 都尝试续传队首, 兼容其他CDC发送者
    (void)usb_tx_kick_locked();
    usb_tx_unlock(primask);
}

/**
 * @brief 自己写的USB通信下一轮接收开启前回调函数, 非HAL库回调函数
 *
 * @param Size 接收数据长度
 */
void bsp_usb_receive_callback(uint16_t size)
{
    if (!init_finished)
    {
        USBD_CDC_SetRxBuffer(&hUsbDeviceHS, usb0_manage_object.rx_buffer_active);
        USBD_CDC_ReceivePacket(&hUsbDeviceHS);
        return;
    }

    // 自设双缓冲USB
    usb0_manage_object.rx_buffer_ready = usb0_manage_object.rx_buffer_active;
    if (usb0_manage_object.rx_buffer_active == usb0_manage_object.rx_buffer_0)
    {
        usb0_manage_object.rx_buffer_active = usb0_manage_object.rx_buffer_1;
    }
    else
    {
        usb0_manage_object.rx_buffer_active = usb0_manage_object.rx_buffer_0;
    }

    usb0_manage_object.rx_time_stamp = bsp_dwt_get_timeline_ms();

    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, usb0_manage_object.rx_buffer_active);
    USBD_CDC_ReceivePacket(&hUsbDeviceHS);

    if (usb0_manage_object.callback_function != nullptr)
    {
        usb0_manage_object.callback_function(usb0_manage_object.rx_buffer_ready, size);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/