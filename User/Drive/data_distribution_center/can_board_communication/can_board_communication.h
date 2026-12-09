/**
 * @file can_board_communication.h
 * @author Robin Liu (19038200162@163.com)
 * @brief can板间通讯设计
 * @note 该模块实现了板间通信的发送和接收功能，支持多板间通信的注册和数据处理。通过该模块，各个板子可以通过CAN总线进行数据交换，实现协同工作。
 * @date 2026-09-08
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */
#pragma once

#include "bsp_can.h"
#include "user_lib.h"
#include "crc8_crc16.h"

/**
 * @brief 板间通讯状态枚举
 */
typedef enum
{
    Board_Communication_Status_Disable = 0,
    Board_Communication_Status_Enable = 1,
} board_communication_status_e;

/**
 * @brief 云台发送给底盘的数据结构体
 */
typedef struct __attribute__((packed))
{
    // 控制模式(0x00: 底盘无力模式, 0x01: 底盘跟随模式，0x02: 底盘小陀螺模式, 0x03: 底盘自由移动模式)
    uint8_t control_mode;  
    // 底盘电机x方向线速度(单位: m/s)
    int16_t vx;
    // 底盘y方向线速度(单位: m/s)
    int16_t vy;
    // 底盘旋转角速度(单位: rad/s)
    int16_t vz;
    // 底盘旋转矩阵的偏转角度(单位: rad)
    int16_t rotation_matrix_yaw;
} gimbal_to_chassis_data_t;

/**
 * @brief 底盘发送给云台的数据结构体
 */
typedef struct
{
    int16_t vx;          // 底盘x方向移动路程(单位: m/s)
    int16_t vy;          // 底盘y方向移动路程(单位: m/s)
    int16_t vw;          // 底盘旋转偏航角(单位: rad/s)
} chassis_to_gimbal_data_t;

/**
 * @brief can板间通讯类
 */
class can_board_communication_class
{
public:

    // 初始化函数
    void init(const FDCAN_HandleTypeDef *hcan, const uint16_t &__can_id = 0x16, const uint16_t &__master_id = 0x6, const uint16_t &__transmit_frequency = 1000);

    // 获取板间通讯状态(在线/离线)
    inline board_communication_status_e get_status() const;

/*--------------------------------------------------设置板间通讯参数----------------------------------------------------*/
    inline uint16_t get_can_id(void) const;
    inline uint16_t get_master_id(void) const;

    inline uint8_t get_tx_data_len(void) const;
    inline uint8_t get_rx_data_len(void) const;

    inline uint16_t get_transmit_frequency(void) const;
    inline uint32_t get_time_stamp(void) const;

    inline uint32_t get_rx_time_stamp(void) const;
    inline bool is_chassis_data_fresh(const uint32_t &__timeout_ms) const;

    inline float get_chassis_vx(void) const;
    inline float get_chassis_vy(void) const;
    inline float get_chassis_vw(void) const;

    inline uint8_t get_control_mode(void) const;
    inline float get_vx_control(void) const;
    inline float get_vy_control(void) const;
    inline float get_vz_control(void) const;
    inline float get_rotation_matrix_yaw_control(void) const;

/*--------------------------------------------------设置板间通讯参数----------------------------------------------------*/
    inline void set_can_id(const uint16_t &__can_id);
    inline void set_master_id(const uint16_t &__master_id);

    inline void set_tx_data_len(const uint8_t &__tx_data_len);
    inline void set_rx_data_len(const uint8_t &__rx_data_len);

    inline void set_transmit_frequency(const uint16_t &__transmit_frequency);

    inline void set_chassis_vx(const float &__chassis_vx);
    inline void set_chassis_vy(const float &__chassis_vy);
    inline void set_chassis_vw(const float &__chassis_vw);

/*------------------------------------------------------解析函数--------------------------------------------------------*/
     // can板间通讯，存活检测函数(检查是否有新数据接收)    
    void alive_check(void); 

    // can板间通讯，接收原始数据获取函数(获取原始数据)
    void rx_packet(void);

    // can板间通讯，数据接收解析函数(解包)
    void rx_unpack(void);

    // can板间通讯，打包发送数据函数(整包发送数据)
    void transmit_data(void);
    
protected:
    // 初始化相关常量

    // 绑定的CAN
    volatile FDCAN_RxFrame_TypeDef *can_rx_frame;

    // 常量

    // 帧头(协议规定 0x5A)
    static constexpr uint8_t Sof_Header = 0x5A; 
    // 帧尾(协议规定 0x55)
    static constexpr uint8_t Eof_Tail = 0x55;

    // 数据段最大长度
    static constexpr uint8_t Can_Information_Size = 60;
    // 数据协议段长度(包含帧头(1byte)、数据长度(1byte)、CRC8(1byte)、帧尾(1byte))
    static constexpr uint8_t Can_Protocol_Size = 4;

    // 本板接收CAN ID(从ID)
    uint16_t can_id = 0x6;
    // 本板发送CAN ID(主ID)
    uint16_t master_id = 0x16;

    // 内部变量

    // 发送数据长度(数据段长度)
    uint8_t tx_data_len = 6;
    // 接收数据长度(数据段)
    uint8_t rx_data_len = 9; 

    // 发送频率(默认500Hz)
    uint16_t transmit_frequency = 500; 
    // 发送时间戳
    uint32_t time_stamp = 0; 

    // 最近一次有效接收帧的接收时刻(HAL tick, ms), 用于新鲜度检查
    volatile uint32_t rx_time_stamp = 0;

    // 当前时刻的接收flag
    uint32_t flag = 0;
    // 前一时刻的接收flag
    uint32_t pre_flag = 0;

    // 板间通讯状态
    board_communication_status_e board_communication_status = Board_Communication_Status_Disable;  

    // 输出量

    // 控制模式 (0x00: 底盘无力模式, 0x01: 底盘跟随模式，0x02: 底盘小陀螺模式)
    uint8_t control_mode;  
    // 底盘x方向线速度控制量
    float vx_control;
    // 底盘y方向线速度控制量  
    float vy_control;  
    // 底盘旋转角速度控制量
    float vz_control;  
    // 底盘旋转矩阵的偏转角度控制量
    float rotation_matrix_yaw_control;

    // 底盘接收到的云台控制数据
    gimbal_to_chassis_data_t rx_data;  

    // 读变量

    // 接收缓冲区(帧头 + 数据长度 + 数据段 + crc8 + 帧尾)
    uint8_t rx_packet_buf[Can_Information_Size + Can_Protocol_Size]; 
    // 解析处理的数据段
    uint8_t rx_unpack_buf[Can_Information_Size];

    volatile uint8_t recv_state = 0;                  // 接收状态
    volatile uint8_t cur_recv_len = 0;                // 当前已接收数据长度
    volatile uint8_t update_flag = 0;                 // 数据更新标志位

    // 写变量

    // 底盘发送给云台的数据结构体
    float chassis_vx;     // 底盘x方向移动路程(单位: m/s)
    float chassis_vy;     // 底盘y方向移动路程(单位: m/s)
    float chassis_vw;   // 底盘旋转角速度(单位: rad/s)

    // 发送底盘数据给云台
    chassis_to_gimbal_data_t tx_data;  

    // 读写变量

    // 一帧can报文发送缓冲区
    uint8_t tx_can_frame[8];
    // 发送缓冲区(协议 + 数据段)最大长度缓存区
    uint8_t tx_packet_buf[Can_Information_Size + Can_Protocol_Size]; // 发送缓冲区(帧头 + 数据段)

    // 内部函数

    // 发送数据解析转换函数(真实的控制数据转换为协议数据)
    void can_comm_tx_transformation(void);

    // can接收数据缓冲区数据复位函数
    void can_comm_rx_reset(void);
    
};

/**
 * @brief 获取can板间通讯类的板间通讯状态
 * @note 检查板间通讯是否正常, 如果没有新数据接收，则认为板间通讯异常。
 * @retval boad_communication_status_e: 板间通讯状态
 */
inline board_communication_status_e can_board_communication_class::get_status() const
{
    return board_communication_status;
}

/**
 * @brief 获取can板间通讯类的CAN ID
 * @retval uint16_t: 
 */
inline uint16_t can_board_communication_class::get_can_id(void) const
{
    return can_id;
}

/**
 * @brief 获取can板间通讯类的主ID
 * @retval uint16_t: 
 */
inline uint16_t can_board_communication_class::get_master_id(void) const
{
    return master_id;
}

/**
 * @brief 获取can板间通讯类的发送数据长度
 * @retval uint8_t: 
 */
inline uint8_t can_board_communication_class::get_tx_data_len(void) const
{
    return tx_data_len;
}

/**
 * @brief 获取can板间通讯类的接收数据长度
 * @retval uint8_t: 
 */
inline uint8_t can_board_communication_class::get_rx_data_len(void) const
{
    return rx_data_len;
}

/**
 * @brief 获取can板间通讯类的发送频率
 * @retval uint16_t: 
 */
inline uint16_t can_board_communication_class::get_transmit_frequency(void) const
{
    return transmit_frequency;
}

/**
 * @brief 获取can板间通讯类的发送时间戳
 * @retval uint32_t: 
 */
inline uint32_t can_board_communication_class::get_time_stamp(void) const
{
    return time_stamp;
}

/**
 * @brief 获取最近一次有效接收帧的时刻
 * @retval uint32_t: HAL tick(ms), 0 表示从未收到
 */
inline uint32_t can_board_communication_class::get_rx_time_stamp(void) const
{
    return rx_time_stamp;
}

/**
 * @brief 判断底盘数据是否新鲜
 * @param __timeout_ms 超时阈值(ms)
 * @retval true: 在阈值内收到过有效帧
 */
inline bool can_board_communication_class::is_chassis_data_fresh(const uint32_t &__timeout_ms) const
{
    if (rx_time_stamp == 0u)
    {
        return false;
    }

    return (uint32_t)(HAL_GetTick() - rx_time_stamp) <= __timeout_ms;
}

/**
 * @brief 获取can板间通讯的控制模式
 * @retval uint8_t: 
 */
inline uint8_t can_board_communication_class::get_control_mode(void) const
{
    return control_mode;
}

/**
 * @brief 获取can板间通讯类的底盘x方向线速度控制量
 * @retval float: 
 */
inline float can_board_communication_class::get_vx_control(void) const
{
    return vx_control;
}

/**
 * @brief 获取can板间通讯类的底盘y方向线速度控制量
 * @retval float: 
 */
inline float can_board_communication_class::get_vy_control(void) const
{
    return vy_control;
}

/**
 * @brief 获取can板间通讯类的底盘z方向线速度控制量
 * @retval float: 
 */
inline float can_board_communication_class::get_vz_control(void) const
{
    return vz_control;
}

/**
 * @brief 获取can板间通讯类的旋转矩阵偏航角控制量
 * @retval float: 
 */
inline float can_board_communication_class::get_rotation_matrix_yaw_control(void) const
{
    return rotation_matrix_yaw_control;
}

/**
 * @brief 获取底盘发送给云台的x方向移动速度
 * @retval float: 
 */
inline float can_board_communication_class::get_chassis_vx(void) const
{
    return chassis_vx;
}

/**
 * @brief 获取底盘发送给云台的y方向移动速度
 * @retval float: 
 */
inline float can_board_communication_class::get_chassis_vy(void) const
{
    return chassis_vy;
}

/**
 * @brief 获取底盘发送给云台的z方向旋转速度
 * @retval float: 
 */
inline float can_board_communication_class::get_chassis_vw(void) const
{
    return chassis_vw;
}

/**
 * @brief 设置can板间通讯类的CAN ID
 * @param __can_id 
 */
inline void can_board_communication_class::set_can_id(const uint16_t &__can_id)
{
    can_id = __can_id;
}

/**
 * @brief 设置can板间通讯类的主ID
 * @param __master_id 
 */
inline void can_board_communication_class::set_master_id(const uint16_t &__master_id)
{
    master_id = __master_id;
}

/**
 * @brief 设置can板间通讯类的发送数据长度
 * @param __tx_data_len 
 */
inline void can_board_communication_class::set_tx_data_len(const uint8_t &__tx_data_len)
{
    tx_data_len = __tx_data_len;
}

/**
 * @brief 设置can板间通讯类的接收数据长度
 * @param __rx_data_len 
 */
inline void can_board_communication_class::set_rx_data_len(const uint8_t &__rx_data_len)
{
    rx_data_len = __rx_data_len;
}

/**
 * @brief 设置can板间通讯类的发送频率
 * @param __transmit_frequency 
 */
inline void can_board_communication_class::set_transmit_frequency(const uint16_t &__transmit_frequency)
{
    transmit_frequency = __transmit_frequency;
}

/**
 * @brief 设置can板间通讯类的底盘x方向移动路程
 * @param __chassis_x 
 */
inline void can_board_communication_class::set_chassis_vx(const float &__chassis_vx)
{
    chassis_vx = __chassis_vx;
}

/**
 * @brief 设置can板间通讯类的底盘y方向移动路程
 * @param __chassis_y 
 */
inline void can_board_communication_class::set_chassis_vy(const float &__chassis_vy)
{
    chassis_vy = __chassis_vy;
}

/**
 * @brief 设置can板间通讯类的底盘旋转偏航角
 * @param __chassis_yaw 
 */
inline void can_board_communication_class::set_chassis_vw(const float &__chassis_vw)
{
    chassis_vw = __chassis_vw;
}
