/**
 * @file pc_communication.h
 * @author Robin Liu (19038200162@163.com)
 * @brief PC与MCU通信模块头文件(USB设备数据分发)
 * @date 2026-08-26
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */
#pragma once

#include "crc8_crc16.h"
#include "stm32h7xx_hal.h"
#include <string.h>
#include "bsp_usb.h"

/**
 * @brief PC与MCU通信连接状态
 */
typedef enum
{
    PC_Connection_Status_Disable = 0,
    PC_Connection_Status_Enable = 1,
} PC_Connection_Status_t;

/**
 * @brief 导航底盘控制方式枚举
 */
typedef enum
{
    Chassis_Control_Method_No_Force = 0x00, // 无力模式
    Chassis_Control_Method_Follow = 0x01,   // 底盘跟随
    Chassis_Control_Method_Spin = 0x02,     // 底盘小陀螺
    Chassis_Control_Method_Free = 0x03,     // 底盘自由
} chassis_control_method_e;

/**
 * @brief 自瞄视觉数据结构体(PC -> MCU, cmd_id 0x11)
 * @retval typedef struct: 
 */
typedef struct __attribute__((__packed__))
{
    // 控制模式，0:不控制 1:控云台不开火 2:控云台且开火
    uint8_t control_mode;
    // 目标角度、前馈角速度、前馈加速度
    float target_yaw_angle;
    float feedforward_yaw_omega;
    float feedforward_yaw_accelerate;

    float target_pitch_angle;
    float feedforward_pitch_omega;
    float feedforward_pitch_accelerate;
} auto_aim_data_t;

/**
 * @brief 底盘导航状态数据结构体(MCU -> PC, cmd_id 0x02)
 * @note 大yaw坐标系, x向前为正, y向左为正, 逆时针旋转为正
 */
typedef struct __attribute__((__packed__))
{
    // 底盘轮速里程计vx(单位: m/s)
    float chassis_vx;
    // 底盘轮速里程计vy(单位: m/s)
    float chassis_vy;
    // 底盘轮速里程计vw(单位: rad/s)
    float chassis_vw;
    // 底盘状态: 高4位 0x00 失能(不受控) / 0x10 使能(受PC数据控制)
    //           低4位 0x00 云台展开 / 0x01 云台折叠
    uint8_t car_state;
} chassis_navigation_state_data_t;

/**
 * @brief 导航控制数据结构体(PC -> MCU, cmd_id 0x12)
 * @note 大yaw坐标系, x向前为正, y向左为正, 逆时针旋转为正
 */
typedef struct __attribute__((__packed__))
{
    // 底盘控制vx(单位: m/s)
    float control_vx;
    // 底盘控制vy(单位: m/s)
    float control_vy;
    // 底盘控制vw(单位: rad/s)
    float control_vw;
    // 大yaw控制角度(单位: rad), 只有云台折叠状态下才交给导航控制
    float control_big_yaw;
    // 模式状态: 高4位 0x00 超级电容关 / 0x10 超级电容开
    //           低4位 0x00 云台折叠 / 0x01 云台展开
    uint8_t mode_status;
    // 底盘控制方式, 见 chassis_control_method_e
    uint8_t chassis_control_method;
} auto_move_data_t;

/*----------------------------------------自瞄通讯类----------------------------------------*/

/**
 * @brief MCU到PC的自瞄视觉数据传输类
 */
class mcu_to_pc_vision_class
{
public:
    void init(const uint8_t &__cmd_id = 0x01, const uint8_t &__data_len = 39, const uint16_t &__transmit_frequency = 1000);
    
    inline void get_time_stamp(uint32_t &__time_stamp) const;

    inline void set_cmd_id(const uint8_t &__cmd_id);

    inline void set_data_len(const uint8_t &__data_len);

    inline void set_transmit_frequency(const uint16_t &__transmit_frequency);

    inline void enemy_color_data_update(const uint8_t &__enemy_color);

    void imu_data_update(const float &__imu_quaternion_w, const float &__imu_quaternion_x, const float &__imu_quaternion_y, const float &__imu_quaternion_z, 
        const float &__imu_yaw_angle, const float &__imu_yaw_omega, const float &__imu_pitch_angle, const float &__imu_pitch_omega);

    void bullet_data_update(const float &__bullet_speed, const uint16_t &__bullet_count);

    void transmit_data(void);

protected:

    // 帧头(协议规定 0x5A)
    const uint8_t Sof_Header = 0x5A; 

    // 数据长度(只计算数据段的长度，帧头、数据长度、数据ID、CRC16不计入)
    uint8_t data_len = 39; 
    // 数据命令ID
    uint16_t cmd_id = 0x01;
    // 发送频率(默认1000Hz)
    uint16_t transmit_frequency = 1000; 
    // 发送时间戳
    uint32_t time_stamp = 0; 

    // 敌方装甲板颜色  0：未获取  1：红色   2：蓝色
    uint8_t enemy_color = 0;
    // 四元数
    float imu_quaternions[4];
    // imu欧拉角及其角速度
    float imu_yaw_angle;
    float imu_yaw_omega;
    float imu_pitch_angle;
    float imu_pitch_omega;
    // 子弹速度
    float bullet_speed;
    // 子弹发射次数
    uint16_t bullet_count;
};

/**
 * @brief PC到MCU的自瞄视觉数据传输类
 */
class pc_to_mcu_vision_class
{
public:

    inline PC_Connection_Status_t get_status() const;

    // 解包后的数据读取
    inline uint8_t get_control_mode() const;
    inline float get_yaw_angle() const;
    inline float get_ff_yaw_w() const;
    inline float get_ff_yaw_a() const;

    inline float get_pitch_angle() const;
    inline float get_ff_pitch_w() const;
    inline float get_ff_pitch_a() const;

    inline uint8_t get_cmd_id() const;

    void init(const uint8_t &__cmd_id = 0x11, const uint8_t &__data_len = 5);
    
    inline void set_cmd_id(const uint8_t &__cmd_id);

    inline void set_data_len(const uint8_t &__data_len);

    void alive_check();

    void data_unpack(const uint8_t *sof_address);

protected:

    PC_Connection_Status_t pc_status = PC_Connection_Status_Disable;

    // 当前时刻接收flag
    uint32_t flag = 0;
    // 前一时刻接收flag
    uint32_t pre_flag = 0;

    // 帧头
    const uint8_t Sof_Header = 0x5A; 

    // 数据长度
    uint8_t data_len = 5; 
    // 数据命令ID
    uint16_t cmd_id = 0x11;
    // 解包后的自瞄数据结构体
    auto_aim_data_t rx_data; 

    float now_yaw_angle;
    float now_ff_yaw_w;
    float now_ff_yaw_a;
    float now_pitch_angle;
    float now_ff_pitch_w;
    float now_ff_pitch_a;
};

/*----------------------------------------导航通讯类----------------------------------------*/

/**
 * @brief MCU到PC的导航数据传输类
 * @note 该类用于实现MCU到PC的导航数据传输
 */
class mcu_to_pc_navigation_class
{
public:

    void init(const uint8_t &__cmd_id = 0x02, const uint8_t &__data_len = 13, const uint16_t &__transmit_frequency = 1000);

    inline void get_time_stamp(uint32_t &__time_stamp) const;

    inline void set_cmd_id(const uint8_t &__cmd_id);

    inline void set_data_len(const uint8_t &__data_len);

    inline void set_transmit_frequency(const uint16_t &__transmit_frequency);

    inline void chassis_state_update(const uint8_t &__chassis_state);

    void chassis_odometry_data_update(const float &__chassis_vx, const float &__chassis_vy, const float &__chassis_vw);

    void transmit_data(void);

protected:

    // 帧头(协议规定 0x5A)
    const uint8_t Sof_Header = 0x5A; 

    // 数据长度(只计算数据段的长度，帧头、数据长度、数据ID、CRC16不计入)
    uint8_t data_len = 13; 
    // 数据命令ID
    uint16_t cmd_id = 0x02;
    // 发送频率(默认1000Hz)
    uint16_t transmit_frequency = 1000; 
    // 发送时间戳
    uint32_t time_stamp = 0; 

    // 底盘轮速里程计速度(大yaw坐标系, x向前为正, y向左为正, 逆时针旋转为正)
    float chassis_vx = 0.0f;
    float chassis_vy = 0.0f;
    float chassis_vw = 0.0f;

    // 底盘状态(高4位: 失能/使能, 低4位: 云台展开/折叠)
    uint8_t chassis_state = 0;
};

/**
 * @brief PC到MCU的导航数据传输类
 */
class pc_to_mcu_navigation_class
{
public:

    // 解包后的数据读取
    inline float get_target_vx() const;
    inline float get_target_vy() const;
    inline float get_target_vw() const;
    inline float get_target_big_yaw() const;

    inline uint8_t get_mode_status() const;
    inline uint8_t get_chassis_control_method() const;

    inline uint8_t get_cmd_id() const;

    inline PC_Connection_Status_t get_status() const;

    void init(const uint8_t &__cmd_id = 0x12, const uint8_t &__data_len = 18);

    inline void set_cmd_id(const uint8_t &__cmd_id);

    inline void set_data_len(const uint8_t &__data_len);

    void alive_check();

    void data_unpack(const uint8_t *payload_address);

protected:

    // PC通信状态
    PC_Connection_Status_t communication_state = PC_Connection_Status_Disable; 

    // 当前时刻的接收flag
    uint32_t flag = 0;
    // 前一时刻的接收flag
    uint32_t pre_flag = 0;

    // 帧头
    const uint8_t Sof_Header = 0x5A; 

    // 数据长度
    uint8_t data_len = 18;
    // 数据命令ID
    uint16_t cmd_id = 0x12;
    // 解包后的导航结构体
    auto_move_data_t rx_data;

    // 解包后的控制目标
    float now_target_vx = 0.0f;
    float now_target_vy = 0.0f;
    float now_target_vw = 0.0f;
    float now_target_big_yaw = 0.0f;
};

/**
 * @brief 获取MCU到PC的自瞄视觉数据传输类的时间戳
 * @param __time_stamp 
 */
inline void mcu_to_pc_vision_class::get_time_stamp(uint32_t &__time_stamp) const
{
    __time_stamp = time_stamp;
}

/**
 * @brief 设置MCU到PC的自瞄视觉数据传输类的命令ID
 * @param __cmd_id 
 */
inline void mcu_to_pc_vision_class::set_cmd_id(const uint8_t &__cmd_id)
{
    cmd_id = __cmd_id;
}

/**
 * @brief 设置MCU到PC的自瞄视觉数据传输类的数据长度
 * @param __data_len 
 */
inline void mcu_to_pc_vision_class::set_data_len(const uint8_t &__data_len)
{
    data_len = __data_len;
}

/**
 * @brief 设置MCU到PC的自瞄视觉数据传输类的发送频率
 * @param __transmit_frequency 
 */
inline void mcu_to_pc_vision_class::set_transmit_frequency(const uint16_t &__transmit_frequency)
{
    transmit_frequency = __transmit_frequency;
}

/**
 * @brief 设置MCU到PC的自瞄视觉数据传输类的敌方装甲板颜色
 * @param __enemy_color 
 */
inline void mcu_to_pc_vision_class::enemy_color_data_update(const uint8_t &__enemy_color)
{
    enemy_color = __enemy_color;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据传输类的连接状态(离线检查)
 */
inline PC_Connection_Status_t pc_to_mcu_vision_class::get_status() const
{
    return pc_status;
}

/**
 * @brief 设置PC到MCU的自瞄视觉数据传输类的命令ID
 */
inline void pc_to_mcu_vision_class::set_cmd_id(const uint8_t &__cmd_id)
{
    cmd_id = __cmd_id;
}

/**
 * @brief 设置PC到MCU的自瞄视觉数据传输类的数据长度
 */
inline void pc_to_mcu_vision_class::set_data_len(const uint8_t &__data_len)
{
    data_len = __data_len;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据传输类的控制模式
 * @retval uint8_t: 
 */
inline uint8_t pc_to_mcu_vision_class::get_control_mode() const
{
    return rx_data.control_mode;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据传输类的偏航角度
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_yaw_angle() const
{
    return now_yaw_angle;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据yaw角速度前馈
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_ff_yaw_w() const
{
    return now_ff_yaw_w;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据yaw角加速度前馈
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_ff_yaw_a() const
{
    return now_ff_yaw_a;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据pitch角度
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_pitch_angle() const
{
    return now_pitch_angle;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据pitch角速度前馈
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_ff_pitch_w() const
{
    return now_ff_pitch_w;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据pitch角加速度前馈
 * @retval float: 
 */
inline float pc_to_mcu_vision_class::get_ff_pitch_a() const
{
    return now_ff_pitch_a;
}

/**
 * @brief 获取PC到MCU的自瞄视觉数据传输类的命令ID
 * @retval uint8_t: 
 */
inline uint8_t pc_to_mcu_vision_class::get_cmd_id() const
{
    return (uint8_t)cmd_id;
}

/**
 * @brief 获取MCU到PC的导航数据传输类的时间戳
 * @param __time_stamp 
 */
inline void mcu_to_pc_navigation_class::get_time_stamp(uint32_t &__time_stamp) const
{
    __time_stamp = time_stamp;
}

/**
 * @brief 设置MCU到PC的导航数据传输类的命令ID
 * @param __cmd_id 
 */
inline void mcu_to_pc_navigation_class::set_cmd_id(const uint8_t &__cmd_id)
{
    cmd_id = __cmd_id;
}

/**
 * @brief 设置MCU到PC的导航数据传输类的数据长度
 * @param __data_len 
 */
inline void mcu_to_pc_navigation_class::set_data_len(const uint8_t &__data_len)
{
    data_len = __data_len;
}

/**
 * @brief 设置MCU到PC的导航数据传输类的发送频率
 * @param __transmit_frequency 
 */
inline void mcu_to_pc_navigation_class::set_transmit_frequency(const uint16_t &__transmit_frequency)
{
    transmit_frequency = __transmit_frequency;
}

/**
 * @brief 设置MCU到PC的导航数据传输类的底盘状态
 * @param __chassis_state 高4位: 0x00 失能 / 0x10 使能, 低4位: 0x00 云台展开 / 0x01 云台折叠
 */
inline void mcu_to_pc_navigation_class::chassis_state_update(const uint8_t &__chassis_state)
{
    chassis_state = __chassis_state;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的连接状态(离线检查)
 * @retval PC_Connection_Status_t: 
 */
inline PC_Connection_Status_t pc_to_mcu_navigation_class::get_status() const
{
    return communication_state;
}

/**
 * @brief 设置PC到MCU的导航数据传输类的命令ID
 * @param __cmd_id 
 */
inline void pc_to_mcu_navigation_class::set_cmd_id(const uint8_t &__cmd_id)
{
    cmd_id = __cmd_id;
}

/**
 * @brief 设置PC到MCU的导航数据传输类的数据长度
 * @param __data_len 
 */
inline void pc_to_mcu_navigation_class::set_data_len(const uint8_t &__data_len)
{
    data_len = __data_len;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的命令ID
 * @retval uint8_t: 
 */
inline uint8_t pc_to_mcu_navigation_class::get_cmd_id() const
{
    return (uint8_t)cmd_id;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的目标vx
 * @retval float: (单位: m/s)
 */
inline float pc_to_mcu_navigation_class::get_target_vx() const
{
    return now_target_vx;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的目标vy
 * @retval float: (单位: m/s)
 */
inline float pc_to_mcu_navigation_class::get_target_vy() const
{
    return now_target_vy;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的目标vw
 * @retval float: (单位: rad/s)
 */
inline float pc_to_mcu_navigation_class::get_target_vw() const
{
    return now_target_vw;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的目标大yaw角度
 * @retval float: (单位: rad)
 */
inline float pc_to_mcu_navigation_class::get_target_big_yaw() const
{
    return now_target_big_yaw;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的模式状态
 * @retval uint8_t: 高4位超级电容开关, 低4位云台折叠状态
 */
inline uint8_t pc_to_mcu_navigation_class::get_mode_status() const
{
    return rx_data.mode_status;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的底盘控制方式
 * @retval uint8_t: 见 chassis_control_method_e
 */
inline uint8_t pc_to_mcu_navigation_class::get_chassis_control_method() const
{
    return rx_data.chassis_control_method;
}
