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
 * @brief MCU到PC发送状态标志(transmit_status位掩码)
 * @note 0x01表示正常; 异常时bit0清零, 其余位表示具体异常
 */
typedef enum
{
    PC_Tx_Status_None = 0x00,             // 尚未发送/无状态
    PC_Tx_Status_Ok = 0x01,               // 正常入队
    PC_Tx_Status_USB_Not_Ready = 0x02,    // USB未枚举/未就绪, 未入队
    PC_Tx_Status_Queue_Overflow = 0x04,   // 队列满, 淘汰最旧帧后入队
    PC_Tx_Status_Invalid_Length = 0x08,   // 帧长度/参数非法, 未入队
    PC_Tx_Status_CDC_Busy = 0x10,         // CDC启动忙/失败, 帧留在队列稍后重试
} pc_tx_status_e;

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
 * @brief 导航控制超级电容开关
 */
typedef enum
{
    PC_Super_Capacitor_Disable = 0x00, // 超级电容关闭
    PC_Super_Capacitor_Enable = 0x20,  // 超级电容开启
} pc_super_capacitor_e;

/**
 * @brief 导航控制云台控制权限
 */
typedef enum
{
    PC_Gimbal_Control_Auto_Aim = 0x00,   // 自瞄控制, 导航不参与控制
    PC_Gimbal_Control_Navigation = 0x10, // 导航控制
} pc_gimbal_control_e;

/**
 * @brief 自瞄云台控制模式
 */
typedef enum
{
    PC_Auto_Aim_Control_None = 0x00,        // 不控制
    PC_Auto_Aim_Control_Gimbal = 0x01,      // 控云台不开火
    PC_Auto_Aim_Control_Gimbal_Fire = 0x02, // 控云台且开火
} pc_auto_aim_control_e;

/**
 * @brief 导航控制云台折叠状态
 */
typedef enum
{
    PC_Gimbal_Folded = 0x00,   // 云台折叠
    PC_Gimbal_Unfolded = 0x01, // 云台展开
} pc_fold_state_e;

/**
 * @brief 自瞄视觉数据结构体(PC -> MCU, cmd_id 0x11)
 * @retval typedef struct: 
 */
typedef struct __attribute__((__packed__))
{
    // 控制模式, 0:不控制 1:控云台不开火 2:控云台且开火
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
    // 雷达系下的大yaw控制角度(单位: rad, 逆时针为正), 只有云台折叠状态下才交给导航控制
    float control_big_yaw;
    // 模式状态(各位按位或):
    //   高4位: 超电控制开关 0x00 超级电容关 / 0x20 超级电容开
    //          | 云台控制权限 0x10 导航控制 / 0x00 自瞄控制(导航不参与控制)
    //   低4位: 云台折叠状态 0x00 云台折叠 / 0x01 云台展开
    uint8_t mode_status;
    // 底盘控制方式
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

    // 最近一次发送状态位掩码, 见pc_tx_status_e: 0x00未发送, 0x01正常, 其余值为异常标志(bit0=0)
    pc_tx_status_e transmit_status = PC_Tx_Status_None;

    // 数据长度(只计算数据段的长度，帧头、数据长度、数据ID、CRC16不计入)
    uint8_t data_len = 39;
    // 数据命令ID
    uint16_t cmd_id = 0x01;
    // 发送频率(默认1000Hz)
    uint16_t transmit_frequency = 1000;
    // 发送时间戳
    uint32_t time_stamp = 0; 
    // 发送帧缓冲区(成员缓冲, 生命周期覆盖异步USB发送)
    uint8_t tx_buf[USB_TX_FRAME_MAX_SIZE] = {0};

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

    void init(const uint8_t &__cmd_id = 0x11, const uint8_t &__data_len = 5);

    inline PC_Connection_Status_t get_status() const;

    // 解包后的数据读取
    inline pc_auto_aim_control_e get_control_mode() const;
    
    inline float get_yaw_angle() const;
    inline float get_ff_yaw_w() const;
    inline float get_ff_yaw_a() const;

    inline float get_pitch_angle() const;
    inline float get_ff_pitch_w() const;
    inline float get_ff_pitch_a() const;

    inline uint8_t get_cmd_id() const;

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

    // 解包后云台控制模式
    pc_auto_aim_control_e auto_aim_control_mode = PC_Auto_Aim_Control_None;

    float now_yaw_angle = 0.0f;
    float now_ff_yaw_w = 0.0f;
    float now_ff_yaw_a = 0.0f;
    
    float now_pitch_angle = 0.0f;
    float now_ff_pitch_w = 0.0f;
    float now_ff_pitch_a = 0.0f;
};

/*----------------------------------------导航通讯类----------------------------------------*/

/**
 * @brief MCU到PC的导航数据传输类
 * @note 该类用于实现MCU到PC的导航数据传输
 */
class mcu_to_pc_navigation_class
{
public:

    void init(const uint8_t &__cmd_id = 0x02, const uint8_t &__data_len = 14, const uint16_t &__transmit_frequency = 1000);

    inline void get_time_stamp(uint32_t &__time_stamp) const;

    inline void set_cmd_id(const uint8_t &__cmd_id);
    inline void set_data_len(const uint8_t &__data_len);
    inline void set_transmit_frequency(const uint16_t &__transmit_frequency);

    inline void chassis_state_update(const uint8_t &__chassis_state);
    inline void error_code_update(const uint8_t &__error_code);
    void chassis_odometry_data_update(const float &__chassis_vx, const float &__chassis_vy, const float &__chassis_vw);

    void transmit_data(void);

protected:

    // 帧头(协议规定 0x5A)
    const uint8_t Sof_Header = 0x5A;

    // 最近一次发送状态位掩码, 见pc_tx_status_e: 0x00未发送, 0x01正常, 其余值为异常标志(bit0=0)
    pc_tx_status_e transmit_status = PC_Tx_Status_None;

    // 数据长度(只计算数据段的长度，帧头、数据长度、数据ID、CRC16不计入)
    uint8_t data_len = 14;
    // 数据命令ID
    uint16_t cmd_id = 0x02;
    // 发送频率(默认1000Hz)
    uint16_t transmit_frequency = 1000;
    // 发送时间戳
    uint32_t time_stamp = 0; 
    // 发送帧缓冲区(成员缓冲, 生命周期覆盖异步USB发送)
    uint8_t tx_buf[USB_TX_FRAME_MAX_SIZE] = {0};

    // 底盘轮速里程计速度(大yaw坐标系, x向前为正, y向左为正, 逆时针旋转为正)
    // 底盘轮速里程计vx(单位: m/s)
    float chassis_vx = 0.0f;
    // 底盘轮速里程计vy(单位: m/s)
    float chassis_vy = 0.0f;
    // 底盘轮速里程计vw(单位: rad/s)
    float chassis_vw = 0.0f;

    // 高4位: 0x00 失能 / 0x10 遥控器控制 / 0x20 导航控制, 低4位: 0x02 云台pitch展开 / 0x01 云台折叠展开过程 / 0x00 云台折叠
    uint8_t chassis_state = 0;

    // 哨兵问题状态码, 用于向上位机发送哨兵的当前状况和问题情况(保留)
    uint8_t error_code = 0;
};

/**
 * @brief PC到MCU的导航数据传输类
 */
class pc_to_mcu_navigation_class
{
public:

    void init(const uint8_t &__cmd_id = 0x12, const uint8_t &__data_len = 18);

    inline uint8_t get_cmd_id() const;

    inline PC_Connection_Status_t get_status() const;

    // 解包后的数据读取
    inline float get_target_vx() const;
    inline float get_target_vy() const;
    inline float get_target_vw() const;
    inline float get_target_big_yaw() const;

    inline chassis_control_method_e get_chassis_control_method() const;
    inline pc_super_capacitor_e get_super_capacitor_status() const;
    inline pc_gimbal_control_e get_gimbal_control_authority() const;
    inline pc_fold_state_e get_nav_fold_state() const;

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

    // 解包后底盘的控制模式
    chassis_control_method_e chassis_control_method = Chassis_Control_Method_No_Force;

    // 解包后超级电容状态
    pc_super_capacitor_e super_capacitor_status = PC_Super_Capacitor_Disable;
    // 解包后云台控制权限
    pc_gimbal_control_e gimbal_control_authority = PC_Gimbal_Control_Auto_Aim;
    // 解包后云台折叠状态
    pc_fold_state_e chassis_nav_gimbal_state = PC_Gimbal_Folded;

    // 解包后的控制目标
    float now_target_vx = 0.0f;
    float now_target_vy = 0.0f;
    float now_target_vw = 0.0f;
    float now_target_big_yaw = 0.0f;    // 目标大yaw角度(rad, 雷达系, 逆时针为正), 只有云台折叠状态下才交给导航控制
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
 * @retval pc_auto_aim_control_e: 解包时已校验, 非法值返回不控制
 */
inline pc_auto_aim_control_e pc_to_mcu_vision_class::get_control_mode() const
{
    return auto_aim_control_mode;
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
 * @param __chassis_state 高4位: 0x00 失能 / 0x10 遥控器控制 / 0x20 导航控制, 低4位: 0x02 云台pitch展开 / 0x01 云台折叠展开过程 / 0x00 云台折叠
 */
inline void mcu_to_pc_navigation_class::chassis_state_update(const uint8_t &__chassis_state)
{
    chassis_state = __chassis_state;
}

/**
 * @brief 设置MCU到PC的导航数据传输类的哨兵问题状态码
 * @param __error_code 哨兵问题状态码
 */
inline void mcu_to_pc_navigation_class::error_code_update(const uint8_t &__error_code)
{
    error_code = __error_code;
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
 * @brief 获取PC到MCU的导航数据传输类的底盘控制方式
 * @retval chassis_control_method_e: 解包时已校验, 非法值返回无力模式
 */
inline chassis_control_method_e pc_to_mcu_navigation_class::get_chassis_control_method() const
{
    return chassis_control_method;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的超级电容开关状态
 * @retval pc_super_capacitor_e: 解包时已校验, 非法值返回关闭
 */
inline pc_super_capacitor_e pc_to_mcu_navigation_class::get_super_capacitor_status() const
{
    return super_capacitor_status;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的云台控制权限
 * @retval pc_gimbal_control_e: 解包时已校验, 非法值返回自瞄控制(导航不参与)
 */
inline pc_gimbal_control_e pc_to_mcu_navigation_class::get_gimbal_control_authority() const
{
    return gimbal_control_authority;
}

/**
 * @brief 获取PC到MCU的导航数据传输类的云台折叠状态
 * @retval pc_fold_state_e: 解包时已校验, 非法值返回折叠
 */
inline pc_fold_state_e pc_to_mcu_navigation_class::get_nav_fold_state() const
{
    return chassis_nav_gimbal_state;
}
