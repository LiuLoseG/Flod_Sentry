/**
 * @file pc_communication.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief PC与MCU通信模块实现文件(USB设备数据分发)
 * @date 2026-08-26
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "pc_communication.h"
#include <cstring>

static_assert((5u + 39u + 2u) <= USB_TX_FRAME_MAX_SIZE,
              "mcu_to_pc_vision帧长度超过USB发送缓冲区");
static_assert((5u + 14u + 2u) <= USB_TX_FRAME_MAX_SIZE,
              "mcu_to_pc_navigation帧长度超过USB发送缓冲区");

/**
 * @brief 判断MCU到PC数据发送周期是否到期
 * @param __transmit_frequency 发送频率, Hz; 0表示禁用发送
 * @param __time_stamp 上次成功入队时间戳, ms
 * @param __now 当前HAL tick, ms
 * @retval true: 可以发送; false: 未到期或发送被禁用
 */
static bool pc_communication_transmit_due(const uint16_t &__transmit_frequency,
                                          const uint32_t &__time_stamp,
                                          const uint32_t &__now)
{
    if (__transmit_frequency == 0U)
    {
        return false;
    }

    return (__now - __time_stamp) >= (1000U / __transmit_frequency);
}

/**
 * @brief 写入MCU到PC协议帧头
 * @param __tx_buf 帧缓冲区
 * @param __sof_header 帧头(协议规定0x5A)
 * @param __cmd_id 命令ID
 * @param __data_len 数据段长度, 字节
 * @retval 数据段起始偏移, 字节
 */
static uint8_t pc_communication_write_header(uint8_t *__tx_buf,
                                              const uint8_t &__sof_header,
                                              const uint16_t &__cmd_id,
                                              const uint8_t &__data_len)
{
    uint8_t offset = 0;

    __tx_buf[offset++] = __sof_header;
    __tx_buf[offset++] = __data_len;
    __tx_buf[offset++] = (uint8_t)(__cmd_id & 0xFFU);
    __tx_buf[offset++] = (uint8_t)((__cmd_id >> 8) & 0xFFU);
    append_crc8_check_sum(__tx_buf, offset + 1U);
    offset++;

    return offset;
}

/**
 * @brief 追加整包CRC16并提交USB发送队列, 成功后更新时间戳
 * @param __tx_buf 帧缓冲区
 * @param __payload_end_offset 数据段结束偏移(CRC16写入位置), 字节
 * @param __now 当前HAL tick, ms
 * @param __time_stamp 上次成功入队时间戳, ms
 * @retval 发送状态位掩码(见pc_tx_status_e), 0x00未发送, 0x01正常, 其余值为异常标志
 */
static pc_tx_status_e pc_communication_send_frame(uint8_t *__tx_buf,
                                                   const uint8_t &__payload_end_offset,
                                                   const uint32_t &__now,
                                                   uint32_t &__time_stamp)
{
    const uint16_t frame_len = (uint16_t)__payload_end_offset + 2U;
    if (frame_len > USB_TX_FRAME_MAX_SIZE)
    {
        return PC_Tx_Status_Invalid_Length;
    }

    append_crc16_check_sum(__tx_buf, (uint32_t)frame_len);
    const uint8_t result = bsp_usb_transmit(__tx_buf, frame_len);
    if ((result & (USB_Tx_Status_USB_Not_Ready | USB_Tx_Status_Invalid_Param)) == 0U)
    {
        __time_stamp = __now;
    }

    return (pc_tx_status_e)result;
}

/*----------------------------------------自瞄通讯----------------------------------------*/
/**
 * @brief 初始化MCU到PC的视觉数据传输类
 * @param __cmd_id 
 * @param __data_len 
 * @param __transmit_frequency 
 */
void mcu_to_pc_vision_class::init(const uint8_t &__cmd_id, const uint8_t &__data_len, const uint16_t &__transmit_frequency)
{
    // 初始化数据ID、数据长度和发送频率
    cmd_id = __cmd_id;
    data_len = __data_len;
    transmit_frequency = __transmit_frequency;

    // 发送数据清零
    memset(imu_quaternions, 0, sizeof(imu_quaternions));
    imu_yaw_angle = 0.0f;
    imu_yaw_omega = 0.0f;
    imu_pitch_angle = 0.0f;
    imu_pitch_omega = 0.0f;
    bullet_speed = 0.0f;
    bullet_count = 0;
    time_stamp = 0;
    transmit_status = PC_Tx_Status_None;
    memset(tx_buf, 0, sizeof(tx_buf));
}

/**
 * @brief 更新IMU数据
 * @param __imu_quaternion_w 
 * @param __imu_quaternion_x 
 * @param __imu_quaternion_y 
 * @param __imu_quaternion_z 
 * @param __imu_yaw_angle (rad)
 * @param __imu_yaw_omega (rad/s)
 * @param __imu_pitch_angle (rad)
 * @param __imu_pitch_omega (rad/s)
 */
void mcu_to_pc_vision_class::imu_data_update(const float &__imu_quaternion_w, const float &__imu_quaternion_x, const float &__imu_quaternion_y, const float &__imu_quaternion_z, 
    const float &__imu_yaw_angle, const float &__imu_yaw_omega, const float &__imu_pitch_angle, const float &__imu_pitch_omega)
{
    // 更新IMU数据
    imu_quaternions[0] = __imu_quaternion_w;
    imu_quaternions[1] = __imu_quaternion_x;
    imu_quaternions[2] = __imu_quaternion_y;
    imu_quaternions[3] = __imu_quaternion_z;
    imu_yaw_angle = __imu_yaw_angle;
    imu_yaw_omega = __imu_yaw_omega;
    imu_pitch_angle = __imu_pitch_angle;
    imu_pitch_omega = __imu_pitch_omega;
}

/**
 * @brief 更新子弹数据
 * @param __bullet_speed
 * @param __bullet_count
 */
void mcu_to_pc_vision_class::bullet_data_update(const float &__bullet_speed, const uint16_t &__bullet_count)
{
    // 更新子弹数据
    bullet_speed = __bullet_speed;
    bullet_count = __bullet_count;
}

/**
 * @brief 传输数据给PC端
 * @note 该函数需要在主循环中以固定频率调用, 以保证数据传输的实时性
 * @note 帧格式: | SOF(0x5A) | LEN | CMD_ID(小端2B) | CRC8(帧头) | DATA | CRC16(整包) |
 */
void mcu_to_pc_vision_class::transmit_data(void)
{
    const uint32_t now = HAL_GetTick();

    if (!pc_communication_transmit_due(transmit_frequency, time_stamp, now))
    {
        return;
    }

    if (((uint16_t)data_len + 5U + 2U) > sizeof(tx_buf))
    {
        transmit_status = PC_Tx_Status_Invalid_Length;
        return;
    }

    uint8_t offset = pc_communication_write_header(tx_buf, Sof_Header, cmd_id, data_len);

    // 数据段: 敌方装甲板颜色
    memcpy(&tx_buf[offset], &enemy_color, sizeof(enemy_color));         offset += sizeof(enemy_color);
    // 四元数
    memcpy(&tx_buf[offset], imu_quaternions, sizeof(imu_quaternions));  offset += sizeof(imu_quaternions);
    // 欧拉角与角速度
    memcpy(&tx_buf[offset], &imu_yaw_angle, sizeof(imu_yaw_angle));     offset += sizeof(imu_yaw_angle);
    memcpy(&tx_buf[offset], &imu_yaw_omega, sizeof(imu_yaw_omega));     offset += sizeof(imu_yaw_omega);
    memcpy(&tx_buf[offset], &imu_pitch_angle, sizeof(imu_pitch_angle)); offset += sizeof(imu_pitch_angle);
    memcpy(&tx_buf[offset], &imu_pitch_omega, sizeof(imu_pitch_omega)); offset += sizeof(imu_pitch_omega);
    // 子弹数据
    memcpy(&tx_buf[offset], &bullet_speed, sizeof(bullet_speed)); offset += sizeof(bullet_speed);
    memcpy(&tx_buf[offset], &bullet_count, sizeof(bullet_count)); offset += sizeof(bullet_count);

    transmit_status = pc_communication_send_frame(tx_buf, offset, now, time_stamp);
}

/**
 * @brief 初始化PC到MCU的视觉数据传输类
 * @param __cmd_id 
 * @param __data_len 
 */
void pc_to_mcu_vision_class::init(const uint8_t &__cmd_id, const uint8_t &__data_len)
{
    // 初始化数据ID、数据长度
    cmd_id = __cmd_id;
    data_len = __data_len;

    // 解包数据清零
    memset(&rx_data, 0, sizeof(auto_aim_data_t));
    auto_aim_control_mode = PC_Auto_Aim_Control_None;
}

void pc_to_mcu_vision_class::alive_check()
{
    // 检查接收数据的有效性
    if (flag == pre_flag)
    {
        pc_status = PC_Connection_Status_Disable;
        rx_data.control_mode = 0;  // 若PC掉线, 则MCU端自瞄控制模式置为0(无效)
        auto_aim_control_mode = PC_Auto_Aim_Control_None;
    }

    else
    {
        pc_status = PC_Connection_Status_Enable;
    }
    pre_flag = flag;
}

/**
 * @brief 自瞄数据协议解包
 * @param sof_address 
 */
void pc_to_mcu_vision_class::data_unpack(const uint8_t *sof_address)
{

    flag += 1;

    memcpy(&rx_data, sof_address, sizeof(auto_aim_data_t));

    // 更新云台控制模式, 超出枚举范围的非法值按不控制处理
    auto_aim_control_mode = (rx_data.control_mode <= (uint8_t)PC_Auto_Aim_Control_Gimbal_Fire)
                                ? (pc_auto_aim_control_e)rx_data.control_mode
                                : PC_Auto_Aim_Control_None;

    // 更新当前解包数据
    if (auto_aim_control_mode != PC_Auto_Aim_Control_None)
    {
        now_yaw_angle = rx_data.target_yaw_angle;
        now_ff_yaw_w = rx_data.feedforward_yaw_omega;
        now_ff_yaw_a = rx_data.feedforward_yaw_accelerate;

        now_pitch_angle = rx_data.target_pitch_angle;
        now_ff_pitch_w = rx_data.feedforward_pitch_omega;
        now_ff_pitch_a = rx_data.feedforward_pitch_accelerate;
    }
}

/*----------------------------------------导航通讯----------------------------------------*/

/**
 * @brief 初始化MCU到PC的导航数据传输类
 * @param __cmd_id 
 * @param __data_len 
 * @param __transmit_frequency 
 */
void mcu_to_pc_navigation_class::init(const uint8_t &__cmd_id, const uint8_t &__data_len, const uint16_t &__transmit_frequency)
{
    // 初始化数据ID、数据长度和发送频率
    cmd_id = __cmd_id;
    data_len = __data_len;
    transmit_frequency = __transmit_frequency;

    // 发送数据清零
    chassis_vx = 0.0f;
    chassis_vy = 0.0f;
    chassis_vw = 0.0f;
    chassis_state = 0;
    error_code = 0;
    time_stamp = 0;
    transmit_status = PC_Tx_Status_None;
    memset(tx_buf, 0, sizeof(tx_buf));
}

/**
 * @brief 更新底盘轮速里程计数据
 * @param __chassis_vx (m/s)
 * @param __chassis_vy (m/s)
 * @param __chassis_vw (rad/s)
 */
void mcu_to_pc_navigation_class::chassis_odometry_data_update(const float &__chassis_vx, const float &__chassis_vy, const float &__chassis_vw)
{
    // 更新底盘轮速里程计数据
    chassis_vx = __chassis_vx;
    chassis_vy = __chassis_vy;
    chassis_vw = __chassis_vw;
}

/**
 * @brief 传输数据给PC端
 * @note 该函数需要在主循环中以固定频率调用, 以保证数据传输的实时性
 * @note 帧格式: | SOF(0x5A) | LEN | CMD_ID(小端2B) | CRC8(帧头) | DATA | CRC16(整包) |
 */
void mcu_to_pc_navigation_class::transmit_data(void)
{
    const uint32_t now = HAL_GetTick();

    if (!pc_communication_transmit_due(transmit_frequency, time_stamp, now))
    {
        return;
    }

    if (((uint16_t)data_len + 5U + 2U) > sizeof(tx_buf))
    {
        transmit_status = PC_Tx_Status_Invalid_Length;
        return;
    }

    uint8_t offset = pc_communication_write_header(tx_buf, Sof_Header, cmd_id, data_len);

    // 数据段: 底盘轮速里程计速度
    memcpy(&tx_buf[offset], &chassis_vx, sizeof(chassis_vx));   offset += sizeof(chassis_vx);
    memcpy(&tx_buf[offset], &chassis_vy, sizeof(chassis_vy));   offset += sizeof(chassis_vy);
    memcpy(&tx_buf[offset], &chassis_vw, sizeof(chassis_vw));   offset += sizeof(chassis_vw);
    // 底盘状态
    memcpy(&tx_buf[offset], &chassis_state, sizeof(chassis_state)); offset += sizeof(chassis_state);
    // 哨兵问题状态码
    memcpy(&tx_buf[offset], &error_code, sizeof(error_code)); offset += sizeof(error_code);

    transmit_status = pc_communication_send_frame(tx_buf, offset, now, time_stamp);
}

/**
 * @brief 初始化PC到MCU的导航数据传输类
 * @param __cmd_id 
 * @param __data_len 
 */
void pc_to_mcu_navigation_class::init(const uint8_t &__cmd_id, const uint8_t &__data_len)
{
    // 初始化数据ID、数据长度
    cmd_id = __cmd_id;
    data_len = __data_len;

    // 解包数据清零
    memset(&rx_data, 0, sizeof(auto_move_data_t));

    chassis_control_method = Chassis_Control_Method_No_Force;
    super_capacitor_status = PC_Super_Capacitor_Disable;
    gimbal_control_authority = PC_Gimbal_Control_Auto_Aim;
    chassis_nav_gimbal_state = PC_Gimbal_Folded;

    now_target_vx = 0.0f;
    now_target_vy = 0.0f;
    now_target_vw = 0.0f;
    now_target_big_yaw = 0.0f;

    flag = 0;
    pre_flag = 0;
    communication_state = PC_Connection_Status_Disable;
}

/**
 * @brief PC导航数据存活检测
 * @note 掉线时清除底盘速度指令, 避免底盘按旧指令继续运动
 * @note 大yaw角度目标保持掉线前的值, 由上层根据连接状态决定是否使用
 */
void pc_to_mcu_navigation_class::alive_check()
{
    // 检查接收数据的有效性
    if (flag == pre_flag)
    {
        communication_state = PC_Connection_Status_Disable;
        chassis_control_method = Chassis_Control_Method_No_Force;
        super_capacitor_status = PC_Super_Capacitor_Disable;
        gimbal_control_authority = PC_Gimbal_Control_Auto_Aim;
        chassis_nav_gimbal_state = PC_Gimbal_Folded;

        now_target_vx = 0.0f;
        now_target_vy = 0.0f;
        now_target_vw = 0.0f;
        now_target_big_yaw = 0.0f;
    }

    else
    {
        communication_state = PC_Connection_Status_Enable;
    }
    pre_flag = flag;
}

/**
 * @brief 导航数据协议解包
 * @param payload_address 数据段起始地址(帧头之后)
 */
void pc_to_mcu_navigation_class::data_unpack(const uint8_t *payload_address)
{

    if (payload_address == nullptr)
    {
        return;
    }

    flag += 1;

    // 按协议数据长度解包, 长度异常时只取实际长度, 其余字段置零
    memset(&rx_data, 0, sizeof(auto_move_data_t));
    memcpy(&rx_data, payload_address, (data_len < sizeof(auto_move_data_t)) ? data_len : sizeof(auto_move_data_t));

    // 更新底盘控制方式, 超出枚举范围的非法值按无力模式处理
    chassis_control_method = (rx_data.chassis_control_method <= (uint8_t)Chassis_Control_Method_Free)
                                 ? (chassis_control_method_e)rx_data.chassis_control_method
                                 : Chassis_Control_Method_No_Force;

    // 更新模式状态: 高4位 超电开关(0x20) | 云台控制权限(0x10), 低4位云台折叠状态; 非法值按关闭/自瞄控制/折叠处理
    super_capacitor_status = ((rx_data.mode_status & 0x20) == (uint8_t)PC_Super_Capacitor_Enable)
                                 ? PC_Super_Capacitor_Enable
                                 : PC_Super_Capacitor_Disable;

    gimbal_control_authority = ((rx_data.mode_status & 0x10) == (uint8_t)PC_Gimbal_Control_Navigation)
                                   ? PC_Gimbal_Control_Navigation
                                   : PC_Gimbal_Control_Auto_Aim;

    chassis_nav_gimbal_state = ((rx_data.mode_status & 0x0F) == (uint8_t)PC_Gimbal_Unfolded)
                                   ? PC_Gimbal_Unfolded
                                   : PC_Gimbal_Folded;

    now_target_vx = rx_data.control_vx;
    now_target_vy = rx_data.control_vy;
    now_target_vw = rx_data.control_vw;
    now_target_big_yaw = rx_data.control_big_yaw;
}
