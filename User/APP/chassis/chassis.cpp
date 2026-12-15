/**
 * @file chassis.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 底盘控制实现
 * @date 2026-09-06
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "chassis.h"
#include "Chassis_ESKF.h"
#include "arm_math.h"

#include "basic_math.h"
#include "bsp_can.h"
#include "can_distribution.h"
#include "fdcan.h"
#include "freertos.h"
#include "cmsis_os2.h"

#include "pid.h"
#include "wave_generator.h"
#include "feedforward.h"

#include "general_filter.h"

#include <math.h>

// 底盘控制总结构体实例
chassis_t chassis; 

wave_generator_t motor_wave;

static const feedforward_param_t wheel_friction_ff[4] = {
    {0.0f, 0.014663880f, 0.171022771f, 4.489442f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel0 左前 0x201
    {0.0f, 0.013996371f, 0.310089462f, 5.989345f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel1 左后 0x202
    {0.0f, 0.011047233f, 0.236847658f, 5.417985f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel2 右后 0x203
    {0.0f, 0.008895044f, 0.149238943f, 3.171405f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel3 右前 0x204
};

static float chassis_wheel_friction_feedforward(uint8_t wheel, float rate_rad_s)
{
    feedforward_output_t output;
    feedforward_calculate(&wheel_friction_ff[wheel], 0.0f, rate_rad_s, 0.0f, 0.0f, &output);
    return output.dynamic_nm;
}

float ffd_torque[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 前馈力矩数组

/*------------------------------------底盘电机can接收对象(注册到统一分发层）-------------------------------------------*/

static void chassis_steer_0_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.steer_motor[0].can_rx_callback();   // CAN1 0x205
}

static void chassis_steer_1_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.steer_motor[1].can_rx_callback();   // CAN1 0x206
}

static void chassis_steer_2_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.steer_motor[2].can_rx_callback();   // CAN1 0x207
}

static void chassis_steer_3_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.steer_motor[3].can_rx_callback();   // CAN1 0x208
}

static void chassis_wheel_0_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.wheel_motor[0].can_rx_callback();     // CAN2 0x201
}

static void chassis_wheel_1_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.wheel_motor[1].can_rx_callback(); // CAN2 0x202
}

static void chassis_wheel_2_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.wheel_motor[2].can_rx_callback();   // CAN2 0x203
}

static void chassis_wheel_3_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    chassis.wheel_motor[3].can_rx_callback();   // CAN2 0x204
}

/**
 * @brief 底盘初始化函数
 * @note  初始化底盘相关参数和电机
*/
void chassis_init(void)
{
    // 1. 初始化绑定观测对象
    chassis.crsf = &crsf;
    chassis.imu_data = &imu_frame;
    chassis.decision = &robot_decision;
    // chassis.power = &power_data; // 功率计对象指针
    chassis.source = &chassis_decision_source; // 底盘决策源数据指针

    // 2. 初始化电机参数
    chassis.steer_motor[0].init(&hfdcan1, Motor_DJI_ID_0x205, DJI_Motor_Control_Method_Torque); // 左前转向电机
    chassis.steer_motor[1].init(&hfdcan1, Motor_DJI_ID_0x206, DJI_Motor_Control_Method_Torque); // 左后转向电机
    chassis.steer_motor[2].init(&hfdcan1, Motor_DJI_ID_0x207, DJI_Motor_Control_Method_Torque); // 右后转向电机
    chassis.steer_motor[3].init(&hfdcan1, Motor_DJI_ID_0x208, DJI_Motor_Control_Method_Torque); // 右前转向电机
    // chassis.steer_motor[0].init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_MIT, 3.141593f, 45.0f, 10.0f);
    // chassis.steer_motor[1].init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_MIT, 3.141593f, 45.0f, 10.0f);
    // chassis.steer_motor[2].init(&hfdcan1, 0x13, 0x03, Motor_DM_Control_Method_Normal_MIT, 3.141593f, 45.0f, 10.0f);
    // chassis.steer_motor[3].init(&hfdcan1, 0x14, 0x04, Motor_DM_Control_Method_Normal_MIT, 3.141593f, 45.0f, 10.0f);

    chassis.wheel_motor[0].init(&hfdcan2, Motor_DJI_ID_0x201, DJI_Motor_Control_Method_Torque, 268.0f/17.0f); // 左前轮电机
    chassis.wheel_motor[1].init(&hfdcan2, Motor_DJI_ID_0x202, DJI_Motor_Control_Method_Torque, 268.0f/17.0f); // 左后轮电机
    chassis.wheel_motor[2].init(&hfdcan2, Motor_DJI_ID_0x203, DJI_Motor_Control_Method_Torque, 268.0f/17.0f); // 右后轮电机
    chassis.wheel_motor[3].init(&hfdcan2, Motor_DJI_ID_0x204, DJI_Motor_Control_Method_Torque, 268.0f/17.0f); // 右前轮电机

    // 3. 初始化速度斜坡函数
    // 平移使用二维矢量斜坡(方向保持)单周期最大变化量 0.015 m/s, 等效 15 m/s^2
    chassis.slope_translation.init(0.015f, 0.015f);
    chassis.slope_omega.init(0.0120f, 0.0120f, Slope_First_TARGET); // 角速度斜坡, 单周期最大变化量 0.012 rad/s

    // 4. 初始化滤波器（一阶IIR低通，截止频率30Hz，采样周期1ms）
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.lowpass_filter[i].init(50.0f, 0.002f);
    }

    // 5. 舵向电机PID控制初始化
    // for (uint8_t i = 0; i < 4; i++)
    // {
    //     chassis.pid_steer_angle[i].init(12.5f, 0.0f, 0.1f, 0.0f, 1.0f, 8.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机角度环PID初始化
    //     chassis.pid_steer_omega[i].init(0.12f, 0.98f, 0.0f, 0.0f, 0.85f, 1.2f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    // }

    // for (uint8_t i = 0; i < 4; i++)
    // {
    //     chassis.pid_steer_angle[i].init(10.5f, 0.00f, 0.1f, 0.0f, 1.0f, 12.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机角度环PID初始化
    //     chassis.pid_steer_omega[i].init(0.038f, 0.56f, 0.0f, 0.0f, 0.85f, 1.2f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    // }

    chassis.pid_follow.init(9.8f, 0.0f, 0.54f, 0.0f, 1.0f, 4.02f, 0.001f, 0.085f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 底盘跟随模式PID初始化

    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.pid_steer_angle[i].init(12.8f, 0.00f, 0.002f, 0.0f, 1.0f, 6.8f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机角度环PID初始化
        chassis.pid_steer_omega[i].init(0.105f, 0.95f, 0.0f, 0.0f, 0.5f, 1.2f, 0.001f, 0.0f, 1.5f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE); // 电机速度环PID初始化
        // chassis.pid_steer_angle[i].init(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 6.8f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机角度环PID初始化
        // chassis.pid_steer_omega[i].init(0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 1.2f, 0.001f, 0.0f, 1.5f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE); // 电机速度环PID初始化
    }
#if CHASSIS_CONTROL_METHOD
    // 底盘加速度环PID控制初始化
    chassis.pid_chassis_accel[0].init(52.0f, 0.0f, 0.0f, 0.0f, 0.5f, 8.5f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 底盘加速度环PID初始化
    chassis.pid_chassis_accel[1].init(52.0f, 0.0f, 0.0f, 0.0f, 0.5f, 8.5f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 底盘加速度环PID初始化
    chassis.pid_chassis_accel[2].init(12.2f, 0.0f, 0.0f, 0.0f, 0.5f, 10.5f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 底盘加速度环PID初始化
#endif

    // 轮向电机角速度PID控制
    for (uint8_t i = 0; i < 4; i++)
    {
    //     chassis.pid_wheel_omega[i].init(0.92f, 0.12f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
        chassis.pid_wheel_omega[i].init(0.18f, 0.0f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    }
    // chassis.pid_wheel_omega[0].init(0.92f, 0.12f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    // chassis.pid_wheel_omega[1].init(0.92f, 0.12f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    // chassis.pid_wheel_omega[2].init(0.82f, 0.12f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化
    // chassis.pid_wheel_omega[3].init(0.82f, 0.12f, 0.0f, 0.0f, 0.5f, 3.2f, 0.001f, 0.08f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE); // 电机速度环PID初始化

    // 6. 初始化底盘功率控制
    // chassis.control_power.init(15.0f, 0.0f, 1.0f);
    // chassis.control_power.init();
    // chassis.control_power.set_chassis_power_max(20.0f); // 设置底盘功率上限 20W(无电容/缓冲反馈, 暂用固定值)
    
    // 7. 初始化电机状态为0
    for (uint8_t i = 0; i <4; i++)
    {
        chassis.now_steer_state.angle[i] = 0.0f; // 初始化目标舵向角度为 0
        chassis.now_steer_state.speed[i] = 0.0f; // 初始化目标舵向速度为 0

        chassis.now_wheel_state.angle[i] = 0.0f; // 初始化目标轮子角度为 0
        chassis.now_wheel_state.speed[i] = 0.0f; // 初始化目标轮子速度为 0
    }

    // 8. 初始化舵轮底盘的优化和控制参数
    chassis.steer_wheel.init(Wheel_Mixed_Control_Method, -1.0f, 0.001f, 0.012f);

    chassis_eskf_init(&chassis.eskf);

    // 9. 设置底盘初始化模式
    chassis.now_method = Chassis_Lock_Method; 
    chassis.now_mode = Chassis_Zero_Force_Mode; // 默认底盘无力模式

    // test
    wave_generator_init(&motor_wave, WAVE_SINE, 0.1f, 25.0f, 0.0f);
    wave_generator_enable(&motor_wave);


    can_distribution_register(1, 0x205, chassis_steer_0_motor_rx_client);
    can_distribution_register(1, 0x206, chassis_steer_1_motor_rx_client);
    can_distribution_register(1, 0x207, chassis_steer_2_motor_rx_client);
    can_distribution_register(1, 0x208, chassis_steer_3_motor_rx_client);
    // can_distribution_register(1, 0x11, chassis_steer_0_motor_rx_client);
    // can_distribution_register(1, 0x12, chassis_steer_1_motor_rx_client);
    // can_distribution_register(1, 0x13, chassis_steer_2_motor_rx_client);
    // can_distribution_register(1, 0x14, chassis_steer_3_motor_rx_client);

    can_distribution_register(2, 0x201,  chassis_wheel_0_motor_rx_client);
    can_distribution_register(2, 0x202,  chassis_wheel_1_motor_rx_client);
    can_distribution_register(2, 0x203,  chassis_wheel_2_motor_rx_client);
    can_distribution_register(2, 0x204,  chassis_wheel_3_motor_rx_client);

    SAFE_DAEMON_PROCESS_REGISTER("chassis_steer_0", chassis.steer_motor[0], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_steer_1", chassis.steer_motor[1], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_steer_2", chassis.steer_motor[2], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_steer_3", chassis.steer_motor[3], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);

    SAFE_DAEMON_PROCESS_REGISTER("chassis_wheel_0", chassis.wheel_motor[0], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_wheel_1", chassis.wheel_motor[1], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_wheel_2", chassis.wheel_motor[2], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("chassis_wheel_3", chassis.wheel_motor[3], SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
}
/**
 * 底盘模式切换
 * @brief 根据遥控器拨动开关状态，切换底盘工作模式
 */
void chassis_update_mode(void)
{

#if ROBOT_AMOUNT_BOARD == 1    // 单板  

    switch (chassis.crsf->get_left_toggle())
    {
        case CRSF_SWITCH_DOWN:
            chassis.now_method = Chassis_Lock_Method; // 底盘锁定模式
            break;
        case CRSF_SWITCH_MID:
            chassis.now_method = Chassis_Manual_Method; // 底盘手动模式
            break;
        case CRSF_SWITCH_UP:
            chassis.now_method = Chassis_Nav_Auto_Method; // 底盘导航自动模式
            break;
        default:
            break;
    }

#elif ROBOT_AMOUNT_BOARD == 2   // 双板

    // 高四位表示底盘控制方式(无力/手动/导航自动/程序自动)
    switch ((chassis.decision->can_board_communication.get_control_mode() >> 4) & 0xF)
    {
        case 0:
            chassis.now_method = Chassis_Lock_Method; // 底盘锁定模式
            break;

        case 1:
            chassis.now_method = Chassis_Manual_Method; // 底盘手动模式
            break;

        case 2:
            chassis.now_method = Chassis_Nav_Auto_Method; // 底盘导航自动模式
            break;

        case 3:
            chassis.now_method = Chassis_Pro_Auto_Method; // 底盘程序自动模式
            break;

        default:
            chassis.now_method = Chassis_Lock_Method; // 默认底盘锁定模式
            break;
    }

    // 低四位表示底盘控制模式(无力/跟随/小陀螺)
    switch (chassis.decision->can_board_communication.get_control_mode() & 0xF)
    {
        case 0:
            chassis.now_mode = Chassis_Zero_Force_Mode; // 底盘无力模式
            break;

        case 1:
            chassis.now_mode = Chassis_Follow_Mode; // 底盘跟随模式
            break;

        case 2:
            chassis.now_mode = Chassis_Rotate_Mode; // 底盘小陀螺模式
            break;

        case 3:
            chassis.now_mode = Chassis_Free_Mode; // 底盘自由模式
            break;

        default:
            chassis.now_mode = Chassis_Zero_Force_Mode; // 默认底盘无力模式
            break;
    }
#endif

}

/**
 * @brief 更新底盘测量值
 * @note  获取电机滤波后的反馈速度值,以及底盘正运动学解算，计算底盘的实际速度
 */
void chassis_update_measure(void)
{

#if ROBOT_AMOUNT_BOARD == 1     // 单板
    // 获取CAN板间通讯获取的旋转矩阵偏航角度
    chassis.yaw_angular_offset = 0.0f;

#elif ROBOT_AMOUNT_BOARD == 2   // 双板
    chassis.yaw_angular_offset = -chassis.decision->can_board_communication.get_rotation_matrix_yaw_control(); 
#endif

    chassis.error_flag = false;
    // 更新电机存活状态
    for (uint8_t i = 0; i < 4; i++)
    {
        // 更新舵向电机存活状态
        if(chassis.steer_motor[i].get_status() == Motor_DJI_Status_Disable)
        {
            chassis.steer_alive_status[i] = false; // 舵向电机掉线
        }
        else
        {
            chassis.steer_alive_status[i] = true;  // 舵向电机存活
        }

        // 更新轮向电机存活状态
        if(chassis.wheel_motor[i].get_status() == Motor_DJI_Status_Disable)
        {
            chassis.wheel_alive_status[i] = false; // 轮向电机掉线
        }
        else
        {
            chassis.wheel_alive_status[i] = true;  // 轮向电机存活
        }

        // 检查电机是否掉线
        if(!chassis.steer_alive_status[i] || !chassis.wheel_alive_status[i])
        {
            chassis.error_flag = true; // 底盘存在电机掉线
        }
    }

    // 更新电机当前角度和速度值
    for (uint8_t i = 0; i < 4; i++)
    {
        // 获取舵向电机当前角度值
        // 舵向位置环使用连续总角度，避免每圈边界处目标角跳变。
        // chassis.now_steer_state.angle[i] = chassis.steer_motor[i].get_total_angle();
        chassis.now_steer_state.angle[i] = chassis.steer_motor[i].get_now_angle(); 
        chassis.now_steer_state.speed[i] = chassis.steer_motor[i].get_now_omega(); 

        // 获取轮向电机当前速度值
        chassis.now_wheel_state.angle[i] = chassis.wheel_motor[i].get_now_angle();
        chassis.now_wheel_state.speed[i] = chassis.wheel_motor[i].get_now_omega(); 
    }

    // 更新舵轮解算的相关参数
    const float imu_yaw = chassis.imu_data->yaw;
    chassis.steer_wheel.update_now_state(chassis.now_steer_state, chassis.now_wheel_state, imu_yaw);

    // 更新滤波后的轮电机速度值（一阶IIR低通，30Hz截止）
    
    // 使用底盘正运动学解算，计算底盘的实际速度
    chassis.steer_wheel.forward_calculate_callback();
}

/**
 * @brief 更新底盘ESKF测量值
 * @note  更新ESKF状态观测器的输入量
 */
void chassis_eskf_update_measure(void)
{
    // 目前先只信任底盘运动学正解的速度值，后续考虑使用ESKF融合解算的值
    chassis.now_robot_speed.vx = chassis.steer_wheel.get_robot_speed_vx();
    chassis.now_robot_speed.vy = chassis.steer_wheel.get_robot_speed_vy();
    chassis.now_robot_speed.vw = chassis.steer_wheel.get_robot_speed_vw();

    chassis.dt = bsp_dwt_get_deltat32(&chassis.time_now_us); // 获取采样周期，单位为秒


    // 更新ESKF状态观测器的输入量
    chassis.eskf_input.dt = chassis.dt;     // 更新采样时间
    chassis.eskf_input.wheel_vx = chassis.now_robot_speed.vx; // 底盘x轴速度
    chassis.eskf_input.wheel_vy = chassis.now_robot_speed.vy; // 底盘y轴速度
    chassis.eskf_input.wheel_vw = chassis.now_robot_speed.vw; // 底盘w角速度
    chassis.eskf_input.wheel_valid = (chassis.error_flag == false); // 底盘速度有效标志位

    chassis.eskf_input.imu_gx = -chassis.imu_data->gyro[1]; // IMU角速度x轴
    chassis.eskf_input.imu_gy = -chassis.imu_data->gyro[0]; // IMU角速度y轴
    chassis.eskf_input.imu_gz = chassis.imu_data->gyro[2]; // IMU角速度z轴

    chassis.eskf_input.imu_ax = -chassis.imu_data->accel[1]; // IMU加速度x轴
    chassis.eskf_input.imu_ay = -chassis.imu_data->accel[0]; // IMU加速度y轴
    chassis.eskf_input.imu_az = chassis.imu_data->accel[2]; // IMU加速度z轴

    chassis.eskf_input.roll = -chassis.imu_data->pitch; // IMU横滚角
    chassis.eskf_input.pitch = -chassis.imu_data->roll; // IMU俯仰角
    chassis.eskf_input.attitude_valid = true; // IMU姿态有效标志位

    chassis_eskf_update(&chassis.eskf, &chassis.eskf_input, &chassis.eskf_output);
}

/**
 * @brief 更新底盘决策源数据
 */
void chassis_robot_decision_source_update(void)
{
    chassis.source->chassis_now_vx = chassis.now_robot_speed.vx; // 底盘当前x轴速度
    chassis.source->chassis_now_vy = chassis.now_robot_speed.vy; // 底盘当前y轴速度
    chassis.source->chassis_now_vw = chassis.now_robot_speed.vw; // 底盘当前w角速度
}

/**
 * @brief 底盘整体遥控器控制函数
 * @note  根据远程控制指令，更新底盘的期望速度和期望位置等控制参数，进行底盘的远程控制
 */
void chassis_whole_remote_control(void)
{

#if ROBOT_AMOUNT_BOARD == 1     // 单板(一块H7)

    // 直接使用遥控器控制底盘速度
    chassis.target_robot_speed.vx = basic_math_dead_constrain((chassis.crsf->get_right_x() * CHASSIS_MAX_MOVE_SPEED), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.05f); // 将遥控器右摇杆Y轴值映射为底盘的x轴速度，并进行限幅和死区处理
    chassis.target_robot_speed.vy = basic_math_dead_constrain((chassis.crsf->get_right_y() * CHASSIS_MAX_MOVE_SPEED), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.08f); // 将遥控器右摇杆X轴值映射为底盘的y轴速度，并进行限幅和死区处理
    chassis.target_robot_speed.vw = basic_math_dead_constrain((chassis.crsf->get_left_y() * CHASSIS_MAX_ROTATE_SPEED), -CHASSIS_MAX_ROTATE_SPEED, CHASSIS_MAX_ROTATE_SPEED, 0.08f); // 将遥控器滚轮值映射为底盘的角速度，并进行限幅和死区处理

#elif ROBOT_AMOUNT_BOARD == 2   // 双板(两块H7)

    // 使用云台板发送的数据进行底盘控制
    if(chassis.now_mode == Chassis_Zero_Force_Mode)     // 底盘无力模式
    {
        chassis.pid_follow.pid_clear(); // 底盘跟随模式下，清除PID控制器的积分项和微分项
        chassis.target_robot_speed.vx = 0.0f; // 底盘无力模式下，底盘的目标速度为0
        chassis.target_robot_speed.vy = 0.0f; // 底盘无力模式下，底盘的目标速度为0
        chassis.target_robot_speed.vw = 0.0f; // 底盘无力模式下，底盘的目标角速度为0
    }

    else if(chassis.now_mode == Chassis_Follow_Mode)    // 底盘跟随模式
    {
        // 底盘跟随模式下，底盘的目标速度为CAN板间通讯获取的速度值
        chassis.target_robot_speed.vx = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vx_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vx值映射为底盘的x轴速度，并进行限幅和死区处理
        chassis.target_robot_speed.vy = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vy_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理
        // chassis.target_robot_speed.vy = basic_math_dead_constrain(0.0f, -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理

        // 跟随目标为云台-底盘对齐(偏航偏移等效为0)。取与当前偏移最近的0等效角作为目标，
        chassis.pid_follow.set_now(-chassis.yaw_angular_offset);
        chassis.pid_follow.set_target(0.0f);
        chassis.pid_follow.pid_calculate_callback();
        chassis.target_robot_speed.vw = basic_math_constrain(chassis.pid_follow.get_out(), -10.2f, 10.2f); // 将PID输出的角速度进行限幅处理
    }

    else if(chassis.now_mode == Chassis_Rotate_Mode)    // 底盘小陀螺模式
    {
        chassis.pid_follow.pid_clear();
        // 底盘小陀螺模式下，底盘的目标速度为CAN板间通讯获取的速度值
        chassis.target_robot_speed.vx = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vx_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vx值映射为底盘的x轴速度，并进行限幅和死区处理
        // chassis.target_robot_speed.vy = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vy_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理
        chassis.target_robot_speed.vy = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vy_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.05f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理
        // chassis.target_robot_speed.vw = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vz_control(), -CHASSIS_MAX_ROTATE_SPEED, CHASSIS_MAX_ROTATE_SPEED, 0.085f); // 将CAN板间通讯获取的wz值映射为底盘的角速度，并进行限幅和死区处理
        chassis.target_robot_speed.vw = CHASSIS_MAX_ROTATE_SPEED; // 底盘小陀螺模式下，底盘的目标角速度为3.5rad/s
    }

    else if(chassis.now_mode == Chassis_Free_Mode)    // 底盘自由模式
    {
        chassis.pid_follow.pid_clear();
        // 底盘自由模式下，底盘的目标速度为CAN板间通讯获取的速度值
        chassis.target_robot_speed.vx = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vx_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vx值映射为底盘的x轴速度，并进行限幅和死区处理
        // chassis.target_robot_speed.vy = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vy_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理
        chassis.target_robot_speed.vy = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vy_control(), -CHASSIS_MAX_MOVE_SPEED, CHASSIS_MAX_MOVE_SPEED, 0.085f); // 将CAN板间通讯获取的vy值映射为底盘的y轴速度，并进行限幅和死区处理
        chassis.target_robot_speed.vw = basic_math_dead_constrain(chassis.decision->can_board_communication.get_vz_control(), -CHASSIS_MAX_ROTATE_SPEED, CHASSIS_MAX_ROTATE_SPEED, 0.085f); // 将CAN板间通讯获取的wz值映射为底盘的角速度，并进行限幅和死区处理
    }

#endif

}

/**
 * @brief 底盘整体自动控制函数()
 */
void chassis_whole_auto_control(void)
{
    // 这里可以添加底盘自动控制的逻辑，例如根据传感器数据或预设路径进行控制
}

// 底盘整体移动控制函数，根据底盘工作模式，选择不同的控制方式
void chassis_overall_mobile_control(void)
{
    float sin_deflection = 0.0f, cos_deflection = 0.0f;

    // 根据当前控制方式选择目标速度来源(先更新target_robot_speed，再计算旋转矩阵)
    switch (chassis.now_method)
    {
        case Chassis_Lock_Method:
            // 底盘锁定模式下，目标速度直接置零
            chassis.target_robot_speed.vx = 0.0f;
            chassis.target_robot_speed.vy = 0.0f;
            chassis.target_robot_speed.vw = 0.0f;
            break;

        case Chassis_Manual_Method:
        case Chassis_Nav_Auto_Method:
            chassis_whole_remote_control(); // 底盘整体遥控器控制 → 更新target_robot_speed
            break;

        case Chassis_Pro_Auto_Method:
            chassis_whole_auto_control(); // 底盘整体自动运动控制 → 更新target_robot_speed
            break;

        default:
            break;
    }

    // 旋转矩阵的单位正余弦x,y分量(使用最新的target_robot_speed和yaw_angular_offset)
    cos_deflection = arm_cos_f32(chassis.yaw_angular_offset);
    sin_deflection = arm_sin_f32(chassis.yaw_angular_offset);

    // 将目标速度进行旋转矩阵变换，从云台坐标系转换到底盘坐标系
    chassis.map_robot_speed.vx = chassis.target_robot_speed.vx * cos_deflection - chassis.target_robot_speed.vy * sin_deflection; // 将目标速度进行旋转矩阵变换
    chassis.map_robot_speed.vy = chassis.target_robot_speed.vx * sin_deflection + chassis.target_robot_speed.vy * cos_deflection; // 将目标速度进行旋转矩阵变换
    chassis.map_robot_speed.vw = chassis.target_robot_speed.vw;

    // 平移速度矢量斜坡，旋转已经给出正确方向, 斜坡只限制矢量推进速度, 方向在起步/松杆期间严格保持
    chassis.slope_translation.set_target(chassis.map_robot_speed.vx, chassis.map_robot_speed.vy);
    chassis.slope_translation.slope_calculate_callback();
    chassis.slope_output_speed.vx = chassis.slope_translation.get_out_x();
    chassis.slope_output_speed.vy = chassis.slope_translation.get_out_y();

    chassis.slope_omega.set_target(chassis.map_robot_speed.vw);      // 设置斜坡函数的目标值为底盘的期望角速度
    // chassis.slope_omega.set_now_real(chassis.now_robot_speed.vw); // 设置斜坡函数的当前真实值为底盘的实际角速度
    chassis.slope_omega.slope_calculate_callback();                  // 计算斜坡函数的输出值
    chassis.slope_output_speed.vw = chassis.slope_omega.get_out();   // 获取斜坡函数的输出值作为底盘的期望角速度
}

/**
 * @brief 底盘电机计算函数
 * @note  计算电机控制参数
 */
void chassis_motor_calculate(void)
{
    // 更新底盘整体运动学参数
    chassis.steer_wheel.update_robot_state(chassis.slope_output_speed, chassis.now_mode);

#if CHASSIS_CONTROL_METHOD  // 力控启动
    chassis.pid_chassis_accel[0].set_target(chassis.slope_output_speed.vx); // 设置底盘加速度环的目标值为底盘的期望速度
    chassis.pid_chassis_accel[0].set_now(chassis.now_robot_speed.vx); // 设置底盘加速度环的当前值为底盘的实际速度
    chassis.pid_chassis_accel[0].pid_calculate_callback(); // 计算底盘加速度环的输出值
    chassis.target_accel.ax = chassis.pid_chassis_accel[0].get_out(); // 获取底盘加速度环的输出值作为底盘的期望加速度

    chassis.pid_chassis_accel[1].set_target(chassis.slope_output_speed.vy); // 设置底盘加速度环的目标值为底盘的期望速度
    chassis.pid_chassis_accel[1].set_now(chassis.now_robot_speed.vy); // 设置底盘加速度环的当前值为底盘的实际速度
    chassis.pid_chassis_accel[1].pid_calculate_callback(); // 计算底盘加速度环的输出值
    chassis.target_accel.ay = chassis.pid_chassis_accel[1].get_out(); // 获取底盘加速度环的输出值作为底盘的期望加速度

    chassis.pid_chassis_accel[2].set_target(chassis.slope_output_speed.vw); // 设置底盘加速度环的目标值为底盘的期望角速度
    chassis.pid_chassis_accel[2].set_now(chassis.now_robot_speed.vw); // 设置底盘加速度环的当前值为底盘的实际角速度
    chassis.pid_chassis_accel[2].pid_calculate_callback(); // 计算底盘加速度环的输出值
    chassis.target_accel.aw = chassis.pid_chassis_accel[2].get_out(); // 获取底盘加速度环的输出值作为底盘的期望角加速度

    chassis.steer_wheel.update_robot_accel(chassis.target_accel); // 更新底盘的期望加速度
    chassis.steer_wheel.mixed_calculate_callback();

#else
    chassis.steer_wheel.speed_calculate_callback();
#endif

    // 里程计解算
    chassis.steer_wheel.encoder_odometry_callback();

    chassis.odom_position.x = chassis.steer_wheel.get_position_x(); // 获取底盘实际位置
    chassis.odom_position.y = chassis.steer_wheel.get_position_y();
    chassis.odom_position.yaw = chassis.steer_wheel.get_position_yaw();

    // 电机控制参数更新
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.tgr_steer_state.angle[i] = chassis.steer_wheel.get_optimize_angle(i);
    #if CHASSIS_CONTROL_METHOD
        chassis.tgr_motor_torque[i] = chassis.steer_wheel.get_wheel_torque(i);  // 前馈力矩
    #endif
        chassis.tgr_wheel_state.speed[i] = chassis.steer_wheel.get_optimize_speed(i);
    }

    // 舵向电机PID计算
    for (uint8_t i = 0; i < 4; i++)
    {
        // 位置环
        chassis.pid_steer_angle[i].set_now(chassis.now_steer_state.angle[i]); // 设置电机当前角度值
        chassis.pid_steer_angle[i].set_target(chassis.tgr_steer_state.angle[i]); // 设置电机目标角度值
        chassis.pid_steer_angle[i].pid_calculate_callback(); // 计算电机控制参数
        // 位置环输出 + 舵向解算角速度前馈: 小陀螺时目标角持续旋转, 前馈弥补舵向相位滞后
        chassis.tgr_steer_state.speed[i] = chassis.pid_steer_angle[i].get_out() + chassis.steer_wheel.get_solution_angle_rate(i); // 获取电机控制参数

        // 速度环
        chassis.pid_steer_omega[i].set_now(chassis.now_steer_state.speed[i]); // 设置电机当前速度值
        chassis.pid_steer_omega[i].set_target(chassis.tgr_steer_state.speed[i]); // 设置电机目标速度值
        chassis.pid_steer_omega[i].pid_calculate_callback(); // 计算电机控制参数
    }

#if CHASSIS_CONTROL_METHOD // 力控底盘
    // 电机目标转矩值
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.tgr_motor_torque[i] = chassis.steer_wheel.get_wheel_torque(i);
    }
#endif

    // 轮向电机PID计算
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.pid_wheel_omega[i].set_now(chassis.now_wheel_state.speed[i]);
        chassis.pid_wheel_omega[i].set_target(chassis.tgr_wheel_state.speed[i]);
        chassis.pid_wheel_omega[i].pid_calculate_callback();
    }

    // 电机控制参数发送
    for (uint8_t i = 0; i < 4; i++)
    {
        const float friction_torque = chassis_wheel_friction_feedforward(i, chassis.tgr_wheel_state.speed[i]);
        chassis.steer_motor[i].set_target_torque(chassis.pid_steer_omega[i].get_out()); // 设置电机目标转矩值
        chassis.steer_motor[i].external_calculate_callback();

    #if CHASSIS_CONTROL_METHOD // 力控底盘(力矩前馈控制)
        chassis.wheel_motor[i].set_target_torque(chassis.tgr_motor_torque[i] + chassis.pid_wheel_omega[i].get_out() + friction_torque); // 设置轮向电机目标转矩值
        // chassis.wheel_motor[i].set_target_torque(chassis.tgr_motor_torque[i]); // 设置轮向电机目标转矩值
    #else   // 纯速控
        chassis.wheel_motor[i].set_target_torque(chassis.pid_wheel_omega[i].get_out() + friction_torque); // 设置轮向电机目标转矩值
    #endif
        chassis.wheel_motor[i].external_calculate_callback();
    }

    // for (uint8_t i = 0; i < 4; i++)
    // {
    //     chassis.steer_motor[i].set_control_torque(chassis.pid_steer_omega[i].get_out()); // 设置电机目标转矩值
    //     chassis.steer_motor[i].calculate_callback();

    //     chassis.wheel_motor[i].set_target_torque(chassis.pid_wheel_omega[i].get_out()); // 设置轮向电机目标转矩值
    //     chassis.wheel_motor[i].external_calculate_callback();
    // }

    // 发送数据
    bsp_can_1_to_4_transmit(&hfdcan1, 0x1fe, can1_0x1fe_tx_data, Can_Transmit_Frequency_Div1); // 发送电机控制参数
    bsp_can_1_to_4_transmit(&hfdcan2, 0x200, can2_0x200_tx_data, Can_Transmit_Frequency_Div1); // 发送电机控制参数
}

/**
 * @brief 底盘功率分配算法
 */
void chassis_power_cotrol(void)
{
    if(chassis.final_power_limit < 0.0f)
    {
        chassis.final_power_limit = 0.0f;
    }

    for(uint8_t i = 0; i < 4; i++)
    {
        chassis.m_states[i].speed_rad_s = chassis.wheel_motor[i].get_rotor_omega();

        chassis.power_motion[i].motor.model = &model_m3508;
        chassis.power_motion[i].motor.state = &chassis.m_states[i];
        chassis.power_motion[i].translation_cmd = chassis.steer_wheel.get_translation_torque(i) * M3508_TOQRUE_TO_CMD;
        chassis.power_motion[i].rotation_cmd = chassis.steer_wheel.get_rotation_torque(i) * M3508_TOQRUE_TO_CMD;
        chassis.power_motion[i].compensation_cmd = chassis.pid_wheel_omega[i].get_out() * M3508_TOQRUE_TO_CMD;
        chassis.power_motion[i].max_cmd = 16000.0f; // 电机最大命令电流
    }

    power_motion_priority_e power_priority = chassis.now_mode == Chassis_Rotate_Mode ? POWER_PRIORITY_ROTATION : POWER_PRIORITY_TRANSLATION;

    chassis.power_motion_status = power_ctrl_allocate_motion_with_priority(chassis.final_power_limit, 
                                  chassis.power_motion, 4, power_priority, &chassis.powern_result);

    if(chassis.power_motion_status == POWER_MOTION_OK || chassis.power_motion_status == POWER_MOTION_LIMITED)
    {
        for(uint8_t i = 0; i < 4; i++)
        {
            chassis.wheel_motor[i].power_control_calculate_callback(chassis.power_motion[i].motor.state->limited_cmd);
        }
    }

    else 
    {
        for(uint8_t i = 0; i < 4; i++)
        {
            chassis.wheel_motor[i].power_control_calculate_callback(0.0f);
        }
    }
}

/**
 * @brief 底盘电机PID测试
 */
void chasiss_motor_test(void)
{
    
    wave_generator_calc(&motor_wave);
    // 舵向电机PID计算
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.tgr_steer_state.angle[i] = wave_generator_get_value(&motor_wave);
        // 位置环
        chassis.pid_steer_angle[i].set_now(chassis.now_steer_state.angle[i]); // 设置电机当前角度值
        chassis.pid_steer_angle[i].set_target(chassis.tgr_steer_state.angle[i]); // 设置电机目标角度值
        chassis.pid_steer_angle[i].pid_calculate_callback(); // 计算电机控制参数
        chassis.tgr_steer_state.speed[i] = chassis.pid_steer_angle[i].get_out(); // 获取电机控制参数
        // chassis.tgr_steer_state.speed[i] = wave_generator_get_value(&motor_wave); // 获取波形发生器的输出值作为电机目标角度值

        // 速度环
        chassis.pid_steer_omega[i].set_now(chassis.now_steer_state.speed[i]); // 设置电机当前速度值
        chassis.pid_steer_omega[i].set_target(chassis.tgr_steer_state.speed[i]); // 设置电机目标速度值
        chassis.pid_steer_omega[i].pid_calculate_callback(); // 计算电机控制参数
    }

    // 轮向电机PID计算
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.tgr_wheel_state.speed[i] = wave_generator_get_value(&motor_wave);
        chassis.pid_wheel_omega[i].set_now(chassis.now_wheel_state.speed[i]);
        chassis.pid_wheel_omega[i].set_target(chassis.tgr_wheel_state.speed[i]);
        chassis.pid_wheel_omega[i].pid_calculate_callback();
        ffd_torque[i] = chassis_wheel_friction_feedforward(i, chassis.tgr_wheel_state.speed[i]);
    }

    // 电机控制参数发送
    for (uint8_t i = 0; i < 4; i++)
    {
        chassis.steer_motor[i].set_target_torque(chassis.pid_steer_omega[i].get_out()); // 设置电机目标转矩值
        chassis.steer_motor[i].external_calculate_callback();

        chassis.wheel_motor[i].set_target_torque(chassis.pid_wheel_omega[i].get_out()); // 设置轮向电机目标转矩值
        chassis.wheel_motor[i].external_calculate_callback();
    }

    // for (uint8_t i = 0; i < 4; i++)
    // {
    //      chassis.steer_motor[i].set_control_torque(0.0f); // 设置电机目标转矩值
    //     // chassis.steer_motor[i].set_control_torque(chassis.pid_steer_omega[i].get_out()); // 设置电机目标转矩值
    //     chassis.steer_motor[i].calculate_callback();

    //     chassis.wheel_motor[i].set_target_torque(chassis.pid_wheel_omega[i].get_out()); // 设置轮向电机目标转矩值
    //     chassis.wheel_motor[i].external_calculate_callback();
    // }


    // 发送数据
    // bsp_can_1_to_4_transmit(&hfdcan1, 0x1fe, can1_0x1fe_tx_data, Can_Transmit_Frequency_Div1); // 发送电机控制参数
    bsp_can_1_to_4_transmit(&hfdcan2, 0x200, can2_0x200_tx_data, Can_Transmit_Frequency_Div1); // 发送电机控制参数
}

/*
void chassis_power_calculate(void)
{
    // initial_give_power = rotor_toque * chassis.wheel_motor[1].get_out() * chassis.wheel_motor[1].get_rotor_omega() + 
    //                      Power_K1 * chassis.wheel_motor[1].get_rotor_omega() * chassis.wheel_motor[1].get_rotor_omega() + 
    //                      Power_K2 * chassis.wheel_motor[1].get_out() * chassis.wheel_motor[1].get_out() * rotor_toque * rotor_toque + Power_C;

    // rx_give_power = rotor_toque * chassis.wheel_motor[1].get_rotor_current() * chassis.wheel_motor[1].get_rotor_omega() + 
    //                 Power_K1 * chassis.wheel_motor[1].get_rotor_omega() * chassis.wheel_motor[1].get_rotor_omega() + 
    //                 Power_K2 * chassis.wheel_motor[1].get_rotor_current() * chassis.wheel_motor[1].get_rotor_current() * rotor_toque * rotor_toque + Power_C;

    // lowpass_filter_rx.set_now_input(rx_give_power);
    // lowpass_filter_rx.low_calculate_callback();

    // lowpass_filter_initial.set_now_input(initial_give_power);
    // lowpass_filter_initial.low_calculate_callback();

    // lowpass_filter_power.set_now_input((float)chassis.power->power);
    // lowpass_filter_power.low_calculate_callback();

    chassis.motor_rotor_omega[0] = chassis.wheel_motor[0].get_rotor_omega();
    chassis.motor_rotor_omega[1] = chassis.wheel_motor[1].get_rotor_omega();
    chassis.motor_rotor_omega[2] = chassis.wheel_motor[2].get_rotor_omega();
    chassis.motor_rotor_omega[3] = chassis.wheel_motor[3].get_rotor_omega();

    chassis.motor_rotor_current[0] = chassis.wheel_motor[0].get_rotor_current();
    chassis.motor_rotor_current[1] = chassis.wheel_motor[1].get_rotor_current();
    chassis.motor_rotor_current[2] = chassis.wheel_motor[2].get_rotor_current();
    chassis.motor_rotor_current[3] = chassis.wheel_motor[3].get_rotor_current();

    // 运动学逆解

    // 转子目标角速度
    chassis.motor_target_omega[0] = chassis.target_motor_status.wheel_speed[0] * (3591.0f / 187.0f);
    chassis.motor_target_omega[1] = chassis.target_motor_status.wheel_speed[1] * (3591.0f / 187.0f);
    chassis.motor_target_omega[2] = chassis.target_motor_status.wheel_speed[2] * (3591.0f / 187.0f);
    chassis.motor_target_omega[3] = chassis.target_motor_status.wheel_speed[3] * (3591.0f / 187.0f);

    chassis.pid_steer_omega[0].set_now(chassis.now_motor_status.wheel_speed[0]);
    chassis.pid_steer_omega[1].set_now(chassis.now_motor_status.wheel_speed[1]);
    chassis.pid_steer_omega[2].set_now(chassis.now_motor_status.wheel_speed[2]);
    chassis.pid_steer_omega[3].set_now(chassis.now_motor_status.wheel_speed[3]);

    chassis.pid_steer_omega[0].set_target(chassis.target_motor_status.wheel_speed[0]);
    chassis.pid_steer_omega[1].set_target(chassis.target_motor_status.wheel_speed[1]);
    chassis.pid_steer_omega[2].set_target(chassis.target_motor_status.wheel_speed[2]);
    chassis.pid_steer_omega[3].set_target(chassis.target_motor_status.wheel_speed[3]);

    chassis.pid_steer_omega[0].pid_calculate_callback();
    chassis.pid_steer_omega[1].pid_calculate_callback();
    chassis.pid_steer_omega[2].pid_calculate_callback();
    chassis.pid_steer_omega[3].pid_calculate_callback();

    chassis.motor_target_output[0] = chassis.pid_steer_omega[0].get_out() / (0.3f / (3591.0f / 187.0f)) / (3591.0f / 187.0f) * (16384.0f / 20.0f);
    chassis.motor_target_output[1] = chassis.pid_steer_omega[1].get_out() / (0.3f / (3591.0f / 187.0f)) / (3591.0f / 187.0f) * (16384.0f / 20.0f);
    chassis.motor_target_output[2] = chassis.pid_steer_omega[2].get_out() / (0.3f / (3591.0f / 187.0f)) / (3591.0f / 187.0f) * (16384.0f / 20.0f);
    chassis.motor_target_output[3] = chassis.pid_steer_omega[3].get_out() / (0.3f / (3591.0f / 187.0f)) / (3591.0f / 187.0f) * (16384.0f / 20.0f);

    // chassis.motor_out[0] = 0.0f;
    // chassis.motor_out[1] = 0.0f;
    // chassis.motor_out[2] = 0.0f;
    // chassis.motor_out[3] = 0.0f;

    // chassis.control_power.update_measure(chassis.motor_rotor_current, chassis.motor_rotor_omega);
    // chassis.control_power.power_calculate_callback(chassis.motor_out, chassis.motor_rotor_omega);

    // chassis.wheel_motor[0].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(0));
    // chassis.wheel_motor[1].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(1));
    // chassis.wheel_motor[2].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(2));
    // chassis.wheel_motor[3].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(3));

    // chassis.wheel_motor[0].power_control_calculate_callback(chassis.motor_out[0]);
    // chassis.wheel_motor[1].power_control_calculate_callback(chassis.motor_out[1]);
    // chassis.wheel_motor[2].power_control_calculate_callback(chassis.motor_out[2]);
    // chassis.wheel_motor[3].power_control_calculate_callback(chassis.motor_out[3]);

    chassis.control_power.update_measure(chassis.motor_rotor_omega, chassis.motor_rotor_current, chassis.motor_target_omega, chassis.motor_target_output, chassis.motor_alive_status);
    chassis.control_power.calculate_callback();
    chassis.control_power.rls_calculate_callback(chassis.power->power);

    chassis.wheel_motor[0].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(0));
    chassis.wheel_motor[1].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(1));
    chassis.wheel_motor[2].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(2));
    chassis.wheel_motor[3].power_control_calculate_callback(chassis.control_power.get_motor_rotor_out(3));

    bsp_can_1_to_4_transmit(&hfdcan1, 0x200, can1_0x200_tx_data, Can_Transmit_Frequency_Div1); // 发送电机控制参数
}
*/

/**
 * @brief 底盘任务函数
 */
extern "C" void chassis_task(void *argument)
{
    // 初始化底盘相关参数和电机
    chassis_init(); 

    // 延时等待底盘初始化完成
    osDelay(1000); 

    for(;;)
    {
        // 1. 更新底盘控制模式
        chassis_update_mode();

        // 2. 更新底盘测量值
        chassis_update_measure();

        // 3. 更新底盘ESKF测量值
        chassis_eskf_update_measure();

        // 4. 更新底盘决策源数据
        chassis_robot_decision_source_update(); 

        // 5. 底盘整体移动控制
        chassis_overall_mobile_control();

        // 6. 底盘电机计算
        // chasiss_motor_test();
        chassis_motor_calculate();   // 常规闭环控制
        // chassis_motor_sys_indef();   // 扫频辨识占用本帧(开环力矩输出)
        // chassis_power_calculate();

        // chassis_motor_control_test(); // 底盘电机控制测试

        // 7. 延时等待下一次循环
        osDelay(1); 
    }
}
