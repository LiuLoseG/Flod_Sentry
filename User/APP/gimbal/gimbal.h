/**
 * @file gimbal.h
 * @author Robin Liu (19038200162@163.com)
 * @brief 
 * @date 2026-11-08
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#pragma once

#include "dm_motor.h"
#include "imu_temp_ctrl.h"
#include "hi12_imu.h"
#include "remote_center.h"

#include "pid.h"
#include "arm_math.h"
#include "slope_math.h"
#include "frequency_filter.h"
#include "controller.h"

#include "robot_def.h"
#include "basic_math.h"

#include "robot_decision.h"
#include "general_filter.h"
#include "wave_generator.h"
#include "feedforward.h"
#include "gimbal_identification.h"

// 选择是否开启小云台跟踪规划
#ifndef SMALL_GIMBAL_TRACK_PLAN
#define SMALL_GIMBAL_TRACK_PLAN 0   // 0: 关闭小云台跟踪规划，1: 开启小云台跟踪规划
#endif

#ifndef GIMBAL_IDENTIFICATION_ENABLE
#define GIMBAL_IDENTIFICATION_ENABLE 0   // 0: 关闭系统辨识，1: 开启系统辨识
#endif

// 大pitch下降时小轴回中目标的单周期最大变化量，避免目标角度突变造成冲击。
#define GIMBAL_SMALL_PITCH_RETURN_STEP_RAD 0.0051f

// 小yaw前馈参考世界系角速度限幅, rad/s (与 big yaw 目标角速度限幅 ±3.0 一致)
#define GIMBAL_SMALL_YAW_FF_REF_LIMIT 3.0f

// 小yaw前馈参考角加速度限幅, rad/s^2 (与 small_yaw_ff_tracker_config.max_accel_rad_s2 一致)
#define GIMBAL_SMALL_YAW_FF_REF_ACCEL_LIMIT 8.0f

// 判定小yaw目标接近行程限位的余量, rad (限幅后等于边界时关闭前馈)
#define GIMBAL_SMALL_YAW_FF_LIMIT_MARGIN_RAD 0.001f

// 小pitch前馈参考角速度限幅, rad/s (与 small_pitch_ff_tracker_config.max_rate_rad_s 一致)
#define GIMBAL_SMALL_PITCH_FF_REF_LIMIT 3.0f

// 小pitch前馈参考角加速度限幅, rad/s^2 (与 small_pitch_ff_tracker_config.max_accel_rad_s2 一致)
#define GIMBAL_SMALL_PITCH_FF_REF_ACCEL_LIMIT 8.0f

// 判定小pitch目标接近行程限位的余量, rad
#define GIMBAL_SMALL_PITCH_FF_LIMIT_MARGIN_RAD 0.001f

/**
 * @brief 云台模式枚举
 */
typedef enum
{
    Gimbal_Method_Zero_Force = 0,     // 云台无力模式，全部控制量设置为0
    Gimbal_Method_Manual = 1,         // 云台手动模式
    Gimbal_Method_Auto = 2,           // 云台自动模式
} gimbal_method_e;

/**
 * @brief 云台控制模式
 */
typedef enum
{
    Gimbal_Auto_Disable = 0,        // 自瞄关闭
    Gimbal_Auto_Follow = 1,         // 自瞄跟随 
    Gimbal_Auto_Scan = 2,           // 自瞄扫描
} gimbal_auto_mode_e;


/**
 * @brief 大pitch电机状态
 */
typedef enum
{
    Gimbal_Big_Pitch_Down = 1,        // 大pitch电机位于下方
    Gimbal_Big_Pitch_Progress = 2,    // 大pitch电机正在运动
    Gimbal_Big_Pitch_Up = 3,          // 大pitch电机位于上方
} gimbal_big_pitch_status_e;

/**
 * @brief 云台原始控制数据输入和滤波值
 */
typedef struct
{
    float yaw_angle;          // 目标偏航角度
    float pitch_angle;        // 目标俯仰角度

    float yaw_omega;          // 目标偏航角速度
    float pitch_omega;        // 目标俯仰角速度

    float yaw_accel;         // 目标偏航加速度
    float pitch_accel;       // 目标俯仰加速度
} gimbal_input_control_t;

/**
 * @brief 云台角度、角速度结构体
 * @note 云台目标和观测的角度、角速度(反馈来源：陀螺仪)
 */
typedef struct
{
    float gimbal_yaw_angle;          // 云台偏航角度(IMU)

    float small_yaw_angle;           // 小yaw角度
    float small_pitch_angle;         // 小pitch角度
    float big_yaw_angle;             // 大yaw展开态角度(小yaw电机相对角)
    float big_yaw_fold_angle;        // 大yaw折叠态角度(-IMU yaw)
    float big_pitch_angle;           // 大pitch角度

    float small_yaw_omega;           // 小yaw角速度
    float small_pitch_omega;         // 小pitch角速度
    float big_yaw_omega;             // 大yaw展开态角速度
    float big_yaw_fold_omega;        // 大yaw折叠态角速度
    float big_pitch_omega;           // 大pitch角速度

    gimbal_big_pitch_status_e big_pitch_status;           // 大pitch电机状态

} gimbal_observate_control_t;

/**
 * @brief 云台电机前馈结构体
 * @note 云台电机前馈量，用于补偿电机的惯性和负载变化，提升控制性能
 */
typedef struct
{
    float chassis_angular; // 底盘角速度补偿前馈量

    float small_yaw_omega; // 小yaw电机角速度前馈
    float small_pitch_omega; // 小pitch电机角速度前馈
    float big_yaw_omega;   // 大yaw电机角速度前馈
    float big_pitch_omega; // 大pitch电机角速度前馈

    float small_yaw_accel;  // 小yaw目标角加速度, rad/s^2
    float small_pitch_accel; // 小pitch目标角加速度, rad/s^2
    float big_yaw_accel;    // 大yaw目标角加速度, rad/s^2
    float big_pitch_accel;  // 大pitch目标角加速度, rad/s^

} gimbal_motor_feedforward_t;

typedef struct
{
    float small_yaw_omega;          // 小yaw电机角速度前馈
    float small_pitch_omega;        // 小pitch电机角速度前馈
    float big_yaw_chassis_omega;    // 大yaw与底盘关节角速度前馈
} gimbal_joint_dynamics_feedforward_t;

/**
 * @brief 单轴前馈参考状态结构体
 */
typedef struct
{
    float ref_omega;   // 期望角速度参考, rad/s, 来自操作/自瞄前馈而非角度环反馈
    float ref_accel;   // 期望角加速度参考, rad/s^2, 来自自瞄前馈, 用于惯性项 J*acc
    bool ref_valid;    // 前馈参考有效
} gimbal_ff_ref_t;

/**
 * @brief 云台自瞄低通滤波器结构体
 */
typedef struct
{
    low_pass_filter_class yaw_angle;
    low_pass_filter_class pitch_angle;

    low_pass_filter_class yaw_omega;
    low_pass_filter_class pitch_omega;

    low_pass_filter_class yaw_accel;
    low_pass_filter_class pitch_accel;
} gimbal_pc_filter_t;

/**
 * @brief 云台前馈低通滤波器结构体
 */
typedef struct
{
    // 底盘角速度补偿前馈低通滤波器(大yaw的底盘转动角度补偿量)
    low_pass_filter_class chassis_angular;
    // 小yaw轴前馈角速度低通滤波器(期望头部世界系角速度 - 大yaw级实测角速度)
    low_pass_filter_class small_yaw_omega;
    // 小pitch轴前馈角速度低通滤波器(期望小pitch角速度参考, 无上游共轴耦合)
    low_pass_filter_class small_pitch_omega;
    // 大yaw轴前馈角速度低通滤波器(手动模式下展开状态的大yaw转动角速度补偿量)
    low_pass_filter_class big_yaw_omega;
} gimbal_ffd_filter_t;

/**
 * @brief 观测原始数据低通滤波器
 */
typedef struct
{
    low_pass_filter_class small_yaw_omega;           // 小yaw角速度
    low_pass_filter_class small_pitch_omega;         // 小pitch角速度
    low_pass_filter_class big_yaw_omega;             // 大yaw角速度
    low_pass_filter_class big_pit_omega;           // 大pitch角速度
} gimbal_observate_filter_t;

/**
 * @brief 云台任务两次反馈时间s
 */
typedef struct
{
    float small_yaw_s;     // 小yaw电机反馈时间戳(s)
    float small_pitch_s;   // 小pitch电机反馈时间戳(s)
    float big_yaw_s;       // 大yaw电机反馈时间戳(s)
    float big_pitch_s;     // 大pitch电机反馈时间戳(s)
} gimbal_feedback_timestamp_t;

/**
 * @brief 云台电机反馈时间戳us
 */
typedef struct
{
    uint32_t small_yaw_us;     // 小yaw电机反馈时间戳(us)
    uint32_t small_pitch_us;   // 小pitch电机反馈时间戳(us)
    uint32_t big_yaw_us;       // 大yaw电机反馈时间戳(us)
    uint32_t big_pitch_us;     // 大pitch电机反馈时间戳(us)
} gimbal_timestamp_us_t;

/**
 * @brief 云台PID结构体
 * @note 云台角度和角速度的PID控制器，用于实现精确的姿态控制
 */
typedef struct
{
    pid_class angle; // 云台角度PID控制器
    pid_class speed; // 云台角速度PID控制器
} gimbal_pid_t;

/**
 * @brief 云台结构体
 * @note 云台的主结构体，包含所有云台相关的数据和控制逻辑
 */
typedef struct
{

/*-------------------------------------总观测指针--------------------------------------------*/    
    crsf_tbd_class *crsf;       // 遥控器对象指针
    volatile imu_data_resolve_t *imu_data; // IMU数据对象指针 (volatile: 中断中更新)
    volatile hi12_gyro *hi12_imu;       // 陀螺仪对象指针 (volatile: 中断中更新)  
    gimbal_decision_source_t *source;   // 云台控制用于决策的源数据
    robot_decision_class *decision;     // 机器人决策对象指针

/*------------------------------当期值、目标值、滤波值获取-------------------------------------*/
    // 传感器当前值
    gimbal_observate_control_t now_val;
    // 传感器滤波值          
    gimbal_observate_control_t now_fil_val;    

    // 原始输入目标值
    gimbal_input_control_t input_val;
     // 原始输入目标值滤波
    gimbal_input_control_t input_fil_val;

    // 控制量目标值   
    gimbal_observate_control_t target_val;  

    // 前馈滤波量
    gimbal_motor_feedforward_t ffd_fil_val;  

    // 小pitch轴IMU限辐角度
    float small_pitch_imu_limit_angle; 
    // 大pitch电机限辐角度
    bool big_pitch_ready; 
    // 上一周期大pitch到位标志, 用于检测翻转时重建大yaw目标
    bool last_big_pitch_ready;
    // 大pitch到位判定去抖计数(连续满足阈值的时间)
    uint16_t big_pitch_ready_dwell_cnt;
    // 大pitch处于展开/折叠运动过程中(带滞回); 运动期间大yaw不做航向保持
    bool big_pitch_moving;
    // 大pitch运动结束判定去抖计数
    uint16_t big_pitch_moving_dwell_cnt;

    // 小yaw,小pitch角度扫描方向标志
    bool small_pit_towards_flag;
    bool small_yaw_towards_flag;

    float big_yaw_rho; // 大yaw跟随小yaw的趋近率
    slope_class big_yaw_omega_slope; // 大yaw展开态角速度斜坡规划器
    slope_class big_yaw_fold_omega_slope; // 大yaw折叠态角速度斜坡规划器

/*------------------------------------控制器低通滤波器---------------------------------------------*/
    // 云台自瞄低通滤波器对象
    gimbal_pc_filter_t pc_filter;  

    // 云台前馈量低通滤波器对象
    gimbal_ffd_filter_t ffd_filter;  

    // 大pitch目标值低通滤波器(限制角度变化量)
    low_pass_filter_class big_pit_ang_fil;

    gimbal_observate_filter_t observate_filter; // 云台观测值低通滤波器对象

/*------------------------------------系统前馈控制量---------------------------------------------*/
    Feedforward_t small_pitch_ffd; // 小pitch轴前馈控制量

    // 云台关节动力学前馈量
    gimbal_joint_dynamics_feedforward_t joint_dynamics_ffd;

    // 小yaw / 小pitch前馈参考状态
    gimbal_ff_ref_t small_yaw_ff_ref;
    gimbal_ff_ref_t small_pitch_ff_ref;

/*------------------------------------重力/摩擦力+系统辨识参数----------------------------------------*/
    gimbal_identification_t ident_small_yaw;
    gimbal_identification_config_t ident_small_yaw_config;
    gimbal_identification_sample_t ident_small_yaw_sample;
    gimbal_identification_output_t ident_small_yaw_output;

    gimbal_identification_t ident_small_pitch;
    gimbal_identification_config_t ident_small_pitch_config;
    gimbal_identification_sample_t ident_small_pitch_sample;
    gimbal_identification_output_t ident_small_pitch_output;

    /* 大pitch轴(与大pitch电机同轴, 受重力): 与 small_pitch 同构的 5 参模型 */
    gimbal_identification_t ident_big_pitch;
    gimbal_identification_config_t ident_big_pitch_config;
    gimbal_identification_sample_t ident_big_pitch_sample;
    gimbal_identification_output_t ident_big_pitch_output;

    /* 大yaw轴(折叠态航向保持, 与底盘转速耦合): 3 参模型 J/B/Fc, 无重力 */
    gimbal_identification_t ident_big_yaw;
    gimbal_identification_config_t ident_big_yaw_config;
    gimbal_identification_sample_t ident_big_yaw_sample;
    gimbal_identification_output_t ident_big_yaw_output;

/*------------------------------------前馈补偿量---------------------------------------------*/
#if SMALL_GIMBAL_TRACK_PLAN
    feedforward_tracker_t small_yaw_ff_tracker;     // 小yaw前馈参考信号调理器
    feedforward_tracker_t small_pitch_ff_tracker;   // 小pitch前馈参考信号调理器
#endif
    feedforward_output_t small_yaw_ff_out; // 小yaw轴前馈计算输出
    feedforward_output_t pitch_ff_out;     // 小pitch轴前馈计算输出
    feedforward_output_t big_yaw_ff_out;   // 大yaw轴摩擦前馈计算输出

    float big_yaw_ff_gain;      // 大yaw前馈增益(0~1), 模式切换/展开折叠时渐变, Zero_Force 时归零

    float big_pit_gravity_comp;        // 大pitch轴前馈重力补偿量, 单位: N·m

/*----------------------------------遥控器控制PID---------------------------------------------*/
    gimbal_pid_t rc_small_yaw_pid;
    gimbal_pid_t rc_small_pitch_pid;

    gimbal_pid_t rc_big_yaw_pid;
    gimbal_pid_t rc_big_yaw_fold_pid;   // 折叠态大yaw PID(与展开态独立整定)
    gimbal_pid_t rc_big_pitch_pid;

/*-----------------------------------自瞄控制PID----------------------------------------------*/
    gimbal_pid_t pc_small_yaw_pid;
    gimbal_pid_t pc_small_pitch_pid;

    gimbal_pid_t pc_big_yaw_pid;
    gimbal_pid_t pc_big_yaw_fold_pid;   // 折叠态大yaw PID(与展开态独立整定)
    gimbal_pid_t pc_big_pitch_pid;

/*------------------------------------电机对象创建---------------------------------------------*/
    dm_motor_normal_class small_yaw_motor;    // 小yaw电机对象
    dm_motor_normal_class small_pitch_motor;  // 小pitch电机对象

    dm_motor_normal_class big_yaw_motor;      // 大yaw电机对象
    dm_motor_normal_class big_pitch_motor;    // 大pitch电机对象

    gimbal_feedback_timestamp_t feedback_timestamp; // 云台电机反馈时间(s)
    gimbal_timestamp_us_t timestamp; // 云台电机反馈时间戳(us)
/*------------------------------------云台控制方式---------------------------------------------*/
    gimbal_method_e now_method; // 云台控制方式
    gimbal_method_e last_method; // 云台上一次控制方式, 用于检测模式切换

    gimbal_auto_mode_e now_mode; // 云台当前控制模式
    gimbal_auto_mode_e last_mode; // 云台上次控制模式


    bool control_ready; // 云台任务自检

} gimbal_t;