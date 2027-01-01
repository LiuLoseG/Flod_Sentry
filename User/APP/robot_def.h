/**
 * @file robot_def.h
 * @author Robin Liu (19038200162@163.com)
 * @brief 机器人相关物理参数宏定义文件
 * @note 该文件用于定义机器人相关的物理参数和宏定义，便于在整个项目中统一使用和管理这些参数。
         通过集中定义，可以提高代码的可维护性和可读性，避免在多个文件中重复定义相同的参数。
 * @date 2026-07-19
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */
#pragma once

/*--------------------------------------------------机器人整体控制-------------------------------------------------------*/

// 机器人单双板设定
#define ROBOT_AMOUNT_BOARD 2 // 单板模式(1)/双板模式(2)

/*--------------------------------------------------底盘-------------------------------------------------------*/   

// 底盘最大平动速度，单位m/s
#define CHASSIS_MAX_MOVE_SPEED 3.0f 
// 底盘最大转动速度，单位rad/s
#define CHASSIS_MAX_ROTATE_SPEED 8.0f

/*--------------------------------------------------云台-------------------------------------------------------*/

/*--------------------------Gimbal_All-------------------------------*/

#define CHASSIS_YAW_MID_ANGLE 1.64509869f // 底盘于云台yaw的旋转矩阵中位角

/*--------------------------Small_Yaw-------------------------------*/     

// #define SMALL_YAW_DOWN_MIN_ANGLE -0.02631736f // -1.71288121f - SMALL_YAW_MOTOR_MID_ANGLE = -0.02631736小yaw轴向下时的最小角度 (单位: rad)
// #define SMALL_YAW_DOWN_MAX_ANGLE 0.02631736f // -1.66024649 - SMALL_YAW_MOTOR_MID_ANGLE = 0.02631736小yaw轴向下时的最大角度 (单位: rad)

#define SMALL_YAW_DOWN_MIN_ANGLE -0.03231736f // -1.71288121f - SMALL_YAW_MOTOR_MID_ANGLE = -0.02631736小yaw轴向下时的最小角度 (单位: rad)
#define SMALL_YAW_DOWN_MAX_ANGLE 0.03231736f // -1.66024649 - SMALL_YAW_MOTOR_MID_ANGLE = 0.02631736小yaw轴向下时的最大角度 (单位: rad)

#define SMALL_YAW_MOTOR_MID_ANGLE -1.67578f  // 小yaw电机中间位置角度 (单位: rad)     
// #define SMALL_YAW_MIN_OFFSET -0.32695707f       // 云台YAW轴限辐，-2.05352092 - SMALL_YAW_MOTOR_MID_ANGLE = -0.36695707 留0.04f的余量       
#define SMALL_YAW_MIN_OFFSET -0.4215f       // 云台YAW轴限辐，-2.15831 - SMALL_YAW_MOTOR_MID_ANGLE = -0.36695707 留0.04f的余量       
#define SMALL_YAW_MAX_OFFSET 0.45f         // 云台YAW轴限辐，-1.19315 - SMALL_YAW_MOTOR_MID_ANGLE = 0.4157567 留0.04f的余量  

#define SMALL_YAW_ANGLE_INCREMENT_RATION 0.0025f // 小yaw电机单次角度增量系数 (单位: rad/单位输入)

#define SMALL_YAW_TORQUE_LIMIT 2.5f             // 小yaw电机扭矩限幅 (单位: N·m)

/*--------------------------Small_Pitch-----------------------------*/   

#define SMALL_PITCH_DOWN_MIN_ANGLE -2.06397104f // 小pitch轴向下时的角度 (单位: rad)
#define SMALL_PITCH_DOWN_MAX_ANGLE -1.79073071f // 小pitch轴向下时的最大角度 (单位: rad)

#define SMALL_PITCH_MOTOR_MID_ANGLE -0.975132346f       // 小pitch轴电机中间位置角度 (单位: rad)
#define SMALL_PITCH_MIN_OFFSET -0.322427654f            // 小PITCH轴限辐，-1.29756-(-0.975132346) = -0.988458874 留0.04f的余量
// #define SMALL_PITCH_MIN_OFFSET -0.458458874f
#define SMALL_PITCH_MAX_OFFSET 0.659132331f             // 小PITCH轴限辐，-0.316000015-(-0.975132346) = 0.659132331 留0.08f的余量            
#define SMALL_PITCH_ANGLE_INCREMENT_RATION 0.0020f      // pitch电机单次角度增量系数 (单位: rad/单位输入)      

#define SMALL_PITCH_TORQUE_LIMIT 2.4f                   // 小pitch电机扭矩限幅 (单位: N·m)      

/*----------------------------Big_Yaw-------------------------------*/   

#define BIG_YAW_SCAN_OMEGA 1.0f                         // 大yaw扫描角速度 (单位: rad/s)
#define BIG_YAW_FOLD_HOLD_TORQUE_LIMIT 1.2f             // 折叠/展开运动过程中大yaw航向保持力矩限幅 (单位: N·m), 保留抵消底盘旋转的能力又不与动作反作用力矩硬拽
#define BIG_YAW_MOTOR_MID_ANGLE 0.67399f               // 大yaw电机中间位置角度 (单位: rad)
#define BIG_YAW_ANGLE_INCREMENT_RATION 0.0025f          // 大yaw电机单次角度增量系数 (单位: rad/单位输入)

// 大yaw摩擦前馈
#define BIG_YAW_TORQUE_LIMIT 2.1f                       // 大yaw总力矩限幅 (单位: N·m), 与速度环 out_max 一致
#define BIG_YAW_FF_TORQUE_LIMIT 1.2f                    // 前馈力矩限幅 (单位: N·m)
#define BIG_YAW_CHASSIS_VW_TIMEOUT_MS 20u               // 底盘角速度超时, 超过则前馈归零 (单位: ms)
#define BIG_YAW_FF_RAMP_MS 50u                          // 前馈增益渐变时间 (单位: ms)

/*----------------------------Big_Pitch-----------------------------*/  

#define BIG_PITCH_MOTOR_FIL_DIF_ANGLE 0.08f    // 大pitch电机角度到位判断阈值 (单位: rad)
#define BIG_PITCH_READY_EXIT_ANGLE 0.1f        // 大pitch到位退出阈值(滞回), 防止阈值附近抖动 (单位: rad)
#define BIG_PITCH_READY_DWELL_CYCLES 30u        // 大pitch到位需连续保持的控制周期数(约30ms)

// 大pitch处于展开/折叠运动过程的判定(带滞回); 运动期间大yaw使用动作开始时锁存的世界系航向目标,由折叠态角度环抵消底盘旋转, 同时限制保持力矩, 避免与展开/折叠动作对拽
#define BIG_PITCH_MOVING_ANGLE 0.1f            // 目标与反馈偏差超过该值判定为运动 (单位: rad)
#define BIG_PITCH_MOVING_OMEGA 0.8f            // 大pitch角速度超过该值判定为运动 (单位: rad/s)
#define BIG_PITCH_MOVING_EXIT_OMEGA 0.5f       // 退出运动状态的角速度阈值 (单位: rad/s)
#define BIG_PITCH_MOVING_DWELL_CYCLES 20u       // 角速度低于退出阈值需连续保持的周期数(约20ms)
#define BIG_PITCH_START_ANGLE -0.0999f      // 大pitch电机起始角度 (单位: rad)
#define BIG_PITCH_DOWN_CHECK_ANGLE -0.28f      // 大pitch轴向下时的角度 (单位: rad)
#define BIG_PITCH_MOTOR_TAG_ANGLE -2.19640636f  // 大pitch轴电机目标位置角度 (单位: rad)

#define BIG_PITCH_TORQUE_LIMIT 2.0f             // 大pitch轴电机扭矩限幅 (单位: N·m)

/*--------------------------------------------------发射机构-------------------------------------------------------*/

// 摩擦轮电机速度设定
// #define FRICT_MOTOR_SPEED_SET 800.0f
#define FRICT_MOTOR_SPEED_SET 740.0f    // 22m/s
// #define FRICT_MOTOR_SPEED_SET 400.0f

// 摩擦轮电机加速完成的速度差阈值, 超过被认为加速完成
#define FRICT_MOTOR_SPEED_DELTA_THRESHOLD 5.0f

// 摩擦轮电机扭矩自适应滤波参数(观测/热量检测用: 平稳深度平滑, 突变快速跟踪)
#define FRICT_TORQUE_ALPHA_MIN 0.04f   // 平稳段滤波系数(等效低通约6.4Hz@1kHz)
#define FRICT_TORQUE_ALPHA_MAX 0.95f   // 突变段滤波系数(快速跟踪)
#define FRICT_TORQUE_ERR_LOW   0.010f  // 偏差低于此值使用α_min
#define FRICT_TORQUE_ERR_HIGH  0.030f  // 偏差高于此值使用α_max(真实力矩事件)

// 拨盘电机齿轮减速比
#define TRTGGER_TOOTHED_REDUCTION 1.1818182f    // 52/44

// 拨盘满载弹丸数量
#define TRIGGER_PILL_NUM        9.0f               

// 拨盘电机每发射一发弹丸转动的角度值，单位rad
#define TRIGGER_PILL_TURN_RAD ((TRTGGER_TOOTHED_REDUCTION * 2.0f * PI) / TRIGGER_PILL_NUM)       

// 拨盘电机默认旋转频率18HZ(单位: Hz)
#define TRIGGER_AMMO_FREQUENCY_DEFAULT   10.0f
// 拨盘电机默认旋转速度18HZ(单位: rad/s)
#define TRIGGER_DRIVER_OMEGA_DEFAULT ((TRIGGER_AMMO_FREQUENCY_DEFAULT / 9.0f * TRTGGER_TOOTHED_REDUCTION) * 2.0f * PI)

// 拨盘电机扭矩自适应滤波参数(卡弹检测用: 平稳深度平滑, 突变快速跟踪)
#define TRIGGER_TORQUE_ALPHA_MIN 0.04f   // 平稳段滤波系数(等效低通约6.6Hz@1kHz)
#define TRIGGER_TORQUE_ALPHA_MAX 0.95f   // 突变段滤波系数(快速跟踪)
#define TRIGGER_TORQUE_ERR_LOW   0.05f   // 偏差低于此值使用α_min
#define TRIGGER_TORQUE_ERR_HIGH  0.60f   // 偏差高于此值使用α_max(卡弹更早触发快速跟踪)

// 停火热量阀值
#define HEAT_CEASEFIRE_THRESHOLD 20.0f
// 减速热量阀值
#define HEAT_SLOWDOWN_THRESHOLD 50.0f
