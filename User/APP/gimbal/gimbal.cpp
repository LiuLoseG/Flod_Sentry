/**
 * @file gimbal.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 
 * @date 2026-11-08
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "gimbal.h"

// 统一CAN分发层
#include "can_distribution.h"

// 安全守护进程(电机离线检测)
#include "dm_motor.h"
#include "dsp/basic_math_functions.h"
#include "dsp/fast_math_functions.h"
#include "gimbal_identification.h"
#include "pid.h"
#include "robot_def.h"
#include "safe_daemon_process.h"
#include "wave_generator.h"
#include "bsp_dwt.h"
#include "feedforward.h"

// 统一数学库
#include "arm_math.h"
#include "basic_math.h"
#include <cmath>
#include <cstring>

// FreeRTOS
#include "freertos.h"
#include "cmsis_os2.h"

// 云台总结构体
gimbal_t gimbal;

// 调试变量

// // 大yaw前馈辨识参数(调试观测)
// typedef struct
// {
//     float big_yaw_angle;
//     float big_yaw_omega;
//     float big_yaw_torque;
//     float big_yaw_torque_cmd;

//     uint8_t seq_num;
//     float chassis_tar_angular; // 底盘目标角速度
//     float chassis_angular; // 底盘角速度
// } gimbal_indent_t;

// gimbal_indent_t gimbal_indent=
// {
//     .big_yaw_angle = 0.0f,
//     .big_yaw_omega = 0.0f,
//     .big_yaw_torque = 0.0f,
//     .big_yaw_torque_cmd = 0.0f,

//     .seq_num = 0u,
//     .chassis_tar_angular = 0.0f,
//     .chassis_angular = 0.0f
// };

wave_generator_t test_wave; // 波形发生器

// 扫敌模式下的yaw，pitch角度增量系数，单位rad/单位输入
float small_pitch_c_angle = 0.00065f;
float small_yaw_c_angle = 0.00112f;

// 调试目标值
float debug_data = 0.0f;
float test_torque = 0.0f;

/**
 * @brief 小pitch轴前馈参数
 * @note 故意不加 const: 便于在 Ozone 中直接改写做参数迭代, 重新上电恢复下表的初值
 *       模型与辨识同构: tau = J*acc + B*rate + Fc*tanh(rate/eps) + A*sin(q) + C*cos(q)
 *       计算公式见 feedforward_calculate(), 小pitch 与大pitch 共用同一套实现。
 */
const feedforward_param_t pitch_ff = {
    0.0040149251f,      // j: RLS 在线辨识值 (原值 0.0109 是辨识初值, 比在线估计大 48 倍)
    0.0162701607f,      // b: RLS 在线辨识值, 协方差偏大, 需高加速度激励后复核
    0.152315259f,       // fc: 实测滞回半宽 ≈0.13 N·m; 原值 0.553 会让摩擦前馈过补偿约 4 倍
    0.08f,              // eps: 与辨识配置 friction_velocity_rad_s 保持一致
    -0.0614492036f,     // grav_sin: 静态实测拟合 A≈-0.03~-0.08, 原值保留待复核
    0.995969772f,       // grav_cos: 静态实测拟合 C≈1.00~1.05
    0.5f,               // dynamic_max: ≈J*max_accel + B*max_rate + Fc, 须远小于 SMALL_PITCH_TORQUE_LIMIT
    FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S // eps_min_rad_s: tanh 速度尺度下限
};

/**
 * @brief 小yaw轴系统辨识前馈参数
 * @note 小yaw辨识模型不包含重力项；完成辨识后将 J/B/Fc 填入本表。
 *       前馈输入 joint_dynamics_ffd.small_yaw_omega = LPF(psi_dot_ref - om1), 即相机保持目标运动所需的关节速率
 *       (运动学: psi_dot = om1 + q_dot2), 因此该表同时承担"臂转动 -> 小yaw跟随"的解耦前馈。
 *       2026-12-12 实测(直线 ±1.2 m/s): 所需力矩 ~0.13 N·m, 原 fc=0.08/eps=0.20 只出 0.054 N·m,
 *       关节实际速率只有需求的 67%~81%, 相机每段漂 ~2°; 故按实测工作点重标定。
 */
const feedforward_param_t small_yaw_ff = {
    0.001f,               // j: RLS 在线辨识值
    0.0761054382f,        // b: RLS 在线辨识值
    0.13f,                // fc: 实测所需摩擦补偿 ~0.13 N·m (原 0.08 只覆盖需求的一半)
    0.10f,                // eps: 工作点参考速率 0.16~0.20 rad/s, 0.20 会削掉 1/3; fc/eps 同时受环路增益约束(见文档)
    0.0f,                 // grav_sin: 小yaw无重力项
    0.0f,                 // grav_cos: 小yaw无重力项
    0.65f,                // dynamic_max: 动态前馈限幅，须小于 SMALL_YAW_TORQUE_LIMIT
    FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S // eps_min_rad_s: tanh 速度尺度下限
};

/**
 * @brief 大yaw摩擦前馈参数
 * @note 模型: tau = J*acc + B*rate + Fc*tanh(rate/eps) + A*sin(q) + C*cos(q)
 */
const feedforward_param_t big_yaw_ff = {
    0.0f,           // j: 不可辨识; 航向保持 psi_ddot_ref = 0, 不需要
    0.040f,         // b: 粘滞阻尼, N·m·s/rad  (离线 WLS: 0.02106 ± 0.00119)
    0.257f,         // fc: 库仑摩擦, N·m       (离线 WLS: 0.3233 ± 0.0039)
    0.30f,          // eps: tanh 速度尺度, rad/s (数据不可辨识, 取经验值)
    0.0f,           // grav_sin: yaw 轴无重力
    0.0f,           // grav_cos
    1.0f,           // dynamic_max: 动态项限幅, N·m
    FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S
};
// 前馈比例(0~1.5), 上线调参用; 0.8 = 保守起步, 1.0 = 辨识原值(仿真最优)
float big_yaw_ff_scale = 0.8f;

// /**
//  * @brief 大pitch轴重力前馈参数
//  * @note 仅使用重力项, 默认全 0
//  *       辨识完成前前馈恒为 0, 不改变任何现有控制行为。
//  *       辨识流程: 跑速度扫掠 → 读 gimbal.ident_big_pitch_output.model → 填回本表
//  */
// const feedforward_param_t big_pitch_ff = {
//     0.0f,                           // j: 不使用动态前馈
//     0.0f,                           // b: 不使用动态前馈
//     0.0f,                           // fc: 不使用动态前馈
//     0.08f,                          // eps: 与辨识配置 friction_velocity_rad_s 保持一致
//     0.0f,                           // grav_sin: 待辨识
//     0.0f,                           // grav_cos: 待辨识
//     0.0f,                           // dynamic_max: 禁用动态前馈
//     FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S // eps_min_rad_s: tanh 速度尺度下限
// };

#if SMALL_GIMBAL_TRACK_PLAN
/**
 * @brief 小yaw前馈参考调理配置
 * @note 本表是初始化参数; Ozone 中可直接改写该表, 重新调用初始化后生效。
 *       运行中调参请改写 small_yaw_ff_tracker.config, 下一拍生效。
 *       截止频率由 general_filter 的一阶低通实现, 采样周期取实际控制周期。
 */
feedforward_tracker_config_t small_yaw_ff_tracker_config = {
    3.0f,                                 // max_rate_rad_s
    8.0f,                                 // max_accel_rad_s2
    10.0f,                                // rate_filter_cutoff_hz: 等效原 alpha=0.2 @ 100 Hz(τ≈44.8 ms)
    8.0f,                                 // accel_filter_cutoff_hz: 等效原 alpha=0.08 @ 100 Hz(τ≈120 ms)
    20.0f,                                // accel_jerk_limit_rad_s3
    FEEDFORWARD_DEFAULT_REF_DT_MAX_S      // ref_dt_max_s
};

/**
 * @brief 小pitch前馈参考调理配置
 * @note 本表是初始化参数; Ozone 中可直接改写该表, 重新调用初始化后生效。
 *       运行中调参请改写 gimbal.small_pitch_ff_tracker.config, 下一拍生效。
 */
feedforward_tracker_config_t small_pitch_ff_tracker_config = {
    3.0f,                                 // max_rate_rad_s
    8.0f,                                 // max_accel_rad_s2
    10.0f,                                // rate_filter_cutoff_hz: 等效原 alpha=0.2 @ 100 Hz(τ≈44.8 ms)
    8.0f,                                 // accel_filter_cutoff_hz: 等效原 alpha=0.08 @ 100 Hz(τ≈120 ms)
    20.0f,                                // accel_jerk_limit_rad_s3
    FEEDFORWARD_DEFAULT_REF_DT_MAX_S      // ref_dt_max_s
};
#endif
/*------------------------------------云台电机can接收对象(注册到统一分发层）-------------------------------------------*/
static void small_yaw_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    gimbal.small_yaw_motor.can_rx_callback();     // CAN1 0x11
    gimbal.timestamp.small_yaw_us = (uint32_t)bsp_dwt_get_timeline_us(); // 更新时间戳
}

static void small_pitch_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    gimbal.small_pitch_motor.can_rx_callback();   // CAN1 0x12
    gimbal.timestamp.small_pitch_us = (uint32_t)bsp_dwt_get_timeline_us(); // 更新时间戳
}

static void big_pitch_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    gimbal.big_pitch_motor.can_rx_callback();     // CAN1 0x13
    gimbal.timestamp.big_pitch_us = (uint32_t)bsp_dwt_get_timeline_us(); // 更新时间戳
}

static void big_yaw_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    gimbal.big_yaw_motor.can_rx_callback();       // CAN2 0x14
    gimbal.timestamp.big_yaw_us = (uint32_t)bsp_dwt_get_timeline_us(); // 更新时间戳
}

/*------------------------------------云台控制辅助函数-------------------------------------------*/

/**
 * @brief 限制目标角度的变化量
 */
static float gimbal_limit_target_step(float current, float target, float max_step)
{
    const float delta = target - current;
    return current + basic_math_constrain(delta, -max_step, max_step);
}

/**
 * @brief 将世界系角度目标折算到当前反馈附近, 使误差落在[-PI, PI]
 * @note 折叠态航向目标锁存于动作开始, 反馈跨越±PI回卷时直接作差会跳变2*PI
 */
static float gimbal_wrap_target_near_now(float target, float now)
{
    return now + basic_math_loop_constrain(target - now, -PI, PI);
}

/**
 * @brief 大yaw摩擦前馈(折叠态 / 展开态通用)
 * @param psi_dot_ref 大yaw目标世界系角速度(rad/s), 即该状态速度环的反馈
 * @return 力矩前馈(N·m), 与 set_control_torque 同符号, 已按 scale/渐变增益/模型限幅处理
 * @note 运动学关系: q_dot = omega_c - psi_dot, 电机正方向与底盘同向。
 * 无目标角速度的情况下, 传入 psi_dot_ref = 0 即可, 让摩擦前馈抵消底盘转动引起的关节摩擦。
 */
static float gimbal_big_yaw_ff_calculate(float psi_dot_ref)
{
    if (!gimbal.decision->can_board_communication.is_chassis_data_fresh(BIG_YAW_CHASSIS_VW_TIMEOUT_MS))
    {
        gimbal.ffd_filter.chassis_angular.reset(0.0f);
        feedforward_output_reset(&gimbal.big_yaw_ff_out);
        return 0.0f;
    }

    // 大yaw关节实际角速度 = 底盘角速度 - 大yaw实际世界角速度
    gimbal.joint_dynamics_ffd.big_yaw_chassis_omega = gimbal.ffd_fil_val.chassis_angular - psi_dot_ref;

    feedforward_calculate(&big_yaw_ff, 0.0f, gimbal.joint_dynamics_ffd.big_yaw_chassis_omega, 
                          0.0f, BIG_YAW_FF_TORQUE_LIMIT, &gimbal.big_yaw_ff_out);

    return (gimbal.big_yaw_ff_out.total_nm * big_yaw_ff_scale) * gimbal.big_yaw_ff_gain;
}

/**
 * @brief 上位机自瞄数据是否有效(在线且控制模式非0)
 */
static bool gimbal_pc_aim_data_valid(void)
{
    return (gimbal.decision->pc_to_mcu_aim.get_status() == PC_Connection_Status_Enable) &&
           (gimbal.decision->pc_to_mcu_aim.get_control_mode() != 0);
}

/**
 * @brief 清零单轴前馈参考状态
 */
static void gimbal_ff_ref_clear(gimbal_ff_ref_t *ref)
{
    if (ref == NULL) return;
    ref->ref_omega = 0.0f;
    ref->ref_accel = 0.0f;
    ref->ref_valid = false;
}

/**
 * @brief 更新单轴前馈参考状态
 * @param ref 参考状态结构体
 * @param omega 期望角速度(rad/s)
 * @param accel 期望角加速度(rad/s^2)
 * @param omega_limit 角速度限幅(rad/s)
 * @param accel_limit 角加速度限幅(rad/s^2)
 * @param valid 参考是否有效; false 时清零全部字段
 */
static void gimbal_ff_ref_update(gimbal_ff_ref_t *ref, float omega, float accel,
                                 float omega_limit, float accel_limit, bool valid)
{
    gimbal_ff_ref_clear(ref);
    if (ref == NULL || !valid) return;

    const float omega_cmd = isfinite(omega) ? omega : 0.0f;
    const float accel_cmd = isfinite(accel) ? accel : 0.0f;
    ref->ref_omega = basic_math_constrain(omega_cmd, -omega_limit, omega_limit);
    ref->ref_accel = basic_math_constrain(accel_cmd, -accel_limit, accel_limit);
    ref->ref_valid = true;
}

/**
 * @brief 判断单轴目标是否处于可叠加前馈的有效行程内
 * @param target_angle 当前轴目标角度, rad
 * @param min_angle 行程下限, rad
 * @param max_angle 行程上限, rad
 * @param margin 接近行程限位时的关闭余量, rad
 * @return true=可叠加速率/加速度前馈; false=大pitch动作中或目标接近/达到行程限位
 * @note 目标被行程限幅钳住后, 速率前馈叠加到速度环目标会继续把轴顶向限位, 需关闭。
 */
static bool gimbal_small_axis_tracking_valid(float target_angle, float min_angle, float max_angle, float margin)
{
    return !gimbal.big_pitch_moving &&
           (target_angle > (min_angle + margin)) &&
           (target_angle < (max_angle - margin));
}

/**
 * @brief 小yaw前馈使能判断
 * @note 展开态、参考有效且大pitch不处于折叠目标时才允许前馈
 */
static bool gimbal_small_yaw_ff_enable(void)
{
    return gimbal.big_pitch_ready && gimbal.small_yaw_ff_ref.ref_valid &&
           (gimbal.target_val.big_pitch_status != Gimbal_Big_Pitch_Down);
}

/**
 * @brief 清零小yaw关节动力学前馈状态
 */
static void gimbal_small_yaw_ff_reset(void)
{
    gimbal.joint_dynamics_ffd.small_yaw_omega = 0.0f;
    gimbal.ffd_fil_val.small_yaw_omega = 0.0f;
    gimbal.ffd_filter.small_yaw_omega.reset(0.0f);
    feedforward_output_reset(&gimbal.small_yaw_ff_out);
#if SMALL_GIMBAL_TRACK_PLAN
    feedforward_tracker_reset(&gimbal.small_yaw_ff_tracker);
#endif
}

/**
 * @brief 小yaw关节动力学前馈
 * @param psi_dot_ref 期望头部世界系yaw角速度参考(rad/s), 来自操作/自瞄前馈, 不使用角度环反馈输出
 * @param accel_ref 期望关节角加速度参考(rad/s^2), 来自自瞄前馈, 用于惯性项 J*acc
 * @param dt_s 控制周期(s), 仅参考跟踪器使用
 * @param enable 前馈使能; false 时清零状态, 用于折叠态、限位饱和或非跟踪分支
 * @note 运动学关系: q_dot2 = psi_dot_ref - om1, om1 为大yaw级实测世界系角速度。
 *       参考与 om1 同一拍作差后统一低通, 避免两路滤波相位不一致。
 */
static void gimbal_small_yaw_ff_calculate(float psi_dot_ref, float accel_ref, float dt_s, bool enable)
{
    if (!enable)
    {
        gimbal_small_yaw_ff_reset();
        return;
    }

    if (!isfinite(accel_ref))
    {
        accel_ref = 0.0f;
    }

    gimbal.ffd_filter.small_yaw_omega.set_now_input(psi_dot_ref - gimbal.now_val.big_yaw_omega);
    gimbal.ffd_filter.small_yaw_omega.low_calculate_callback();
    gimbal.joint_dynamics_ffd.small_yaw_omega = gimbal.ffd_filter.small_yaw_omega.get_out();
    gimbal.ffd_fil_val.small_yaw_omega = gimbal.joint_dynamics_ffd.small_yaw_omega;

#if SMALL_GIMBAL_TRACK_PLAN
    feedforward_tracker_update(&gimbal.small_yaw_ff_tracker, gimbal.joint_dynamics_ffd.small_yaw_omega,
                               accel_ref, dt_s);
    feedforward_calculate(&small_yaw_ff, gimbal.now_val.small_yaw_angle,
                          gimbal.small_yaw_ff_tracker.rate_rad_s, gimbal.small_yaw_ff_tracker.accel_rad_s2,
                          SMALL_YAW_TORQUE_LIMIT, &gimbal.small_yaw_ff_out);
#else
    (void)dt_s;
    feedforward_calculate(&small_yaw_ff, gimbal.now_val.small_yaw_angle,
                          gimbal.joint_dynamics_ffd.small_yaw_omega, accel_ref,
                          SMALL_YAW_TORQUE_LIMIT, &gimbal.small_yaw_ff_out);
#endif
}

/**
 * @brief 清零小pitch前馈速率与滤波状态
 * @note 不清理 pitch_ff_out 的重力项, 重力补偿由 gimbal_small_pitch_ff_calculate 每拍按当前角度计算
 */
static void gimbal_small_pitch_ff_reset(void)
{
    gimbal.joint_dynamics_ffd.small_pitch_omega = 0.0f;
    gimbal.ffd_fil_val.small_pitch_omega = 0.0f;
    gimbal.ffd_filter.small_pitch_omega.reset(0.0f);
#if SMALL_GIMBAL_TRACK_PLAN
    feedforward_tracker_reset(&gimbal.small_pitch_ff_tracker);
#endif
}

/**
 * @brief 小pitch轴前馈(重力项 + 速率/加速度前馈)
 * @param omega_ref 期望小pitch角速度参考(rad/s), 来自上位机前馈
 * @param accel_ref 期望小pitch角加速度参考(rad/s^2), 来自自瞄前馈, 用于惯性项 J*acc
 * @param dt_s 控制周期(s), 仅参考跟踪器使用
 * @param rate_valid 速率/加速度参考是否有效; false 时动态项按0处理, 仅保留当前角度下的重力补偿
 * @note 小pitch为独立俯仰轴, 无大小yaw共轴耦合, 不需要减上游角速度。
 *       重力补偿与 rate_valid 无关, 每拍都按 now_val.small_pitch_angle 计算。
 */
static void gimbal_small_pitch_ff_calculate(float omega_ref, float accel_ref, float dt_s, bool rate_valid)
{
    if (!isfinite(accel_ref))
    {
        accel_ref = 0.0f;
    }

    if (rate_valid)
    {
        gimbal.ffd_filter.small_pitch_omega.set_now_input(omega_ref);
        gimbal.ffd_filter.small_pitch_omega.low_calculate_callback();
        gimbal.joint_dynamics_ffd.small_pitch_omega = gimbal.ffd_filter.small_pitch_omega.get_out();
    }
    else
    {
        gimbal.ffd_filter.small_pitch_omega.reset(0.0f);
        gimbal.joint_dynamics_ffd.small_pitch_omega = 0.0f;
        accel_ref = 0.0f;
    }
    gimbal.ffd_fil_val.small_pitch_omega = gimbal.joint_dynamics_ffd.small_pitch_omega;

#if SMALL_GIMBAL_TRACK_PLAN
    if (rate_valid)
    {
        feedforward_tracker_update(&gimbal.small_pitch_ff_tracker, gimbal.joint_dynamics_ffd.small_pitch_omega,
                                   accel_ref, dt_s);
        feedforward_calculate(&pitch_ff, gimbal.now_val.small_pitch_angle,
                              gimbal.small_pitch_ff_tracker.rate_rad_s, gimbal.small_pitch_ff_tracker.accel_rad_s2,
                              SMALL_PITCH_TORQUE_LIMIT, &gimbal.pitch_ff_out);
    }
    else
    {
        feedforward_tracker_reset(&gimbal.small_pitch_ff_tracker);
        // 速率门控关闭时仍按当前角度计算重力项
        feedforward_calculate(&pitch_ff, gimbal.now_val.small_pitch_angle,
                              0.0f, 0.0f, SMALL_PITCH_TORQUE_LIMIT, &gimbal.pitch_ff_out);
    }
#else
    (void)dt_s;
    // 动态项为0时 feedforward_calculate 仍输出当前角度下的重力项
    feedforward_calculate(&pitch_ff, gimbal.now_val.small_pitch_angle,
                          gimbal.joint_dynamics_ffd.small_pitch_omega, rate_valid ? accel_ref : 0.0f,
                          SMALL_PITCH_TORQUE_LIMIT, &gimbal.pitch_ff_out);
#endif
}

/*------------------------------------云台电机系统辨识函数-------------------------------------------*/
#if GIMBAL_IDENTIFICATION_ENABLE
/**
 * @brief 云台小yaw轴系统辨识初始化函数
 */
static void small_yaw_identification_config_init(gimbal_identification_config_t *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    config->axis = GIMBAL_IDENTIFICATION_YAW;
    config->configuration_id = GIMBAL_IDENTIFICATION_YAW;   // 必须与样本里的 configuration_id 一致，否则每帧都会被判为配置不匹配
    config->window_s = 0.05f;                 // 50 ms：仿真验证过 20/30/50/80/120/200 ms，50 ms 精度最优
    config->max_gap_s = 0.05f;                // 50 ms：仿真表明 35 ms 的偶发抖动若超限会反复丢弃未完成窗口
    config->feedback_timeout_s = 0.02f;       // 反馈超过 20 ms 未更新就丢弃，避免错位回归
    config->friction_velocity_rad_s = 0.08f;  // tanh 平滑 sign(omega)，约覆盖低速摩擦过渡区

    config->accept_saturated = true;          // 饱和样本仍参与回归：指令限幅时反馈的力矩就是限幅后的真实值，仿真验证饱和数据可用
    config->max_relative_uncertainty = 5.0f;  // 可信门限 = sqrt(P_ii)/|theta_i|。仿真标定: 良好激励 0.7~1.7，不足激励 50+。5.0 可放行 ±0.20 rad 以上的激励，拦住 ±0.10 rad 以下。

    rls_last_default_config(&config->rls, 3u);

    config->rls.initial[0] = 0.0187080242f;          // J 起步量：仅用于 RLS 初值，不是实测标定值
    config->rls.initial[1] = 0.168810293f;         // B 起步量：保持与小型云台输出轴量级同阶
    config->rls.initial[2] = 0.0995386392f;          // Fc 起步量：给低速摩擦项一个非零可学习初值

    config->rls.minimum[0] = 0.000001f;      // J 必须为正，禁止 RLS 退化成非物理负惯量
    config->rls.minimum[1] = 0.0f;
    config->rls.minimum[2] = 0.0f;

    config->rls.maximum[0] = 1.0f;           // 覆盖常见云台等效惯量，超出需按实测机构放宽
    config->rls.maximum[1] = 5.0f;           // B 上界避免噪声把阻尼推向异常大值
    config->rls.maximum[2] = 5.0f;           // Fc 上界与最大反馈扭矩同量级

    config->rls.feature_scale[0] = 10.0f;    // 角加速度通常最大，缩放改善 J 列条件数
    config->rls.dt_min_s = 0.000001f;
    config->rls.dt_max_s = 0.1f;
}

/**
 * @brief 云台小pitch轴系统辨识初始化函数
 */
static void small_pitch_identification_config_init(gimbal_identification_config_t *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));

    config->axis = GIMBAL_IDENTIFICATION_PITCH;
    config->configuration_id = GIMBAL_IDENTIFICATION_PITCH;   // 必须与样本里的 configuration_id 一致，否则每帧都会被判为配置不匹配
    config->window_s = 0.05f;                 // 50 ms：仿真验证过 20/30/50/80/120/200 ms，50 ms 精度最优
    config->max_gap_s = 0.05f;                // 50 ms：仿真表明 35 ms 的偶发抖动若超限会反复丢弃未完成窗口
    config->feedback_timeout_s = 0.02f;       // 反馈超过 20 ms 未更新就丢弃，避免错位回归
    config->friction_velocity_rad_s = 0.08f;  // tanh 平滑 sign(omega)，约覆盖低速摩擦过渡区

    config->accept_saturated = true;          // 饱和样本仍参与回归：指令限幅时反馈的力矩就是限幅后的真实值，仿真验证饱和数据可用
    config->max_relative_uncertainty = 5.0f;  // 可信门限 = sqrt(P_ii)/|theta_i|。仿真标定: 良好激励 0.7~1.7，不足激励 50+。5.0 可放行 ±0.20 rad 以上的激励，拦住 ±0.10 rad 以下。

    rls_last_default_config(&config->rls, 5u);

    config->rls.initial[0] = 0.000226f;          // J 起步量：仅用于 RLS 初值，不是实测标定值
    config->rls.initial[1] = 0.0146f;         // B 起步量：保持与小型云台输出轴量级同阶
    config->rls.initial[2] = 0.13f;          // Fc 起步量：给低速摩擦项一个非零可学习初值
    config->rls.initial[3] = -0.134125665f;       // sin 重力项无先验方向，使用零中心
    config->rls.initial[4] = 1.00039673f;       // cos 重力项提供轻微非零起点，避免初期完全失激励

    config->rls.minimum[0] = 0.000001f;      // J 必须为正，禁止 RLS 退化成非物理负惯量
    config->rls.minimum[1] = 0.0f;
    config->rls.minimum[2] = 0.0f;
    config->rls.minimum[3] = -5.0f;
    config->rls.minimum[4] = -5.0f;

    config->rls.maximum[0] = 1.0f;           // 覆盖常见云台等效惯量，超出需按实测机构放宽
    config->rls.maximum[1] = 5.0f;           // B 上界避免噪声把阻尼推向异常大值
    config->rls.maximum[2] = 5.0f;           // Fc 上界与最大反馈扭矩同量级
    config->rls.maximum[3] = 5.0f;
    config->rls.maximum[4] = 5.0f;

    config->rls.feature_scale[0] = 10.0f;    // 角加速度通常最大，缩放改善 J 列条件数

    config->rls.dt_min_s = 0.000001f;
    config->rls.dt_max_s = 0.1f;
}

/**
 * @brief 云台大pitch轴系统辨识初始化函数
 * @note 与 small_pitch 同构(绕水平轴, 受重力), 但量级完全不同:
 *       实测惯量 J≈0.007 kg·m^2、重力项幅值≈0.6 N·m、扫掠速度 ±0.6 rad/s。
 *       辨识结果直接填入 big_pitch_ff, 作为速度环的前馈。
 */
static void big_pitch_identification_config_init(gimbal_identification_config_t *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));

    config->axis = GIMBAL_IDENTIFICATION_BIG_PITCH;
    config->configuration_id = GIMBAL_IDENTIFICATION_BIG_PITCH;   // 必须与样本里的 configuration_id 一致，否则每帧都会被判为配置不匹配
    config->window_s = 0.05f;                 // 50 ms：与小pitch一致, 兼顾单帧噪声与激励频率
    config->max_gap_s = 0.05f;                // 50 ms：容忍偶发调度抖动, 不跨越明显丢帧
    config->feedback_timeout_s = 0.02f;       // 反馈超过 20 ms 未更新就丢弃，避免错位回归
    config->friction_velocity_rad_s = 0.08f;  // tanh 平滑 sign(omega)，约覆盖低速摩擦过渡区
    config->accept_saturated = true;          // 饱和样本仍参与回归：指令限幅时反馈的力矩就是限幅后的真实值，仿真验证饱和数据可用
    config->derive_rate_from_angle = true;    // 大pitch 速度环不可靠, 由角度环微分得到速度, 仅用于辨识
    config->rate_window_samples = 20u;        // 20 个采样点的滑动均值窗口, 约 20~30 ms, 用于平滑微分噪声

    config->max_relative_uncertainty = 5.0f;  // 可信门限 = sqrt(P_ii)/|theta_i|。仿真标定: 良好激励 0.7~1.7，不足激励 50+。5.0 可放行 ±0.20 rad 以上的激励，拦住 ±0.10 rad 以下。

    rls_last_default_config(&config->rls, 5u);

    config->rls.initial[0] = 0.0072f;         // J: 由换向瞬态反解的初值(0.005~0.008), 仅作起点
    config->rls.initial[1] = 0.12f;           // B: 由扫掠稳态力矩反解的初值
    config->rls.initial[2] = 0.10f;           // Fc: 起步给一个非零可学习值
    config->rls.initial[3] = 0.0f;            // sin 重力项无先验方向，使用零中心
    config->rls.initial[4] = 0.0f;            // cos 重力项同上, 由扫掠数据自行学习

    config->rls.minimum[0] = 0.000001f;       // J 必须为正，禁止 RLS 退化成非物理负惯量
    config->rls.minimum[1] = 0.0f;
    config->rls.minimum[2] = 0.0f;
    config->rls.minimum[3] = -5.0f;
    config->rls.minimum[4] = -5.0f;

    config->rls.maximum[0] = 1.0f;            // 大pitch 输出轴等效惯量上界(实测 0.007, 留两个数量级)
    config->rls.maximum[1] = 5.0f;            // B 上界避免噪声把阻尼推向异常大值
    config->rls.maximum[2] = 5.0f;            // Fc 上界与最大反馈扭矩同量级
    config->rls.maximum[3] = 5.0f;
    config->rls.maximum[4] = 5.0f;

    config->rls.feature_scale[0] = 10.0f;     // 角加速度通常最大，缩放改善 J 列条件数

    config->rls.dt_min_s = 0.000001f;
    config->rls.dt_max_s = 0.1f;
}

/**
 * @brief 云台大yaw轴辨识初始化(手动 + 自动模式共用)
 * @note 3 参数模型 J/B/Fc(无重力)。初值取(B=0.02106, Fc=0.3233, tau@5=0.424 N·m)。
 */
static void big_yaw_identification_config_init(gimbal_identification_config_t *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));

    config->axis = GIMBAL_IDENTIFICATION_YAW;
    config->configuration_id = GIMBAL_IDENTIFICATION_YAW;
    config->window_s = 0.05f;
    config->max_gap_s = 0.02f;
    config->feedback_timeout_s = 0.01f;
    config->friction_velocity_rad_s = 0.30f;  // 与离线拟合的 eps 一致
    config->accept_saturated = false;         // 大yaw 速度环 out_max 2.8, 饱和样本优先丢弃
    config->derive_rate_from_angle = false;   // 电机速度分度约 1e-3 rad/s, 直接使用
    config->rate_window_samples = 20u;

    config->max_relative_uncertainty = 0.0f;

    rls_last_default_config(&config->rls, 3u);

    config->rls.initial[0] = 0.06382f;       // J: 离线尝试值(低置信), 仅作起点
    config->rls.initial[1] = 0.03076f;       // B: 离线 WLS (0.02106 ± 0.00119)
    config->rls.initial[2] = 0.30511f;       // Fc: 离线 WLS (0.3233 ± 0.0039)

    config->rls.minimum[0] = 1e-6f;           // J > 0
    config->rls.minimum[1] = 0.0f;
    config->rls.minimum[2] = 0.0f;

    config->rls.maximum[0] = 0.5f;            // 覆盖常见云台惯量, 超出需按机械放宽
    config->rls.maximum[1] = 1.0f;
    config->rls.maximum[2] = 2.0f;

    config->rls.feature_scale[0] = 10.0f;     // 角加速度最大, 缩放改善 J 列条件数

    config->rls.dt_min_s = 1e-6f;
    config->rls.dt_max_s = 0.1f;
}

/**
 * @brief 填充云台系统辨识样本
 */
static void gimbal_identification_sample_fill(gimbal_identification_sample_t *sample, uint32_t dt_us, float feedback_s, uint32_t seg_id, uint32_t conf_id, 
                                              float angle_rad, float rate_rad_s, float torque_nm, float gravity_angle_rad, float torque_limit,
                                              bool enabled, bool valid)
{
    if (sample == NULL) return;
    sample->timestamp_us = dt_us;
    sample->feedback_age_s = feedback_s;
    sample->segment_id = seg_id;
    sample->configuration_id = conf_id;

    sample->angle_rad = angle_rad;
    sample->rate_rad_s = rate_rad_s;
    sample->torque_nm = torque_nm;
    sample->gravity_angle_rad = gravity_angle_rad;

    sample->enabled = enabled;
    sample->valid = valid;


    sample->saturated = fabsf(torque_nm) >= 0.98f * torque_limit;
    sample->operating_conditions_valid = enabled && valid;
    sample->torque_calibrated = true;
    sample->torque_time_aligned = valid;
}
#endif
/*------------------------------------云台任务-------------------------------------------*/

/**
 * @brief 云台初始化函数
 * @note 初始化云台相关的传感器、控制器和参数
 */
void gimbal_init(void)
{
    // 绑定外部对象指针
    gimbal.imu_data = &imu_frame;
    gimbal.hi12_imu = &hi12_data;
    gimbal.crsf = &crsf_tbd;
    gimbal.source = &gimbal_decision_source;  
    gimbal.decision = &robot_decision; 

    // 初始化云台电机对象
    gimbal.small_yaw_motor.init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_MIT, 3.1415926f, 30.0f, 10.0f);
    gimbal.small_pitch_motor.init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_MIT, 3.1415926f, 30.0f, 10.0f);
    gimbal.big_pitch_motor.init(&hfdcan1, 0x13, 0x03, Motor_DM_Control_Method_Normal_MIT, 3.1415926f, 30.0f, 10.0f);
    gimbal.big_yaw_motor.init(&hfdcan3, 0x14, 0x04, Motor_DM_Control_Method_Normal_MIT, 3.1415926f, 30.0f, 10.0f);

    // 初始化控制低通滤波器
    gimbal.ffd_filter.small_yaw_omega.init(30.0f, 0.001f);
    gimbal.ffd_filter.small_pitch_omega.init(30.0f, 0.001f);
    gimbal.ffd_filter.chassis_angular.init(30.0f, 0.001f);
    gimbal.ffd_filter.big_yaw_omega.init(20.0f, 0.001f);

    gimbal.pc_filter.yaw_angle.init(50.0f, 0.001f);
    gimbal.pc_filter.yaw_omega.init(50.0f, 0.001f);
    gimbal.pc_filter.yaw_accel.init(50.0f, 0.001f);
    
    gimbal.pc_filter.pitch_angle.init(50.0f, 0.001f);
    gimbal.pc_filter.pitch_omega.init(50.0f, 0.001f);
    gimbal.pc_filter.pitch_accel.init(50.0f, 0.001f);

    gimbal.observate_filter.small_yaw_omega.init(50.0f, 0.001f);
    gimbal.observate_filter.small_pitch_omega.init(50.0f, 0.001f);
    gimbal.observate_filter.big_yaw_omega.init(45.0f, 0.001f);
    gimbal.observate_filter.big_pit_omega.init(45.0f, 0.001f);

    // 大pitch角度目标值低通滤波器(控制)
    // gimbal.big_pit_ang_fil.init(0.82f, 0.001f);
    gimbal.big_pit_ang_fil.init(1.2f, 0.001f);

    // 初始化遥控器PID控制器
    gimbal.rc_small_yaw_pid.angle.init(12.5f, 0.4508f, 0.0f, 0.0f, 2.1f, 10.0f, 0.001f, 0.0f, 0.22f, 0.45f, 0.52f, PID_D_First_ENABLE, PID_D_Filter_ENABLE,PID_Anti_Windup_CLAMP);
    gimbal.rc_small_yaw_pid.speed.init(0.68f, 0.1059f, 0.0f, 0.0f, 0.85f, 3.5f, 0.001f, 0.0101f, 0.25f, 0.42f, 0.45f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.rc_small_pitch_pid.angle.init(12.85f, 0.0f, 0.05f, 0.0f, 0.5f, 10.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.rc_small_pitch_pid.speed.init(0.52f, 0.0f, 0.0f, 0.0f, 0.65f, 10.0f, 0.001f, 0.0f, 0.45f, 0.82f, 0.88f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.rc_big_yaw_pid.angle.init(4.85f, 0.2f, 0.0f, 0.0f, 0.6f, 3.0f, 0.001f, 0.018f, 0.1f, 0.18f, 0.2f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP, 10.0f, 1.0f);
    gimbal.rc_big_yaw_pid.speed.init(0.82f, 0.0f, 0.0f, 0.0f, 0.5f, 2.8f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.rc_big_yaw_fold_pid.angle.init(10.969f, 0.2f, 0.218f, 0.0f, 0.6f, 3.0f, 0.001f, 0.009f, 0.1f, 0.28f, 0.3f, PID_D_First_DISABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.rc_big_yaw_fold_pid.speed.init(0.82f, 0.28f, 0.0f, 0.0f, 0.5f, 2.8f, 0.001f, 0.0f, 0.156f, 0.48f, 0.8f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.rc_big_pitch_pid.angle.init(11.25f, 1.2f, 0.12f, 0.0f, 1.2f, 10.0f, 0.001f, 0.0f, 0.82f, 1.45f, 1.98f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.rc_big_pitch_pid.speed.init(0.65f, 1.65f, 0.0f, 0.0f, 1.2f, 5.0f, 0.001f, 0.0f, 0.58f, 1.52f, 1.8f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    // 初始化云台自瞄PID控制器
    gimbal.pc_small_yaw_pid.angle.init(12.5f, 0.0f, 0.54f, 0.0f, 0.5f, 10.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.pc_small_yaw_pid.speed.init(0.72f, 0.25f, 0.0f, 0.0f, 0.85f, 3.5f, 0.001f, 0.0101f, 0.12f, 0.35f, 0.45f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.pc_small_pitch_pid.angle.init(10.85f, 0.0f, 0.05f, 0.0f, 0.5f, 10.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    // gimbal.pc_small_pitch_pid.speed.init(0.65f, 0.23f, 0.0f, 0.0f, 0.65f, 10.0f, 0.001f, 0.0f, 0.45f, 0.82f, 0.86f, PID_D_First_ENABLE, PID_Anti_Windup_DISABLE);
    gimbal.pc_small_pitch_pid.speed.init(0.35f, 0.58f, 0.0f, 0.0f, 0.65f, 3.5f, 0.001f, 0.0f, 0.45f, 0.82f, 0.88f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.pc_big_yaw_pid.angle.init(4.85f, 0.2f, 0.0f, 0.0f, 0.6f, 3.0f, 0.001f, 0.018f, 0.1f, 0.18f, 0.2f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.pc_big_yaw_pid.speed.init(0.82f, 0.0f, 0.0f, 0.0f, 0.5f, 2.8f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    // gimbal.pc_big_yaw_fold_pid.angle.init(8.85f, 0.0f, 0.0025f, 0.0f, 0.5f, 10.0f, 0.001f, 0.0f, 0.25f, 0.42f, 0.5f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.pc_big_yaw_fold_pid.angle.init(10.969f, 0.2f, 0.218f, 0.0f, 0.6f, 3.0f, 0.001f, 0.009f, 0.1f, 0.28f, 0.3f, PID_D_First_DISABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.pc_big_yaw_fold_pid.speed.init(0.82f, 0.28f, 0.0f, 0.0f, 0.5f, 2.8f, 0.001f, 0.0f, 0.156f, 0.48f, 0.8f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    gimbal.pc_big_pitch_pid.angle.init(11.25f, 1.2f, 0.12f, 0.0f, 1.2f, 10.0f, 0.001f, 0.0f, 0.82f, 1.45f, 1.98f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);
    gimbal.pc_big_pitch_pid.speed.init(0.65f, 1.65f, 0.0f, 0.0f, 1.2f, 4.0f, 0.001f, 0.0f, 0.58f, 1.52f, 1.8f, PID_D_First_ENABLE, PID_D_Filter_ENABLE, PID_Anti_Windup_CLAMP);

    //设置大yaw速度环斜坡限幅器
    gimbal.big_yaw_omega_slope.init(0.008f, 0.008f, Slope_First_REAL);
    gimbal.big_yaw_fold_omega_slope.init(0.008f, 0.008f, Slope_First_REAL);
    
    // 云台轨迹规划器
#if SMALL_GIMBAL_TRACK_PLAN 
    feedforward_tracker_init(&gimbal.small_yaw_ff_tracker, &small_yaw_ff_tracker_config);
    feedforward_tracker_init(&gimbal.small_pitch_ff_tracker, &small_pitch_ff_tracker_config);
#endif

    // 初始化云台系统辨识参数
#if GIMBAL_IDENTIFICATION_ENABLE
    small_yaw_identification_config_init(&gimbal.ident_small_yaw_config);
    gimbal_identification_init(&gimbal.ident_small_yaw, &gimbal.ident_small_yaw_config);

    small_pitch_identification_config_init(&gimbal.ident_small_pitch_config);
    gimbal_identification_init(&gimbal.ident_small_pitch, &gimbal.ident_small_pitch_config);

    big_pitch_identification_config_init(&gimbal.ident_big_pitch_config);
    gimbal_identification_init(&gimbal.ident_big_pitch, &gimbal.ident_big_pitch_config);

    big_yaw_identification_config_init(&gimbal.ident_big_yaw_config);
    gimbal_identification_init(&gimbal.ident_big_yaw, &gimbal.ident_big_yaw_config);
#endif
    // 前馈数据初始化
    gimbal.big_yaw_ff_gain = 1.0f;
    gimbal.ffd_fil_val.chassis_angular = 0.0f;
    gimbal_ff_ref_clear(&gimbal.small_yaw_ff_ref);
    gimbal_ff_ref_clear(&gimbal.small_pitch_ff_ref);
    gimbal.big_pit_gravity_comp = 0.0f;
    feedforward_output_reset(&gimbal.small_yaw_ff_out);
    feedforward_output_reset(&gimbal.pitch_ff_out);
    feedforward_output_reset(&gimbal.big_yaw_ff_out);
    
    // 注册CAN接收回调函数到统一分发层
    can_distribution_register(1, 0x11, small_yaw_motor_rx_client);
    can_distribution_register(1, 0x12, small_pitch_motor_rx_client);
    can_distribution_register(1, 0x13, big_pitch_motor_rx_client);
    can_distribution_register(3, 0x14, big_yaw_motor_rx_client);

    // 注册电机离线检测回调函数到安全守护进程
    SAFE_DAEMON_PROCESS_REGISTER("small_yaw_motor", gimbal.small_yaw_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("small_pitch_motor", gimbal.small_pitch_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("big_pitch_motor", gimbal.big_pitch_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("big_yaw_motor", gimbal.big_yaw_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);

    // 初始化云台模式
    gimbal.big_pitch_ready = false;

    gimbal.last_big_pitch_ready = false;
    gimbal.big_pitch_ready_dwell_cnt = 0u;

    gimbal.big_pitch_moving = false;
    gimbal.big_pitch_moving_dwell_cnt = 0u;

    gimbal.control_ready = false;
    gimbal.now_method = Gimbal_Method_Zero_Force;
    gimbal.last_method = Gimbal_Method_Zero_Force;
    gimbal.now_mode = Gimbal_Auto_Scan;
    gimbal.last_mode = Gimbal_Auto_Scan;

    // 波形发送器(调试用), 初始化后必须使能, 否则 calc() 直接返回 offset 恒定值
    wave_generator_init(&test_wave, WAVE_SINE, 0.35f, 0.3f, 0.0f);
    wave_generator_enable(&test_wave);
}

/**
 * @brief 更新云台模式
 */
void gimbal_update_mode(void)
{
    switch (gimbal.crsf->get_left_toggle())
    {
        case CRSF_SWITCH_TRIG_MID_UP:               // 中拨→上拨过渡
        case CRSF_SWITCH_UP:                        // 左拨动开关上拨
        {
            gimbal.now_method = Gimbal_Method_Auto;
            break;
        }

        case CRSF_SWITCH_TRIG_UP_MID:               // 上拨→中拨过渡
        case CRSF_SWITCH_TRIG_DOWN_MID:             // 下拨→中拨过渡
        case CRSF_SWITCH_MID:                       // 左拨动开关中拨
        {
            gimbal.now_method = Gimbal_Method_Manual;
            break;
        }

        case CRSF_SWITCH_TRIG_MID_DOWN:             // 中拨→下拨过渡
        case CRSF_SWITCH_DOWN:                      // 左拨动开关下拨
        {
            gimbal.now_method = Gimbal_Method_Zero_Force;
            break;
        }

        default:
        {
            gimbal.now_method = Gimbal_Method_Zero_Force;
            break;
        }
    }

    if(gimbal.now_method == Gimbal_Method_Manual)
    {
        if(gimbal.crsf->get_left_switch() == CRSF_SWITCH_FREE)
        {
            gimbal.target_val.big_pitch_status = Gimbal_Big_Pitch_Up;
        }

        else
        {
            gimbal.target_val.big_pitch_status = Gimbal_Big_Pitch_Down;
        }
    }

    else if (gimbal.now_method == Gimbal_Method_Auto)
    {
        // 自动模式: 大pitch目标跟随PC导航下发的云台折叠状态, PC掉线时保持当前目标
        if (gimbal.decision->pc_to_mcu_nav.get_status() == PC_Connection_Status_Enable)
        {
            gimbal.target_val.big_pitch_status = (gimbal.decision->pc_to_mcu_nav.get_nav_fold_state() == PC_Gimbal_Unfolded)
                                                     ? Gimbal_Big_Pitch_Up
                                                     : Gimbal_Big_Pitch_Down;

            if(gimbal.decision->pc_to_mcu_nav.get_chassis_control_method() == Chassis_Control_Method_Follow)
            {
                gimbal.now_mode = Gimbal_Auto_Scan;
            }
            else
            {
                gimbal.now_mode = Gimbal_Auto_Follow;
            }
        }
    }
}

/**
 * @brief 更新云台测量值
 */
void gimbal_update_measure(void)
{
    // 角速度更新

    //旋转矩阵消除z轴偏置导致的角速度分量偏转
    gimbal.now_val.small_yaw_omega = (gimbal.hi12_imu->gyr_z() * BASIC_MATH_DEG_TO_RAD) * arm_cos_f32(gimbal.hi12_imu->roll() * BASIC_MATH_DEG_TO_RAD) - 
                                     (gimbal.hi12_imu->gyr_x() *  BASIC_MATH_DEG_TO_RAD) * arm_sin_f32(gimbal.hi12_imu->roll() * BASIC_MATH_DEG_TO_RAD);

    gimbal.now_val.small_pitch_omega = gimbal.hi12_imu->gyr_y() * BASIC_MATH_DEG_TO_RAD;        //  pitch电机角速度来自于IMU陀螺仪

    gimbal.now_val.big_yaw_omega = gimbal.imu_data->gyro[2];
    gimbal.now_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_omega;
    gimbal.now_val.big_pitch_omega = gimbal.big_pitch_motor.get_now_omega();

    // 角度更新
    gimbal.now_val.gimbal_yaw_angle = gimbal.hi12_imu->yaw() * BASIC_MATH_DEG_TO_RAD;
    gimbal.now_val.small_yaw_angle = gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE;
    gimbal.now_val.small_pitch_angle = gimbal.hi12_imu->roll() * BASIC_MATH_DEG_TO_RAD;
    gimbal.now_val.big_yaw_angle = gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE;
    gimbal.now_val.big_yaw_fold_angle = -gimbal.now_val.gimbal_yaw_angle;
    // gimbal.now_val.big_yaw_angle = gimbal.big_yaw_motor.get_total_angle();
    gimbal.now_val.big_pitch_angle = gimbal.big_pitch_motor.get_total_angle();    

    // 编码器到imu角度限制更新
    gimbal.small_pitch_imu_limit_angle = gimbal.hi12_imu->roll() * BASIC_MATH_DEG_TO_RAD - (gimbal.small_pitch_motor.get_total_angle() - SMALL_PITCH_MOTOR_MID_ANGLE);

    // pitch电机角度是否到位判断: 带滞回和连续保持去抖。
    {
        const float big_pitch_angle_error = basic_math_abs(BIG_PITCH_MOTOR_TAG_ANGLE - gimbal.now_val.big_pitch_angle);

        if (gimbal.big_pitch_ready)
        {
            if (big_pitch_angle_error > BIG_PITCH_READY_EXIT_ANGLE)
            {
                gimbal.big_pitch_ready = false;
                gimbal.big_pitch_ready_dwell_cnt = 0u;
            }
        }
        else if (big_pitch_angle_error <= BIG_PITCH_MOTOR_FIL_DIF_ANGLE)
        {
            if (gimbal.big_pitch_ready_dwell_cnt < BIG_PITCH_READY_DWELL_CYCLES)
            {
                gimbal.big_pitch_ready_dwell_cnt++;
            }
            else
            {
                gimbal.big_pitch_ready = true;
            }
        }
        else
        {
            gimbal.big_pitch_ready_dwell_cnt = 0u;
        }
    }

    // 大pitch运动状态判定(带滞回): 动作期间大yaw保持动作开始前锁存的世界系航向
    {
        const float big_pitch_follow_error = basic_math_abs(gimbal.target_val.big_pitch_angle - gimbal.now_val.big_pitch_angle);
        const float big_pitch_omega_abs = basic_math_abs(gimbal.now_val.big_pitch_omega);

        if (gimbal.big_pitch_moving)
        {
            // 只按角速度退出, 避免大pitch存在稳态角度误差时永远停留在"运动中"
            if (big_pitch_omega_abs < BIG_PITCH_MOVING_EXIT_OMEGA)
            {
                if (gimbal.big_pitch_moving_dwell_cnt < BIG_PITCH_MOVING_DWELL_CYCLES)
                {
                    gimbal.big_pitch_moving_dwell_cnt++;
                }
                else
                {
                    gimbal.big_pitch_moving = false;
                }
            }
            else
            {
                gimbal.big_pitch_moving_dwell_cnt = 0u;
            }
        }
        else if ((big_pitch_follow_error > BIG_PITCH_MOVING_ANGLE) || (big_pitch_omega_abs > BIG_PITCH_MOVING_OMEGA))
        {
            gimbal.big_pitch_moving = true;
            gimbal.big_pitch_moving_dwell_cnt = 0u;
            gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
        }
    }

    if(gimbal.now_val.big_pitch_angle - BIG_PITCH_START_ANGLE >= 0.0f)
    {
        gimbal.now_val.big_pitch_status = Gimbal_Big_Pitch_Down;
    }

    else if(basic_math_abs(gimbal.now_val.big_pitch_angle - BIG_PITCH_MOTOR_TAG_ANGLE) <= BIG_PITCH_MOTOR_FIL_DIF_ANGLE)
    {
        gimbal.now_val.big_pitch_status = Gimbal_Big_Pitch_Up;
    }

    else
    {
        gimbal.now_val.big_pitch_status = Gimbal_Big_Pitch_Progress;
    }

}

/**
 * @brief 更新云台观测值(低通滤波等状态观测量)
 */
void gimbal_update_observate(void)
{
    gimbal.observate_filter.small_yaw_omega.set_now_input(gimbal.now_val.small_yaw_omega);
    gimbal.observate_filter.small_pitch_omega.set_now_input(gimbal.now_val.small_pitch_omega);
    gimbal.observate_filter.big_yaw_omega.set_now_input(gimbal.now_val.big_yaw_omega);
    gimbal.observate_filter.big_pit_omega.set_now_input(gimbal.now_val.big_pitch_omega);

    gimbal.observate_filter.small_yaw_omega.low_calculate_callback();
    gimbal.observate_filter.small_pitch_omega.low_calculate_callback();
    gimbal.observate_filter.big_yaw_omega.low_calculate_callback();
    gimbal.observate_filter.big_pit_omega.low_calculate_callback();


    gimbal.now_fil_val.small_yaw_omega = gimbal.observate_filter.small_yaw_omega.get_out();
    gimbal.now_fil_val.small_pitch_omega = gimbal.observate_filter.small_pitch_omega.get_out();
    gimbal.now_fil_val.big_yaw_omega = gimbal.observate_filter.big_yaw_omega.get_out();
    gimbal.now_fil_val.big_yaw_fold_omega = gimbal.now_fil_val.big_yaw_omega;
    gimbal.now_fil_val.big_pitch_omega = gimbal.observate_filter.big_pit_omega.get_out();

    // 底盘角速度，只对前馈使用, 30 Hz 低通(原始值来自板间通讯, 零阶保持)
    gimbal.ffd_filter.chassis_angular.set_now_input(gimbal.decision->can_board_communication.get_chassis_vw());
    gimbal.ffd_filter.chassis_angular.low_calculate_callback();
    gimbal.ffd_fil_val.chassis_angular = gimbal.ffd_filter.chassis_angular.get_out();

    // 对自瞄目标值进行低通滤波, 避免目标值跳变导致的控制器输出阶跃
    gimbal.input_val.yaw_angle = gimbal.decision->pc_to_mcu_aim.get_yaw_angle();
    gimbal.input_val.yaw_omega = gimbal.decision->pc_to_mcu_aim.get_ff_yaw_w();
    gimbal.input_val.yaw_accel = gimbal.decision->pc_to_mcu_aim.get_ff_yaw_a();

    gimbal.input_val.pitch_angle = gimbal.decision->pc_to_mcu_aim.get_pitch_angle();
    gimbal.input_val.pitch_omega = gimbal.decision->pc_to_mcu_aim.get_ff_pitch_w();
    gimbal.input_val.pitch_accel = gimbal.decision->pc_to_mcu_aim.get_ff_pitch_a();

    gimbal.pc_filter.yaw_angle.set_now_input(gimbal.input_val.yaw_angle);
    gimbal.pc_filter.yaw_omega.set_now_input(gimbal.input_val.yaw_omega);
    gimbal.pc_filter.yaw_accel.set_now_input(gimbal.input_val.yaw_accel);

    gimbal.pc_filter.pitch_angle.set_now_input(gimbal.input_val.pitch_angle);
    gimbal.pc_filter.pitch_omega.set_now_input(gimbal.input_val.pitch_omega);
    gimbal.pc_filter.pitch_accel.set_now_input(gimbal.input_val.pitch_accel);

    gimbal.pc_filter.yaw_angle.low_calculate_callback();
    gimbal.pc_filter.yaw_omega.low_calculate_callback();
    gimbal.pc_filter.yaw_accel.low_calculate_callback();

    gimbal.pc_filter.pitch_angle.low_calculate_callback();
    gimbal.pc_filter.pitch_omega.low_calculate_callback();
    gimbal.pc_filter.pitch_accel.low_calculate_callback();


    gimbal.input_fil_val.yaw_angle = gimbal.pc_filter.yaw_angle.get_out();
    gimbal.input_fil_val.yaw_omega = gimbal.pc_filter.yaw_omega.get_out();
    gimbal.input_fil_val.yaw_accel = gimbal.pc_filter.yaw_accel.get_out();

    gimbal.input_fil_val.pitch_angle = gimbal.pc_filter.pitch_angle.get_out();
    gimbal.input_fil_val.pitch_omega = gimbal.pc_filter.pitch_omega.get_out();
    gimbal.input_fil_val.pitch_accel = gimbal.pc_filter.pitch_accel.get_out();
}

/**
 * @brief 切换模式时，清除控制器和目标值的状态，防止数据冲击和跳变
 */ 
static void gimbal_switch_clear_condition(void)
{
    gimbal.target_val.gimbal_yaw_angle = gimbal.now_val.gimbal_yaw_angle;
    gimbal.target_val.small_yaw_angle = gimbal.now_val.small_yaw_angle;
    gimbal.target_val.small_pitch_angle = gimbal.now_val.small_pitch_angle;
    gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
    gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
    gimbal.target_val.big_pitch_angle = gimbal.now_val.big_pitch_angle;

    gimbal.target_val.small_yaw_omega = gimbal.now_val.small_yaw_omega;
    gimbal.target_val.small_pitch_omega = gimbal.now_val.small_pitch_omega;
    gimbal.target_val.big_yaw_omega = gimbal.now_val.big_yaw_omega;
    gimbal.target_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_fold_omega;
    gimbal.target_val.big_pitch_omega = gimbal.now_val.big_pitch_omega;
    gimbal_ff_ref_clear(&gimbal.small_yaw_ff_ref);
    gimbal_ff_ref_clear(&gimbal.small_pitch_ff_ref);

    gimbal.rc_small_yaw_pid.angle.pid_clear();
    gimbal.rc_small_yaw_pid.speed.pid_clear();

    gimbal.rc_small_pitch_pid.angle.pid_clear();
    gimbal.rc_small_pitch_pid.speed.pid_clear();

    gimbal.rc_big_yaw_pid.angle.pid_clear();
    gimbal.rc_big_yaw_pid.speed.pid_clear();
    
    gimbal.rc_big_yaw_fold_pid.angle.pid_clear();
    gimbal.rc_big_yaw_fold_pid.speed.pid_clear();

    gimbal.rc_big_pitch_pid.angle.pid_clear();
    gimbal.rc_big_pitch_pid.speed.pid_clear();

    gimbal.pc_small_yaw_pid.angle.pid_clear();
    gimbal.pc_small_yaw_pid.speed.pid_clear();

    gimbal.pc_small_pitch_pid.angle.pid_clear();
    gimbal.pc_small_pitch_pid.speed.pid_clear();

    gimbal.pc_big_yaw_pid.angle.pid_clear();
    gimbal.pc_big_yaw_pid.speed.pid_clear();

    gimbal.pc_big_yaw_fold_pid.angle.pid_clear();
    gimbal.pc_big_yaw_fold_pid.speed.pid_clear();

    gimbal.pc_big_pitch_pid.angle.pid_clear();
    gimbal.pc_big_pitch_pid.speed.pid_clear();

    // 模式切换: 前馈从 0 重新渐变, 避免力矩台阶
    gimbal.big_yaw_ff_gain = 0.0f;
    feedforward_output_reset(&gimbal.big_yaw_ff_out);
    gimbal.ffd_filter.big_yaw_omega.reset(0.0f);

    gimbal_small_yaw_ff_reset();
    gimbal_small_pitch_ff_reset();
}

/**
 * @brief 大pitch展开/折叠状态切换时的清零条件
 * @note 航向目标按指令角在两种表示间转移(big_yaw_fold_angle = -gimbal_yaw_angle), 所有模式一致,
 *       不再以当前反馈重锚: 展开/折叠动作本身会让yaw产生零点几度的偏转, 以反馈重锚会把
 *       这部分偏转永久锁进新目标; 快速转向时滞后可达0.2~0.4rad, 会整段被锁死。
 *       自动模式下展开态航向随后由上位机目标(input_fil_val.yaw_angle)覆盖,
 *       折叠态目标则以本次转移值为起点继续累加。
 */
static void gimbal_big_pitch_switch_clear(void)
{
    if (gimbal.last_big_pitch_ready)
    {
        // 展开→折叠: 折叠态航向目标 = -展开态指令航向
        gimbal.target_val.big_yaw_fold_angle = basic_math_loop_constrain(-gimbal.target_val.gimbal_yaw_angle, -PI, PI);
    }
    else
    {
        // 折叠→展开: 展开态航向目标 = -折叠态指令航向
        gimbal.target_val.gimbal_yaw_angle = basic_math_loop_constrain(-gimbal.target_val.big_yaw_fold_angle, -PI, PI);
    }

    gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
    gimbal.target_val.big_yaw_omega = gimbal.now_val.big_yaw_omega;
    gimbal_ff_ref_clear(&gimbal.small_yaw_ff_ref);

    gimbal.rc_big_yaw_pid.angle.pid_clear();
    gimbal.rc_big_yaw_pid.speed.pid_clear();
    
    gimbal.rc_big_yaw_fold_pid.angle.pid_clear();
    gimbal.rc_big_yaw_fold_pid.speed.pid_clear();

    gimbal.pc_big_yaw_pid.angle.pid_clear();
    gimbal.pc_big_yaw_pid.speed.pid_clear();

    gimbal.pc_big_yaw_fold_pid.angle.pid_clear();
    gimbal.pc_big_yaw_fold_pid.speed.pid_clear();

    // 展开/折叠切换后前馈重新渐变
    gimbal.big_yaw_ff_gain = 0.0f;   
    feedforward_output_reset(&gimbal.big_yaw_ff_out);
    gimbal.ffd_filter.big_yaw_omega.reset(0.0f);

    gimbal_small_yaw_ff_reset();
    gimbal_small_pitch_ff_reset();
    gimbal_ff_ref_clear(&gimbal.small_pitch_ff_ref);
    
}

/**
 * @brief 云台控制决策函数
 */
void gimbal_control_decision(void)
{
    gimbal_ff_ref_clear(&gimbal.small_yaw_ff_ref);
    gimbal_ff_ref_clear(&gimbal.small_pitch_ff_ref);

    if(gimbal.now_method == Gimbal_Method_Zero_Force)   // 零力矩模式(目标值等于当前值)
    {
        gimbal_switch_clear_condition();
    }

    else if (gimbal.now_method == Gimbal_Method_Manual)
    {
        if(gimbal.last_method != Gimbal_Method_Manual)
        {
            gimbal_switch_clear_condition();
        }

        else
        {
            if (gimbal.big_pitch_ready)
            {
                // 动作已开始(大pitch目标已切换)时不再重锚折叠态航向, 保留动作开始时的锁存值
                if (gimbal.big_pitch_moving == false)
                {
                    gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
                    gimbal.target_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_fold_omega;
                }

                if(gimbal.last_big_pitch_ready == false)
                {
                    gimbal_big_pitch_switch_clear();
                }

                float yaw_angle_increment = basic_math_dead_constrain(gimbal.crsf->get_left_y(), -1.0f, 1.0f, 0.065f) * SMALL_YAW_ANGLE_INCREMENT_RATION;
                // float pitch_angle_increment = basic_math_dead_constrain(gimbal.crsf->get_left_x(), -1.0f, 1.0f, 0.065f) * SMALL_PITCH_ANGLE_INCREMENT_RATION;
                float pitch_control_angle = basic_math_dead_constrain(gimbal.crsf->get_left_x() * SMALL_PITCH_MAX_OFFSET, SMALL_PITCH_MIN_OFFSET, SMALL_PITCH_MAX_OFFSET, 0.01f);

                // 控制周期1ms: 角度增量×1000即为遥控指令角速度, 前馈需与目标角速度1:1对应(0.0025*1000=2.5rad/s)
                gimbal.ffd_filter.big_yaw_omega.set_now_input(yaw_angle_increment * 580.0f);
                gimbal.ffd_filter.big_yaw_omega.low_calculate_callback();
                gimbal.ffd_fil_val.big_yaw_omega = basic_math_constrain(gimbal.ffd_filter.big_yaw_omega.get_out(), -2.5f, 2.5f);

                gimbal.target_val.gimbal_yaw_angle = basic_math_loop_constrain(gimbal.target_val.gimbal_yaw_angle + yaw_angle_increment, -PI, PI);

                // 小yaw
                {
                    float delta = basic_math_loop_constrain(gimbal.target_val.gimbal_yaw_angle - gimbal.now_val.gimbal_yaw_angle, -PI, PI);
                    gimbal.target_val.small_yaw_angle = basic_math_constrain(gimbal.now_val.small_yaw_angle + delta, SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET);
                }

                // 小yaw前馈参考: 摇杆期望头部世界系角速度(增量/控制周期), 不使用角度环反馈输出
                gimbal.small_yaw_ff_ref.ref_omega = yaw_angle_increment * 750;
                gimbal.small_yaw_ff_ref.ref_valid = gimbal_small_axis_tracking_valid(gimbal.target_val.small_yaw_angle,
                                                     SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET,
                                                     GIMBAL_SMALL_YAW_FF_LIMIT_MARGIN_RAD);

                // 小pitch
                {
                    // gimbal.target_val.small_pitch_angle = basic_math_constrain(gimbal.target_val.small_pitch_angle + pitch_angle_increment, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET);
                    if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
                    {
                        gimbal.target_val.small_pitch_angle = basic_math_constrain(pitch_control_angle, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET);
                    }
                }

                // 大yaw
                {
                    float small_yaw_offset = gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE;
                    if(small_yaw_offset <= SMALL_YAW_MIN_OFFSET * 1.1f || small_yaw_offset >= SMALL_YAW_MAX_OFFSET * 1.1f)
                    {
                        // 大小yaw相对角异常
                        gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
                    }

                    else
                    {
                        gimbal.target_val.big_yaw_angle = 0.0f;
                    }
                }
            }

            else
            {
                // gimbal.target_val.gimbal_yaw_angle = gimbal.now_val.gimbal_yaw_angle;
                gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
                gimbal.target_val.big_yaw_omega = gimbal.now_val.big_yaw_omega;

                if(gimbal.last_big_pitch_ready == true)
                {
                    gimbal_big_pitch_switch_clear();
                }

                // 折叠/展开运动期间不改写 big_yaw_fold_angle: 目标已在动作开始时锁存,。
                else if (gimbal.big_pitch_moving == false)
                {
                    float big_yaw_angle_increment = basic_math_dead_constrain(gimbal.crsf->get_left_y(), -1.0f, 1.0f, 0.065f) * BIG_YAW_ANGLE_INCREMENT_RATION;
                    // 遥控器控制大yaw角度: 相对当前角累加增量, 并回卷到[-PI, PI], 避免目标在±PI处跳变
                    gimbal.target_val.big_yaw_fold_angle = basic_math_loop_constrain(gimbal.target_val.big_yaw_fold_angle - gimbal.now_val.big_yaw_fold_angle - big_yaw_angle_increment, -PI, PI) + gimbal.now_val.big_yaw_fold_angle;
                }

                gimbal.target_val.small_yaw_angle = 0.0f;
                gimbal.target_val.small_pitch_angle = 0.0f;
            }

            if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down)
            {
                gimbal.target_val.small_yaw_angle = 0.0f;
                gimbal.target_val.small_pitch_angle = gimbal_limit_target_step(gimbal.target_val.small_pitch_angle, 0.0f, GIMBAL_SMALL_PITCH_RETURN_STEP_RAD);
            }

            // 大pitch
            if ((gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down) && (basic_math_abs(gimbal.now_val.small_yaw_angle) < SMALL_YAW_DOWN_MAX_ANGLE) && (basic_math_abs(gimbal.now_val.small_pitch_angle) < 0.085f))
            {
                gimbal.target_val.big_pitch_angle = BIG_PITCH_START_ANGLE;
            }
            else if (gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
            {
                gimbal.target_val.big_pitch_angle = BIG_PITCH_MOTOR_TAG_ANGLE;
            }
        }
    }

    else if (gimbal.now_method == Gimbal_Method_Auto)
    {
        if(gimbal.last_method != Gimbal_Method_Auto)
        {
            gimbal_switch_clear_condition();
        }

        else 
        {
            // 自瞄未识别到目标，进行索敌扫频
            if(gimbal.now_mode == Gimbal_Auto_Scan)
            {
                gimbal.target_val.gimbal_yaw_angle = gimbal.now_val.gimbal_yaw_angle;

                if(gimbal.last_mode != Gimbal_Auto_Scan)
                {
                    gimbal_switch_clear_condition();
                }   

                else
                {
                    if(gimbal.big_pitch_ready)
                    {
                        // 展开态大yaw只使用扫描速度; 折叠态目标由折叠分支独立维护
                        // 小yaw
                        if(gimbal.small_yaw_towards_flag == false)
                        {
                            gimbal.target_val.small_yaw_angle += small_yaw_c_angle;

                            if (gimbal.target_val.small_yaw_angle >= (SMALL_YAW_MAX_OFFSET - 0.03f))
                            {
                                gimbal.small_yaw_towards_flag = true;
                            }
                        }

                        else
                        {
                            gimbal.target_val.small_yaw_angle -= small_yaw_c_angle;

                            if (gimbal.target_val.small_yaw_angle <= (SMALL_YAW_MIN_OFFSET + 0.03f))
                            {
                                gimbal.small_yaw_towards_flag = false;
                            }
                        }
                        // gimbal.target_val.small_yaw_angle = basic_math_constrain(gimbal.target_val.small_yaw_angle, SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET);
                        gimbal.target_val.small_yaw_angle = 0.0f;

                        // 小pitch
                        if(gimbal.small_pit_towards_flag == false)
                        {
                            gimbal.target_val.small_pitch_angle += small_pitch_c_angle;

                            if (gimbal.target_val.small_pitch_angle >= (gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET - 0.06f))
                            {
                                gimbal.small_pit_towards_flag = true;
                            }
                        }

                        else
                        {
                            gimbal.target_val.small_pitch_angle -= small_pitch_c_angle;

                            if (gimbal.target_val.small_pitch_angle <= (gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET + 0.06f))
                            {
                                gimbal.small_pit_towards_flag = false;
                            }
                        }
                        // gimbal.target_val.small_pitch_angle = basic_math_constrain(gimbal.target_val.small_pitch_angle, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET);
                        gimbal.target_val.small_pitch_angle = 0.0f;

                        // 大yaw
                        // gimbal.target_val.big_yaw_omega = BIG_YAW_SCAN_OMEGA;
                        gimbal.target_val.big_yaw_omega = 0.0f;
                    }

                    else
                    {
                        gimbal.target_val.gimbal_yaw_angle = gimbal.now_val.gimbal_yaw_angle;
                        gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
                        gimbal.target_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_fold_omega;

                        if(gimbal.last_big_pitch_ready == true)
                        {
                            gimbal_big_pitch_switch_clear();
                        }

                        // 折叠/展开运动期间不改写 big_yaw_fold_angle, 保持动作开始时锁存的航向目标
                        else if (gimbal.big_pitch_moving == false)
                        {
                            // 为大yaw提供一个转动控制接口
                           gimbal.target_val.big_yaw_fold_omega = gimbal.decision->pc_to_mcu_nav.get_target_big_yaw();
                        }

                        // 小yaw、小pitch保持当前位置
                        gimbal.target_val.small_yaw_angle = 0.0f;
                        gimbal.target_val.small_pitch_angle = 0.0f;
                    }

                    // 小yaw、小pitch折叠
                    if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down)
                    {
                        gimbal.target_val.small_yaw_angle = 0.0f;
                        gimbal.target_val.small_pitch_angle = gimbal_limit_target_step(gimbal.target_val.small_pitch_angle, 0.0f, GIMBAL_SMALL_PITCH_RETURN_STEP_RAD);
                    }

                    // 大pitch
                    if ((gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down) && (basic_math_abs(gimbal.now_val.small_yaw_angle) < SMALL_YAW_DOWN_MAX_ANGLE) && (basic_math_abs(gimbal.now_val.small_pitch_angle) < 0.045f))
                    {
                        gimbal.target_val.big_pitch_angle = BIG_PITCH_START_ANGLE;
                    }
                    else if (gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
                    {
                        gimbal.target_val.big_pitch_angle = BIG_PITCH_MOTOR_TAG_ANGLE;
                    }
                }
            }

            else if (gimbal.now_mode == Gimbal_Auto_Follow)
            {
                if(gimbal.last_mode != Gimbal_Auto_Follow)
                {
                    gimbal_switch_clear_condition();
                }

                else
                {
                    if(gimbal.big_pitch_ready)
                    {
                        // 动作已开始(大pitch目标已切换)时不再重锚折叠态航向, 保留动作开始时的锁存值
                        if (gimbal.big_pitch_moving == false)
                        {
                            gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
                            gimbal.target_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_fold_omega;
                        }

                        // 展开态只维护 target_val.big_yaw_angle; 折叠态目标由折叠分支独立维护
                        if(gimbal.last_big_pitch_ready == false)
                        {
                            gimbal_big_pitch_switch_clear();
                        }

                        // 小yaw、小pitch跟随目标
                        gimbal.target_val.gimbal_yaw_angle = basic_math_loop_constrain(gimbal.input_fil_val.yaw_angle, -PI, PI);
                        
                        if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
                        {
                            gimbal.target_val.small_pitch_angle = basic_math_constrain(gimbal.input_fil_val.pitch_angle, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET);
                        }

                        float delta = basic_math_loop_constrain(gimbal.target_val.gimbal_yaw_angle - gimbal.now_val.gimbal_yaw_angle, -PI, PI);
                        gimbal.target_val.small_yaw_angle = basic_math_constrain(gimbal.now_val.small_yaw_angle + delta, SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET);

                        // 小yaw前馈参考: 上位机直接给定的期望头部世界系角速度和加速度
                        gimbal_ff_ref_update(&gimbal.small_yaw_ff_ref,
                                             gimbal.input_fil_val.yaw_omega, gimbal.input_fil_val.yaw_accel,
                                             GIMBAL_SMALL_YAW_FF_REF_LIMIT, GIMBAL_SMALL_YAW_FF_REF_ACCEL_LIMIT,
                                             gimbal_pc_aim_data_valid() &&
                                             gimbal_small_axis_tracking_valid(gimbal.target_val.small_yaw_angle,
                                                                              SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET,
                                                                              GIMBAL_SMALL_YAW_FF_LIMIT_MARGIN_RAD));

                        // 小pitch前馈参考: 上位机直接给定的期望小pitch角速度和加速度
                        gimbal_ff_ref_update(&gimbal.small_pitch_ff_ref,
                                             gimbal.input_fil_val.pitch_omega, gimbal.input_fil_val.pitch_accel,
                                             GIMBAL_SMALL_PITCH_FF_REF_LIMIT, GIMBAL_SMALL_PITCH_FF_REF_ACCEL_LIMIT,
                                             gimbal_pc_aim_data_valid() &&
                                             (gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up) &&
                                             gimbal_small_axis_tracking_valid(gimbal.target_val.small_pitch_angle,
                                                                              gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET,
                                                                              gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET,
                                                                              GIMBAL_SMALL_PITCH_FF_LIMIT_MARGIN_RAD));

                        // 大yaw
                        {
                            float small_yaw_offset = gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE;
                            if(small_yaw_offset <= SMALL_YAW_MIN_OFFSET * 1.1f || small_yaw_offset >= SMALL_YAW_MAX_OFFSET * 1.1f)
                            {
                                // 大小yaw相对角异常
                                gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
                            }

                            else
                            {
                                float n = basic_math_abs(gimbal.now_val.big_yaw_angle) / SMALL_YAW_MAX_OFFSET;
                                gimbal.big_yaw_rho = basic_math_constrain(0.25f + 0.75f * n * n * n, 0.0f, 1.0f);

                                gimbal.target_val.big_yaw_angle = (1.0f - gimbal.big_yaw_rho) * gimbal.now_val.big_yaw_angle;
                            }
                        }
                    }

                    else
                    {
                        // gimbal.target_val.gimbal_yaw_angle = gimbal.now_val.gimbal_yaw_angle;
                        gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
                        gimbal.target_val.big_yaw_omega = gimbal.now_val.big_yaw_omega;

                        if(gimbal.last_big_pitch_ready == true)
                        {
                            gimbal_big_pitch_switch_clear();
                        }

                        // 折叠/展开运动期间不改写 big_yaw_fold_angle, 保持动作开始时锁存的航向目标
                        else if (gimbal.big_pitch_moving == false)
                        {
                            float big_yaw_angle_increment = basic_math_loop_constrain(gimbal.input_fil_val.yaw_angle - gimbal.now_val.gimbal_yaw_angle, -PI, PI);
                            // 遥控器控制大yaw角度: 相对当前角累加增量, 并回卷到[-PI, PI], 避免目标在±PI处跳变
                            gimbal.target_val.big_yaw_fold_angle = basic_math_loop_constrain(gimbal.target_val.big_yaw_fold_angle - gimbal.now_val.big_yaw_fold_angle - big_yaw_angle_increment, -PI, PI) + gimbal.now_val.big_yaw_fold_angle;
                        }

                        gimbal.target_val.small_yaw_angle = 0.0f;
                        gimbal.target_val.small_pitch_angle = 0.0f;
                    }

                    if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down)
                    {
                        gimbal.target_val.small_yaw_angle = 0.0f;
                        gimbal.target_val.small_pitch_angle = gimbal_limit_target_step(gimbal.target_val.small_pitch_angle, 0.0f, GIMBAL_SMALL_PITCH_RETURN_STEP_RAD);
                    }

                    // 大pitch
                    if ((gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down) && (basic_math_abs(gimbal.now_val.small_yaw_angle) < SMALL_YAW_DOWN_MAX_ANGLE) && (basic_math_abs(gimbal.now_val.small_pitch_angle) < 0.045f))
                    {
                        gimbal.target_val.big_pitch_angle = BIG_PITCH_START_ANGLE;
                    }
                    else if (gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
                    {
                        gimbal.target_val.big_pitch_angle = BIG_PITCH_MOTOR_TAG_ANGLE;
                    }
                }
            }

            // 自瞄未启动(无控制数据发送)，保持当前角度
            else
            {
                gimbal.target_val.small_yaw_angle = gimbal.now_val.small_yaw_angle;
                gimbal.target_val.small_pitch_angle = gimbal.now_val.small_pitch_angle;
                gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;

                // 折叠/展开运动中保持动作开始时锁存的世界系航向, 不跟随反馈
                if (gimbal.big_pitch_moving == false)
                {
                    gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
                }

                gimbal.target_val.big_pitch_angle = gimbal.now_val.big_pitch_angle;
                gimbal.target_val.big_yaw_omega = 0.0f;
                gimbal.target_val.big_yaw_fold_omega = 0.0f;
            }
        }
    }

    gimbal.big_pit_ang_fil.set_now_input(gimbal.target_val.big_pitch_angle);
    gimbal.big_pit_ang_fil.low_calculate_callback();
}

/**
 * @brief 更新云台决策源数据
 */
void gimbal_robot_decision_source_update(void)
{
    gimbal.source->small_yaw_angle = gimbal.small_yaw_motor.get_now_angle();
    gimbal.source->big_yaw_angle = gimbal.big_yaw_motor.get_now_angle();
    gimbal.source->vision_gyr_z = gimbal.now_val.small_yaw_omega;
    gimbal.source->big_pitch_state = gimbal.now_val.big_pitch_status;
}

/**
 * @brief 计算云台电机的控制量
 */
void gimbal_motor_calculate(void)
{
    static uint32_t last_update_us = 0u;
    const uint32_t now_us = (uint32_t)bsp_dwt_get_timeline_us();
    const float dt_s = (last_update_us == 0u) ? 0.0f : (float)(uint32_t)(now_us - last_update_us) * 0.000001f;
    last_update_us = now_us;

    // 大yaw摩擦前馈增益渐变，上电/切模式/展开折叠后由 0 升到 1, 避免力矩台阶
    if (gimbal.now_method == Gimbal_Method_Zero_Force)
    {
        gimbal.big_yaw_ff_gain = 0.0f;
        feedforward_output_reset(&gimbal.big_yaw_ff_out);
    }
    else
    {
        const float step = (dt_s > 0.0f) ? (dt_s / (0.001f * (float)BIG_YAW_FF_RAMP_MS)) : 0.0f;
        gimbal.big_yaw_ff_gain = basic_math_constrain(gimbal.big_yaw_ff_gain + step, 0.0f, 1.0f);
    }

    if (gimbal.big_pitch_ready != gimbal.last_big_pitch_ready)
    {
        // 重锚大yaw目标到当前反馈
        gimbal.target_val.big_yaw_angle = gimbal.now_val.big_yaw_angle;
        gimbal.target_val.big_yaw_omega = gimbal.now_val.big_yaw_omega;

        // 仅在进入展开态时重锚折叠态目标; 进入折叠动作时保留动作开始时锁存的航向目标
        if (gimbal.big_pitch_ready)
        {
            gimbal.target_val.big_yaw_fold_angle = gimbal.now_val.big_yaw_fold_angle;
            gimbal.target_val.big_yaw_fold_omega = gimbal.now_val.big_yaw_fold_omega;
        }

        gimbal.rc_big_yaw_pid.angle.pid_clear();
        gimbal.rc_big_yaw_pid.speed.pid_clear();
        gimbal.pc_big_yaw_pid.angle.pid_clear();
        gimbal.pc_big_yaw_pid.speed.pid_clear();
        
        gimbal.rc_big_yaw_fold_pid.angle.pid_clear();
        gimbal.rc_big_yaw_fold_pid.speed.pid_clear();
        gimbal.pc_big_yaw_fold_pid.angle.pid_clear();
        gimbal.pc_big_yaw_fold_pid.speed.pid_clear();
    }

    if(gimbal.now_method == Gimbal_Method_Zero_Force)
    {
        gimbal.small_yaw_motor.set_control_torque(0.0f);
        gimbal.small_pitch_motor.set_control_torque(0.0f);
        gimbal.big_yaw_motor.set_control_torque(0.0f);
        gimbal.big_pitch_motor.set_control_torque(0.0f);
    }

    else if (gimbal.now_method == Gimbal_Method_Manual)
    {
        // 小yaw
        gimbal.rc_small_yaw_pid.angle.set_target(gimbal.target_val.small_yaw_angle);
        gimbal.rc_small_yaw_pid.angle.set_now(gimbal.now_val.small_yaw_angle);
        gimbal.rc_small_yaw_pid.angle.pid_calculate_callback();

        if(gimbal.big_pitch_ready)
        {
            gimbal.target_val.small_yaw_omega = gimbal.rc_small_yaw_pid.angle.get_out();
        }
        else 
        {
            gimbal.target_val.small_yaw_omega = gimbal.rc_small_yaw_pid.angle.get_out() + gimbal.now_val.small_yaw_omega;
        }

        if (gimbal_small_yaw_ff_enable())
        {
            gimbal.target_val.small_yaw_omega += gimbal.small_yaw_ff_ref.ref_omega;
        }

        gimbal_small_yaw_ff_calculate(gimbal.small_yaw_ff_ref.ref_omega, gimbal.small_yaw_ff_ref.ref_accel, dt_s,
                                      gimbal_small_yaw_ff_enable());
        
        // gimbal.target_val.small_yaw_omega = gimbal.rc_small_yaw_pid.angle.get_out() - gimbal.ffd_fil_val.small_yaw_omega;

        // gimbal.rc_small_yaw_pid.speed.set_target(gimbal.target_val.small_yaw_omega - gimbal.ffd_fil_val.small_yaw_omega);
        gimbal.rc_small_yaw_pid.speed.set_target(gimbal.target_val.small_yaw_omega);
        gimbal.rc_small_yaw_pid.speed.set_now(gimbal.now_val.small_yaw_omega);
        gimbal.rc_small_yaw_pid.speed.pid_calculate_callback();
        // gimbal.small_yaw_motor.set_control_torque(basic_math_constrain(gimbal.rc_small_yaw_pid.speed.get_out(), -SMALL_YAW_TORQUE_LIMIT, SMALL_YAW_TORQUE_LIMIT));
        gimbal.small_yaw_motor.set_control_torque(basic_math_constrain(gimbal.rc_small_yaw_pid.speed.get_out() + gimbal.small_yaw_ff_out.total_nm, -SMALL_YAW_TORQUE_LIMIT, SMALL_YAW_TORQUE_LIMIT));

        // 小pitch
        gimbal.rc_small_pitch_pid.angle.set_target(gimbal.target_val.small_pitch_angle);
        gimbal.rc_small_pitch_pid.angle.set_now(gimbal.now_val.small_pitch_angle);
        gimbal.rc_small_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.small_pitch_omega = gimbal.rc_small_pitch_pid.angle.get_out();
        if (gimbal.small_pitch_ff_ref.ref_valid)
        {
            gimbal.target_val.small_pitch_omega += gimbal.small_pitch_ff_ref.ref_omega;
        }

        gimbal_small_pitch_ff_calculate(gimbal.small_pitch_ff_ref.ref_omega, gimbal.small_pitch_ff_ref.ref_accel,
                                        dt_s, gimbal.small_pitch_ff_ref.ref_valid);
        gimbal.rc_small_pitch_pid.speed.set_target(gimbal.target_val.small_pitch_omega);
        gimbal.rc_small_pitch_pid.speed.set_now(gimbal.now_val.small_pitch_omega);
        gimbal.rc_small_pitch_pid.speed.pid_calculate_callback();
        gimbal.small_pitch_motor.set_control_torque(basic_math_constrain(gimbal.rc_small_pitch_pid.speed.get_out() + gimbal.pitch_ff_out.total_nm, -SMALL_PITCH_TORQUE_LIMIT, SMALL_PITCH_TORQUE_LIMIT));

        // 大yaw: 展开态用相对角环; 折叠稳态与展开/折叠运动过程都用世界系折叠环。
        if (gimbal.big_pitch_ready)
        {
            gimbal.rc_big_yaw_pid.angle.set_target(gimbal.target_val.big_yaw_angle);
            gimbal.rc_big_yaw_pid.angle.set_now(gimbal.now_val.big_yaw_angle);
            gimbal.rc_big_yaw_pid.angle.pid_calculate_callback();
            gimbal.target_val.big_yaw_omega = basic_math_constrain(-gimbal.rc_big_yaw_pid.angle.get_out() + gimbal.ffd_fil_val.big_yaw_omega, -3.0f, 3.0f);

            gimbal.rc_big_yaw_pid.speed.set_target(gimbal.target_val.big_yaw_omega);
            gimbal.rc_big_yaw_pid.speed.set_now(gimbal.now_val.big_yaw_omega);
            gimbal.rc_big_yaw_pid.speed.pid_calculate_callback();
            
            // 速度环 + 摩擦前馈(q_dot_ref = omega_c - psi_dot_ref)
            // float big_yaw_torque = -gimbal.rc_big_yaw_pid.speed.get_out() + gimbal_big_yaw_ff_calculate(gimbal.target_val.big_yaw_omega);
            // 反馈角度环的输出，不进前馈
            float big_yaw_torque = -gimbal.rc_big_yaw_pid.speed.get_out() + gimbal_big_yaw_ff_calculate(gimbal.ffd_fil_val.big_yaw_omega);
            gimbal.big_yaw_motor.set_control_torque(basic_math_constrain(big_yaw_torque, -BIG_YAW_TORQUE_LIMIT, BIG_YAW_TORQUE_LIMIT));
            // gimbal.big_yaw_motor.set_control_torque(0.0f);
        }

        else
        {
            const float big_yaw_fold_target = gimbal_wrap_target_near_now(gimbal.target_val.big_yaw_fold_angle, gimbal.now_val.big_yaw_fold_angle);
 
            gimbal.rc_big_yaw_fold_pid.angle.set_target(big_yaw_fold_target);
            gimbal.rc_big_yaw_fold_pid.angle.set_now(gimbal.now_val.big_yaw_fold_angle);
            gimbal.rc_big_yaw_fold_pid.angle.pid_calculate_callback();
            // 角度环输出(世界系角速度) + 遥控转向速度前馈, 消除快速转向时的跟踪滞后
            // gimbal.target_val.big_yaw_fold_omega = -gimbal.rc_big_yaw_fold_pid.angle.get_out() + gimbal.ffd_fil_val.big_yaw_omega;
            gimbal.target_val.big_yaw_fold_omega = -gimbal.rc_big_yaw_fold_pid.angle.get_out();

            gimbal.rc_big_yaw_fold_pid.speed.set_target(gimbal.target_val.big_yaw_fold_omega);
            gimbal.rc_big_yaw_fold_pid.speed.set_now(gimbal.now_val.big_yaw_fold_omega);
            gimbal.rc_big_yaw_fold_pid.speed.pid_calculate_callback();

            // 速度环 + 底盘旋转引起的摩擦前馈(q_dot_ref = omega_c - psi_dot_ref)
            float big_yaw_fold_torque = -gimbal.rc_big_yaw_fold_pid.speed.get_out() + gimbal_big_yaw_ff_calculate(0.0f);
            big_yaw_fold_torque = basic_math_constrain(big_yaw_fold_torque, -BIG_YAW_TORQUE_LIMIT, BIG_YAW_TORQUE_LIMIT);
            // 动作过程中限幅，保留抵消底盘旋转的航向保持能力, 又不与展开/折叠反作用力矩硬拽
            if (gimbal.big_pitch_moving)
            {
                big_yaw_fold_torque = basic_math_constrain(big_yaw_fold_torque, -BIG_YAW_FOLD_HOLD_TORQUE_LIMIT, BIG_YAW_FOLD_HOLD_TORQUE_LIMIT);
            }
            gimbal.big_yaw_motor.set_control_torque(big_yaw_fold_torque);
            // gimbal.big_yaw_motor.set_control_torque(0.0f);
        }

        // 大pitch
        gimbal.rc_big_pitch_pid.angle.set_target(basic_math_constrain(gimbal.big_pit_ang_fil.get_out(), BIG_PITCH_MOTOR_TAG_ANGLE, BIG_PITCH_START_ANGLE));
        gimbal.rc_big_pitch_pid.angle.set_now(gimbal.now_val.big_pitch_angle);
        gimbal.rc_big_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.big_pitch_omega = gimbal.rc_big_pitch_pid.angle.get_out();

        gimbal.rc_big_pitch_pid.speed.set_target(gimbal.target_val.big_pitch_omega);
        gimbal.rc_big_pitch_pid.speed.set_now(gimbal.now_val.big_pitch_omega);
        gimbal.rc_big_pitch_pid.speed.pid_calculate_callback();
        gimbal.big_pitch_motor.set_control_torque(basic_math_constrain(gimbal.rc_big_pitch_pid.speed.get_out() + gimbal.big_pit_gravity_comp, -BIG_PITCH_TORQUE_LIMIT, BIG_PITCH_TORQUE_LIMIT));
    }

    else if (gimbal.now_method == Gimbal_Method_Auto)
    {
        // 小yaw
        gimbal.pc_small_yaw_pid.angle.set_target(gimbal.target_val.small_yaw_angle);
        gimbal.pc_small_yaw_pid.angle.set_now(gimbal.now_val.small_yaw_angle);
        gimbal.pc_small_yaw_pid.angle.pid_calculate_callback();
        // gimbal.target_val.small_yaw_omega = gimbal.pc_small_yaw_pid.angle.get_out();

        if(gimbal.big_pitch_ready)
        {
            gimbal.target_val.small_yaw_omega = gimbal.pc_small_yaw_pid.angle.get_out();
        }
        else 
        {
            gimbal.target_val.small_yaw_omega = gimbal.pc_small_yaw_pid.angle.get_out() + gimbal.now_val.small_yaw_omega;
        }

        if (gimbal_small_yaw_ff_enable())
        {
            gimbal.target_val.small_yaw_omega += gimbal.small_yaw_ff_ref.ref_omega;
        }

        gimbal_small_yaw_ff_calculate(gimbal.small_yaw_ff_ref.ref_omega, gimbal.small_yaw_ff_ref.ref_accel, dt_s,
                                      gimbal_small_yaw_ff_enable());

        gimbal.pc_small_yaw_pid.speed.set_target(gimbal.target_val.small_yaw_omega);
        gimbal.pc_small_yaw_pid.speed.set_now(gimbal.now_val.small_yaw_omega);
        gimbal.pc_small_yaw_pid.speed.pid_calculate_callback();
        gimbal.small_yaw_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_yaw_pid.speed.get_out() + gimbal.small_yaw_ff_out.total_nm, -SMALL_YAW_TORQUE_LIMIT, SMALL_YAW_TORQUE_LIMIT));

        // 小pitch: 力矩 = 速度环 + 总前馈
        gimbal.pc_small_pitch_pid.angle.set_target(gimbal.target_val.small_pitch_angle);
        gimbal.pc_small_pitch_pid.angle.set_now(gimbal.now_val.small_pitch_angle);
        gimbal.pc_small_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.small_pitch_omega = gimbal.pc_small_pitch_pid.angle.get_out();
        if (gimbal.small_pitch_ff_ref.ref_valid)
        {
            gimbal.target_val.small_pitch_omega += gimbal.small_pitch_ff_ref.ref_omega;
        }

        gimbal_small_pitch_ff_calculate(gimbal.small_pitch_ff_ref.ref_omega, gimbal.small_pitch_ff_ref.ref_accel,
                                        dt_s, gimbal.small_pitch_ff_ref.ref_valid);
        gimbal.pc_small_pitch_pid.speed.set_target(gimbal.target_val.small_pitch_omega);
        gimbal.pc_small_pitch_pid.speed.set_now(gimbal.now_val.small_pitch_omega);
        gimbal.pc_small_pitch_pid.speed.pid_calculate_callback();
        gimbal.small_pitch_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_pitch_pid.speed.get_out() + gimbal.pitch_ff_out.total_nm, -SMALL_PITCH_TORQUE_LIMIT, SMALL_PITCH_TORQUE_LIMIT));

        // 大pitch
        gimbal.pc_big_pitch_pid.angle.set_target(basic_math_constrain(gimbal.big_pit_ang_fil.get_out(), BIG_PITCH_MOTOR_TAG_ANGLE, BIG_PITCH_START_ANGLE));
        gimbal.pc_big_pitch_pid.angle.set_now(gimbal.now_val.big_pitch_angle);
        gimbal.pc_big_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.big_pitch_omega = gimbal.pc_big_pitch_pid.angle.get_out();

        gimbal.pc_big_pitch_pid.speed.set_target(gimbal.target_val.big_pitch_omega);
        gimbal.pc_big_pitch_pid.speed.set_now(gimbal.now_val.big_pitch_omega);
        gimbal.pc_big_pitch_pid.speed.pid_calculate_callback();
        gimbal.big_pitch_motor.set_control_torque(basic_math_constrain(gimbal.pc_big_pitch_pid.speed.get_out() + gimbal.big_pit_gravity_comp, -BIG_PITCH_TORQUE_LIMIT, BIG_PITCH_TORQUE_LIMIT));

        // 大yaw: 展开态用相对角环; 折叠稳态与展开/折叠运动过程都用世界系折叠环。
        if (gimbal.big_pitch_ready)
        {
            if (gimbal.now_mode == Gimbal_Auto_Follow)
            {
                // 大yaw展开态角度环
                gimbal.pc_big_yaw_pid.angle.set_target(gimbal.target_val.big_yaw_angle);
                gimbal.pc_big_yaw_pid.angle.set_now(gimbal.now_val.big_yaw_angle);
                gimbal.pc_big_yaw_pid.angle.pid_calculate_callback();
                gimbal.target_val.big_yaw_omega = -gimbal.pc_big_yaw_pid.angle.get_out();
            }

            // 大yaw展开态角速度指令斜坡 + 速度环
            gimbal.big_yaw_omega_slope.set_now_real(gimbal.now_val.big_yaw_omega);
            gimbal.big_yaw_omega_slope.set_target(gimbal.target_val.big_yaw_omega);
            gimbal.big_yaw_omega_slope.slope_calculate_callback();
            gimbal.target_val.big_yaw_omega = gimbal.big_yaw_omega_slope.get_out();

            gimbal.pc_big_yaw_pid.speed.set_target(gimbal.target_val.big_yaw_omega);
            gimbal.pc_big_yaw_pid.speed.set_now(gimbal.now_val.big_yaw_omega);
            gimbal.pc_big_yaw_pid.speed.pid_calculate_callback();
            // 速度环 + 摩擦前馈(q_dot_ref = omega_c - psi_dot_ref)
            float big_yaw_torque = -gimbal.pc_big_yaw_pid.speed.get_out() + gimbal_big_yaw_ff_calculate(0.0f);
            gimbal.big_yaw_motor.set_control_torque(basic_math_constrain(big_yaw_torque, -BIG_YAW_TORQUE_LIMIT, BIG_YAW_TORQUE_LIMIT));
        }

        else
        {
            if(gimbal.now_mode == Gimbal_Auto_Follow)
            {
                const float big_yaw_fold_target = gimbal_wrap_target_near_now(gimbal.target_val.big_yaw_fold_angle, gimbal.now_val.big_yaw_fold_angle);

                // 大yaw折叠态角度环: 折叠态下无论Follow/Scan都保持折叠航向目标
                gimbal.pc_big_yaw_fold_pid.angle.set_target(big_yaw_fold_target);
                gimbal.pc_big_yaw_fold_pid.angle.set_now(gimbal.now_val.big_yaw_fold_angle);
                gimbal.pc_big_yaw_fold_pid.angle.pid_calculate_callback();
                gimbal.target_val.big_yaw_fold_omega = -gimbal.pc_big_yaw_fold_pid.angle.get_out();
            }

            // gimbal.big_yaw_fold_omega_slope.set_now_real(gimbal.now_val.big_yaw_fold_omega);
            // gimbal.big_yaw_fold_omega_slope.set_target(gimbal.target_val.big_yaw_fold_omega);
            // gimbal.big_yaw_fold_omega_slope.slope_calculate_callback();
            // gimbal.target_val.big_yaw_fold_omega = gimbal.big_yaw_fold_omega_slope.get_out();

            // 大yaw折叠态速度环(角度环输出即角速度指令, 不再经过斜坡规划)
            gimbal.pc_big_yaw_fold_pid.speed.set_target(gimbal.target_val.big_yaw_fold_omega);
            gimbal.pc_big_yaw_fold_pid.speed.set_now(gimbal.now_val.big_yaw_fold_omega);
            gimbal.pc_big_yaw_fold_pid.speed.pid_calculate_callback();

            // 速度环 + 底盘旋转引起的摩擦前馈(q_dot_ref = omega_c - psi_dot_ref)
            float big_yaw_fold_torque = -gimbal.pc_big_yaw_fold_pid.speed.get_out() + gimbal_big_yaw_ff_calculate(0.0f);
            big_yaw_fold_torque = basic_math_constrain(big_yaw_fold_torque, -BIG_YAW_TORQUE_LIMIT, BIG_YAW_TORQUE_LIMIT);
            // 动作过程中限幅，保留抵消底盘旋转的航向保持能力, 又不与展开/折叠反作用力矩硬拽
            if (gimbal.big_pitch_moving)
            {
                big_yaw_fold_torque = basic_math_constrain(big_yaw_fold_torque, -BIG_YAW_FOLD_HOLD_TORQUE_LIMIT, BIG_YAW_FOLD_HOLD_TORQUE_LIMIT);
            }
            gimbal.big_yaw_motor.set_control_torque(big_yaw_fold_torque);
        }
    }

    gimbal.small_yaw_motor.calculate_callback();
    gimbal.small_pitch_motor.calculate_callback();
    gimbal.big_yaw_motor.calculate_callback();
    gimbal.big_pitch_motor.calculate_callback();

    gimbal.last_method = gimbal.now_method;
    gimbal.last_mode = gimbal.now_mode;

    gimbal.last_big_pitch_ready = gimbal.big_pitch_ready;
}

#if GIMBAL_IDENTIFICATION_ENABLE
/**
 * @brief 更新云台系统辨识参数
 */
void gimbal_joint_identification_update(void)
{
    const uint32_t time_us = bsp_dwt_get_timeline_us();
    const bool ident_enable = gimbal.now_method != Gimbal_Method_Zero_Force;

    const float pitch_feedback_s = gimbal.timestamp.small_pitch_us == 0u ? 1.0f : (float)(time_us - gimbal.timestamp.small_pitch_us) * 0.000001f;
    const float yaw_feedback_s = gimbal.timestamp.small_yaw_us == 0u ? 1.0f : (float)(time_us - gimbal.timestamp.small_yaw_us) * 0.000001f;

    // control_ready 在本工程中从未被置位，若继续作为门限会让辨识永远无效；有效性只看本轴电机状态与反馈新鲜度
    const bool pitch_valid = (gimbal.small_pitch_motor.get_status() == Motor_DM_Status_Enable) && (pitch_feedback_s < 0.005f);
    const bool yaw_valid = (gimbal.small_yaw_motor.get_status() == Motor_DM_Status_Enable) && (yaw_feedback_s < 0.005f);

    // pitch电机系统辨识
    gimbal_identification_sample_fill(&gimbal.ident_small_pitch_sample, time_us, pitch_feedback_s, 0u, GIMBAL_IDENTIFICATION_PITCH, 
                                      gimbal.small_pitch_motor.get_total_angle() - SMALL_PITCH_MOTOR_MID_ANGLE, gimbal.small_pitch_motor.get_now_omega(), gimbal.small_pitch_motor.get_now_torque(),
                                      gimbal.now_val.small_pitch_angle, SMALL_PITCH_TORQUE_LIMIT, ident_enable, pitch_valid);

    (void)gimbal_identification_update(&gimbal.ident_small_pitch, &gimbal.ident_small_pitch_sample, &gimbal.ident_small_pitch_output);

    // yaw电机系统辨识
    gimbal_identification_sample_fill(&gimbal.ident_small_yaw_sample, time_us, yaw_feedback_s, 0u, GIMBAL_IDENTIFICATION_YAW, 
                                      gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE, gimbal.small_yaw_motor.get_now_omega(), gimbal.small_yaw_motor.get_now_torque(),
                                      gimbal.now_val.small_yaw_angle, SMALL_YAW_TORQUE_LIMIT, ident_enable, yaw_valid);
                                      
    (void)gimbal_identification_update(&gimbal.ident_small_yaw, &gimbal.ident_small_yaw_sample, &gimbal.ident_small_yaw_output);
}

/**
 * @brief 更新大pitch轴系统辨识
 * @note 独立于 gimbal_identification_update(): 小pitch/大yaw 的辨识开关保持原样,
 *       大pitch 单独使能, 避免一次改动同时影响三条轴。
 *       辨识结果(gimbal.ident_big_pitch_output.model)就是 big_pitch_ff 的参数来源。
 */
void gimbal_big_pitch_identification_update(void)
{
    const uint32_t time_us = bsp_dwt_get_timeline_us();
    const bool ident_enable = gimbal.now_method != Gimbal_Method_Zero_Force;

    const float feedback_s = gimbal.timestamp.big_pitch_us == 0u ? 1.0f : (float)(time_us - gimbal.timestamp.big_pitch_us) * 0.000001f;
    const bool valid = (gimbal.big_pitch_motor.get_status() == Motor_DM_Status_Enable) && (feedback_s < 0.005f);

    /* 关节坐标用电机总角度(连续、无跳变), 供速度重构求斜率。
     * 重力相位与关节坐标相同 —— 大pitch 直接绕水平轴摆动, 重力力矩只取决于这一个角;
     * 坐标零点任意, 任意零点都会被 A/C 两个系数吸收。
     */
    const float joint_angle = gimbal.big_pitch_motor.get_total_angle() - BIG_PITCH_START_ANGLE;

    gimbal_identification_sample_fill(&gimbal.ident_big_pitch_sample, time_us, feedback_s, 0u, GIMBAL_IDENTIFICATION_BIG_PITCH,
                                      joint_angle, gimbal.big_pitch_motor.get_now_omega(), gimbal.big_pitch_motor.get_now_torque(),
                                      joint_angle, BIG_PITCH_TORQUE_LIMIT, ident_enable, valid);

    (void)gimbal_identification_update(&gimbal.ident_big_pitch, &gimbal.ident_big_pitch_sample, &gimbal.ident_big_pitch_output);

}

/**
 * @brief 更新大yaw轴系统辨识(在线 RLS)
 * @note 3 参模型 J/B/Fc, 无重力项; 初值取离线辨识值, 见 big_yaw_identification_config_init()。
 *       **手动模式与自动模式都辨识**(零力矩模式关闭), 两种模式下大yaw 都工作在关节坐标,
 *       力矩-速度关系一致; 自动模式的扫描/跟随还能提供额外激励。
 *       大pitch 动作期间反作用力矩会污染样本, 该时段关闭辨识。
 *       模式切换、展开/折叠切换会改变关节负载, 通过 segment_id 强制断开积分窗口。
 */
void gimbal_big_yaw_identification_update(void)
{
    static uint32_t segment_id = 1u;
    static gimbal_method_e last_method = Gimbal_Method_Zero_Force;
    static bool last_big_pitch_ready = false;

    const uint32_t time_us = bsp_dwt_get_timeline_us();

    const float feedback_s = (gimbal.timestamp.big_yaw_us == 0u) ? 1.0f
                             : (float)(time_us - gimbal.timestamp.big_yaw_us) * 0.000001f;
    const bool valid = (gimbal.big_yaw_motor.get_status() == Motor_DM_Status_Enable) && (feedback_s < 0.005f);

    // 手动 / 自动模式都辨识; 零力矩模式与展开折叠动作过程中不辨识
    const bool ident_method_ok = (gimbal.now_method == Gimbal_Method_Manual) ||
                                 (gimbal.now_method == Gimbal_Method_Auto);
    const bool ident_enable = ident_method_ok && (gimbal.big_pitch_moving == false);

    // 模式切换 / 展开折叠切换: 关节负载变了, 让辨识丢弃跨段的积分窗口(保留已学参数)
    if ((gimbal.now_method != last_method) || (gimbal.big_pitch_ready != last_big_pitch_ready))
    {
        segment_id++;
        last_method = gimbal.now_method;
        last_big_pitch_ready = gimbal.big_pitch_ready;
    }

    const float torque_for_ident = gimbal.big_yaw_motor.get_now_torque();
    const float joint_angle = gimbal.big_yaw_motor.get_total_angle();

    gimbal_identification_sample_fill(&gimbal.ident_big_yaw_sample, time_us, feedback_s, segment_id, GIMBAL_IDENTIFICATION_YAW,
                                      joint_angle, gimbal.big_yaw_motor.get_now_omega(), torque_for_ident,
                                      0.0f, BIG_YAW_TORQUE_LIMIT, ident_enable, valid);

    (void)gimbal_identification_update(&gimbal.ident_big_yaw, &gimbal.ident_big_yaw_sample, &gimbal.ident_big_yaw_output);
}
#endif

/**
 * @brief 电机和调试测试函数
 */
void gimbal_motor_control_test(void)
{
    wave_generator_calc(&test_wave);
    // 单电机调试

    // 目标值设置
    // const float target_val = basic_math_abs(wave_generator_get_value(&test_wave));
    const float now_small_yaw = gimbal.small_yaw_motor.get_total_angle() - SMALL_YAW_MOTOR_MID_ANGLE;
    // const float now_small_pitch = gimbal.small_pitch_motor.get_total_angle() - SMALL_PITCH_MOTOR_MID_ANGLE;
    // const float now_big_pitch = gimbal.big_pitch_motor.get_total_angle() - BIG_PITCH_START_ANGLE;

    // 小yaw目标值设置
    if(now_small_yaw >= SMALL_YAW_MAX_OFFSET - 0.01f)
    {
        // gimbal.target_val.small_pitch_omega = -target_val;
        // gimbal.target_val.small_yaw_omega = -debug_data;
        // gimbal.target_val.small_pitch_omega = -debug_data;
        // gimbal.target_val.big_pitch_omega = -debug_data;
    }

    else if(now_small_yaw <= SMALL_YAW_MIN_OFFSET + 0.01f)
    {
        // gimbal.target_val.small_pitch_omega = target_val;
        // gimbal.target_val.small_yaw_omega = debug_data;
        // gimbal.target_val.small_pitch_omega = debug_data;
        // gimbal.target_val.big_pitch_omega = debug_data;
    }

    gimbal.target_val.small_pitch_angle = basic_math_constrain(wave_generator_get_value(&test_wave), gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MIN_OFFSET + 0.1f, gimbal.small_pitch_imu_limit_angle + SMALL_PITCH_MAX_OFFSET - 0.2f);
    // gimbal.target_val.big_pitch_angle = basic_math_constrain(wave_generator_get_value(&test_wave) - 1.08681506f, BIG_PITCH_MOTOR_TAG_ANGLE + 0.04f, BIG_PITCH_START_ANGLE - 0.04f);

    if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Up)
    {
        gimbal.target_val.big_pitch_angle = BIG_PITCH_MOTOR_TAG_ANGLE;
    }
    else if(gimbal.target_val.big_pitch_status == Gimbal_Big_Pitch_Down)
    {
        gimbal.target_val.big_pitch_angle = BIG_PITCH_START_ANGLE;
    }
    else
    {
        gimbal.target_val.big_pitch_angle = gimbal.now_val.big_pitch_angle;
    }

    // gimbal.target_val.small_yaw_angle = basic_math_constrain(wave_generator_get_value(&test_wave), SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET);
    gimbal.target_val.small_yaw_angle = basic_math_constrain(debug_data, SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET);

    gimbal.big_pit_ang_fil.set_now_input(gimbal.target_val.big_pitch_angle);
    gimbal.big_pit_ang_fil.low_calculate_callback();
    // gimbal.target_val.small_pitch_angle = 0.0f;

    gimbal.big_pit_gravity_comp = -0.144609526 * arm_sin_f32(gimbal.now_val.big_pitch_angle) - 0.111498073 * arm_cos_f32(gimbal.now_val.big_pitch_angle);

    // 速度环
    if(gimbal.now_method == Gimbal_Method_Zero_Force)
    {
        gimbal.small_yaw_motor.set_control_torque(0.0f);
        gimbal.small_pitch_motor.set_control_torque(0.0f);
        gimbal.big_yaw_motor.set_control_torque(0.0f);
        gimbal.big_pitch_motor.set_control_torque(0.0f);
    }


    else if (gimbal.now_method == Gimbal_Method_Manual) // 直接调试pc模式的pid
    {
        // 小yaw
        gimbal.pc_small_yaw_pid.angle.set_target(basic_math_constrain(gimbal.target_val.small_yaw_angle, SMALL_YAW_MIN_OFFSET, SMALL_YAW_MAX_OFFSET));
        gimbal.pc_small_yaw_pid.angle.set_now(gimbal.now_val.small_yaw_angle);
        gimbal.pc_small_yaw_pid.angle.pid_calculate_callback();
        // gimbal.target_val.small_yaw_omega = gimbal.pc_small_yaw_pid.angle.get_out();
        gimbal.target_val.small_yaw_omega = gimbal.pc_small_yaw_pid.angle.get_out();

        gimbal.pc_small_yaw_pid.speed.set_target(gimbal.target_val.small_yaw_omega);
        gimbal.pc_small_yaw_pid.speed.set_now(gimbal.now_val.small_yaw_omega);
        gimbal.pc_small_yaw_pid.speed.pid_calculate_callback();
        // gimbal.small_yaw_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_yaw_pid.speed.get_out(), -SMALL_YAW_TORQUE_LIMIT, SMALL_YAW_TORQUE_LIMIT));
        gimbal.small_yaw_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_yaw_pid.speed.get_out() + gimbal.small_yaw_ff_out.total_nm, -SMALL_YAW_TORQUE_LIMIT, SMALL_YAW_TORQUE_LIMIT));

        // 小pitch: 力矩 = 速度环 + 总前馈
        gimbal.pc_small_pitch_pid.angle.set_target(gimbal.target_val.small_pitch_angle);
        gimbal.pc_small_pitch_pid.angle.set_now(gimbal.now_val.small_pitch_angle);
        gimbal.pc_small_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.small_pitch_omega = gimbal.pc_small_pitch_pid.angle.get_out();

        gimbal.pc_small_pitch_pid.speed.set_target(gimbal.target_val.small_pitch_omega);
        gimbal.pc_small_pitch_pid.speed.set_now(gimbal.now_val.small_pitch_omega);
        gimbal.pc_small_pitch_pid.speed.pid_calculate_callback();
        // gimbal.small_pitch_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_pitch_pid.speed.get_out() + gravity_torque, -SMALL_PITCH_TORQUE_LIMIT, SMALL_PITCH_TORQUE_LIMIT));
        gimbal.small_pitch_motor.set_control_torque(basic_math_constrain(gimbal.pc_small_pitch_pid.speed.get_out() + gimbal.pitch_ff_out.total_nm, -SMALL_PITCH_TORQUE_LIMIT, SMALL_PITCH_TORQUE_LIMIT));

        // 大yaw
        gimbal.pc_big_yaw_pid.angle.set_target(gimbal.target_val.big_yaw_angle);
        gimbal.pc_big_yaw_pid.angle.set_now(gimbal.now_val.big_yaw_angle);
        gimbal.pc_big_yaw_pid.angle.pid_calculate_callback();
        // gimbal.target_val.big_yaw_omega = -gimbal.pc_big_yaw_pid.angle.get_out();
        gimbal.target_val.big_yaw_omega = -gimbal.pc_big_yaw_pid.angle.get_out();

        gimbal.pc_big_yaw_pid.speed.set_target(gimbal.target_val.big_yaw_omega);
        gimbal.pc_big_yaw_pid.speed.set_now(gimbal.now_val.big_yaw_omega);
        gimbal.pc_big_yaw_pid.speed.pid_calculate_callback();
        gimbal.big_yaw_motor.set_control_torque(-gimbal.pc_big_yaw_pid.speed.get_out());

        // 大pitch
        gimbal.pc_big_pitch_pid.angle.set_target(basic_math_constrain(gimbal.big_pit_ang_fil.get_out(), BIG_PITCH_MOTOR_TAG_ANGLE, BIG_PITCH_START_ANGLE));
        gimbal.pc_big_pitch_pid.angle.set_now(gimbal.now_val.big_pitch_angle);
        gimbal.pc_big_pitch_pid.angle.pid_calculate_callback();
        gimbal.target_val.big_pitch_omega = gimbal.pc_big_pitch_pid.angle.get_out();

        gimbal.pc_big_pitch_pid.speed.set_target(gimbal.target_val.big_pitch_omega);
        gimbal.pc_big_pitch_pid.speed.set_now(gimbal.now_val.big_pitch_omega);
        gimbal.pc_big_pitch_pid.speed.pid_calculate_callback();
        gimbal.big_pitch_motor.set_control_torque(basic_math_constrain(gimbal.pc_big_pitch_pid.speed.get_out() + gimbal.big_pit_gravity_comp, -BIG_PITCH_TORQUE_LIMIT, BIG_PITCH_TORQUE_LIMIT));
        // gimbal.big_pitch_motor.set_control_torque(test_torque);
    }


    // else if (gimbal.now_method == Gimbal_Method_Manual) // 直接调试pc模式的pid
    // {
    //     // gimbal.small_pitch_motor.set_control_torque(gravity_torque);
    //     // gimbal.small_pitch_motor.set_control_torque(small_pitch_gravity);
    //     gimbal.big_pitch_motor.set_control_torque(test_torque);
    // }

    // gimbal.small_yaw_motor.calculate_callback();
    // gimbal.small_pitch_motor.calculate_callback();
    gimbal.big_yaw_motor.calculate_callback();
    // gimbal.big_pitch_motor.calculate_callback();

    gimbal.last_method = gimbal.now_method;
    gimbal.last_mode = gimbal.now_mode;
    gimbal.last_big_pitch_ready = gimbal.big_pitch_ready;
}

// /**
//  * @brief 更新大yaw前馈辨识参数
//  */
// void big_yaw_indent_update(void)
// {
//     gimbal_indent.big_yaw_angle = gimbal.big_yaw_motor.get_total_angle();
//     gimbal_indent.big_yaw_omega = gimbal.big_yaw_motor.get_now_omega();
//     gimbal_indent.big_yaw_torque = gimbal.big_yaw_motor.get_now_torque();
//     gimbal_indent.big_yaw_torque_cmd = -gimbal.rc_big_yaw_fold_pid.speed.get_out();

//     gimbal_indent.chassis_angular = gimbal.decision->can_board_communication.get_chassis_vw();
// }

extern "C" void gimbal_task(void *argument)
{
    // 初始化云台
    gimbal_init();
    osDelay(1000);

    for(;;)
    {
        // 更新云台模式
        gimbal_update_mode();

        // 更新测量值
        gimbal_update_measure();

        // 更新滤波器和目标观测值
        gimbal_update_observate();

        // 更新目标值更新决策数据
        gimbal_control_decision();

        // 更新云台决策源数据
        gimbal_robot_decision_source_update();

        // 小yaw和小pitch电机辨识
        // gimbal_joint_identification_update();

        // 大pitch轴辨识(生成 big_pitch_ff 的参数来源)
        // gimbal_big_pitch_identification_update();

        // 大yaw轴在线辨识(RLS, 初值=离线辨识值)
        // gimbal_big_yaw_identification_update();

        // 计算电机控制量
        gimbal_motor_calculate();

        // big_yaw_indent_update();
        // 调试程序
        // gimbal_motor_control_test();

        // 延时
        osDelay(1);
    }
}
