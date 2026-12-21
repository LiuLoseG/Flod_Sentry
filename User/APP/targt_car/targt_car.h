/**
 * @file targt_car.h
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车控制头文件
 * @note  靶车由两台 DM3519 电机构成: 一台负责平动, 一台负责转动;
 *        平动使用 MIT 力矩模式, 应用层自闭环速度环与位置软限位; 默认上电位置位于端点(正端 0 点),
 *        上电首帧编码器直接建立零点基准并正常运行, 不做专门校准; 仅在检测到撞限位/堵转时按撞击端重新校准零点;
 *        转动使用传统模式速度控制报文(Motor_DM_Control_Method_Normal_Omega)。
 *        控制结构参考 chassis, 整体流程: init -> update_mode -> update_measure ->
 *        overall_mobile_control -> motor_calculate -> car_runing()。
 * @date 2026-12-20
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#pragma once

#include <stdint.h>

#include "slope_math.h"
#include "general_filter.h"
#include "wave_generator.h"

#include "dm_motor.h"

#include "remote_center.h"

/*------------------------------------靶车设计说明与参数---------------------------------------------*/

/*===========================================================================
 * 靶车运动学与方向约定
 *   平动: 电机内部减速比 19.20321, 编码器位置为减速前(转子侧)多圈角度, 驱动反馈角速度为
 *         减速后输出轴角速度; 输出轴经直径 85mm 同步轮(半径 0.0425m)与同步带驱动靶车,
 *         其余传动比 1:1:
 *         平动线速度 v(m/s) = 输出轴角速度 omega(rad/s) * 0.0425
 *         直线位移 s(m) = 转子编码器角位移(rad) / 19.20321 * 0.0425
 *         最极限左右两端转子角行程 690.16353rad ≈ 输出轴 35.94rad ≈ 直线 1.52745m
 *         位置坐标: 正端(默认上电端点)为 0, 负端为 -TARGT_CAR_TRANSLATION_STROKE_M;
 *         默认上电位置放置在端点, 首帧编码器直接作为正端零点基准, 不做专门回零/校准流程;
 *         仅在检测到撞击限位(力矩+速度停滞)时按撞击端进行零点判断与校准
 *   转动: 电机反馈角速度为电机输出轴(电机内部 19.20321 减速后)角速度, 输出轴再经外置
 *         2.603731 减速齿轮驱动靶车转动自由度:
 *         靶车转动角速度 = 电机输出轴反馈角速度 / 2.603731
 *         电机输出轴目标角速度 = 靶车目标转动角速度 * 2.603731
 *         电机编码器位置为转子侧(减速前)位置, 转子编码器位置→靶车转角的总减速比约 50
 *         (19.20321 × 2.603731 ≈ 50)
 *   方向: 两轴正方向均定义为电机输出轴正方向; 若实车装向相反, 需在
 *         targt_car_update_measure() 与 targt_car_motor_calculate() 中同时取反
 *   单位: 平动 m/s, 转动 rad/s, 时间 s
 *   坐标系: 俯视逆时针(CCW)为正
 *===========================================================================*/

// 参数来源与状态 (2026-12-21):
//   平动速度幅值限幅 0~1.8 m/s(不区分正负, 自动往复), 转动角速度限幅 ±8.0 rad/s: 需求给定
//   平动同步轮半径 0.0425 m (直径 85 mm), 电机减速比 19.20321, 行程 690.16353 rad 转子角: 实测给定
//   平动电机力矩指令限幅 0.8 Nm: 需求给定(降低撞击冲击); 编码器上电值不一定为零, 默认上电位置在端点(正端限位),
//   上电直接以当前端点作为零点正常运行(不计校准次数); 仅在检测到撞限位/堵转时判断端点并重新校准零点
//   平动采用 MIT 力矩模式: 应用层速度 PI 闭环 + 编码器位置软限位 + 撞限位力矩反馈零点校准
//   DM3519 量程 PMAX=3.1415926 rad, VMAX=45 rad/s, TMAX=18 Nm: 需与 DM 上位机配置一致
//   CAN: 两电机均挂 FDCAN1; 平动反馈 0x11 / 控制基址 0x01(速度模式发送 0x201);
//        转动反馈 0x12 / 控制基址 0x02(速度模式发送 0x202)
// 速度斜坡单周期(1ms)最大变化量: 平动按加速度 0.8 m/s² 加速、0.4 m/s² 减速/急停;
// 转动按加速度 0.8 rad/s² 加速、按减速度 0.4 rad/s² 减速/急停(靶车侧), 避免反向/急停力矩冲击
//   反馈速度低通滤波: 一阶 IIR, 截止频率 50 Hz, 采样周期 1ms; 仅用于观测量平滑, 不进入反馈环
//   遥控器死区: 0.08 (作用于映射后的物理速度量); 参考 chassis
//   控制来源: 当前仅 CRSF 遥控器(速度接口/程序自动挡位模式保留); 串口通讯控制后续添加
//   平动速度只设置幅值(0~1.8m/s, 不区分正负): MANU 与 AUTO 匀速挡在两端限位之间按设定
//   速度自动往复运动; AUTO 正弦/变化挡由波形本身产生正反向速度
//   挡位控制: 平动/转动独立, 每轴支持停止/匀速/正弦波/变化/随机挡, 速度与频率可单独设置;
//             挡位只给出目标速度(输出不滤波), 目标速度经受仓库斜坡函数 slope_class 限制变化率
//             变化挡: 在 -A 与 +A 之间按固定步进(平动 0.1m/s, 转动 0.5rad/s)往返切换,
//             每次变化间隔时间可调且不低于下限(平动 4s, 转动 5s)
//             随机挡(转动): 在 ±最大幅值内无规律缓慢变化; 随机目标按设定间隔更新,
//             速度变化受最大加速度 0.8rad/s^2 与加速度平滑限制, 不产生较大力矩冲击
//   控制周期: 1ms (car_runing 中 osDelay(1))

// 平动/转动速度限幅
#define TARGT_CAR_TRANSLATION_SPEED_MAX_MPS     (1.8f)   // 平动速度幅值限幅, m/s (0~1.8, 方向由自动往复决定)
#define TARGT_CAR_ROTATION_SPEED_MAX_RADPS      (8.0f)   // 转动角速度限幅, rad/s
#define TARGT_CAR_TRANSLATION_VARYING_STEP      (0.1f)   // 平动变化挡固定步进, m/s
#define TARGT_CAR_ROTATION_VARYING_STEP         (0.5f)   // 转动变化挡固定步进, rad/s
#define TARGT_CAR_TRANSLATION_VARYING_MIN_TIME  (4.0f)   // 平动变化挡最低变化间隔, s
#define TARGT_CAR_ROTATION_VARYING_MIN_TIME     (5.0f)   // 转动变化挡最低变化间隔, s
#define TARGT_CAR_SINE_FREQ_MIN_HZ              (0.01f)  // 正弦挡频率下限, Hz
#define TARGT_CAR_SINE_FREQ_MAX_HZ              (1.0f)   // 正弦挡频率上限, Hz
#define TARGT_CAR_TRANSLATION_SINE_START_PHASE_RAD (3.14159265f) // 平动正弦初始相位 π: 先从负方向移动(默认上电在正端限位, 避免起始向正端顶限位/堵转)

// 平动传动与力矩闭环参数(应用层)
// 编码器为减速前转子侧多圈角, 驱动速度反馈为减速后输出轴角速度; 输出轴经半径 0.0425m 同步轮
#define TARGT_CAR_TRANSLATION_GEAR_RATIO                (19.20321f) // 电机内部减速比
#define TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M           (0.0425f)  // 同步轮半径, m (直径 85mm)
#define TARGT_CAR_TRANSLATION_STROKE_ROTOR_RAD          (690.16353f) // 左右限位总行程, 转子侧 rad
#define TARGT_CAR_TRANSLATION_STROKE_M                  (TARGT_CAR_TRANSLATION_STROKE_ROTOR_RAD / TARGT_CAR_TRANSLATION_GEAR_RATIO * TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M)
#define TARGT_CAR_TRANSLATION_SOFT_LIMIT_MARGIN_M       (0.02f)     // 软限位每端留余量, m
#define TARGT_CAR_TRANSLATION_POSITION_STOP_BAND_M      (0.01f)     // 软限位内停止带(距软限位该距离内目标速度置0), m
#define TARGT_CAR_TRANSLATION_HARD_LIMIT_ZONE_M         (0.01f)     // 硬限位/撞限位检测区宽度, m
#define TARGT_CAR_TRANSLATION_POSITION_PLAN_DECEL_MPS2   (0.45f)     // 位置软限位规划减速度, m/s^2 (按距离平方根限速)
#define TARGT_CAR_TRANSLATION_POSITION_MIN_SPEED_MPS    (0.04f)     // 限速低于该值时直接置0, 避免近限位低速爬行抖动, m/s
#define TARGT_CAR_TRANSLATION_POSITION_STOP_CUT_SPEED_MPS (0.06f)   // 限位减速区近停切零力矩阈值, m/s
#define TARGT_CAR_TRANSLATION_RECIPROCATE_EXTRA_MARGIN_M (0.01f)    // 自动往复换向点在停止带外再留余量, m
#define TARGT_CAR_TRANSLATION_TORQUE_LIMIT_NM           (0.8f)      // 平动力矩指令限幅, Nm (降低撞限位冲击)
#define TARGT_CAR_TRANSLATION_SPEED_KP                  (0.35f)     // 速度环比例增益, Nm/(rad/s) (0.25→0.35: 提升位置限速段跟踪与起步响应)
#define TARGT_CAR_TRANSLATION_SPEED_KI                  (0.50f)     // 速度环积分增益, Nm/rad (0.40→0.50: 减小稳态/低速跟踪误差)
#define TARGT_CAR_TRANSLATION_SPEED_I_MAX_NM            (0.60f)     // 速度环积分项力矩上限, Nm (抑制饱和超调)
#define TARGT_CAR_TRANSLATION_STOP_OMEGA_RADPS          (0.05f)     // 零目标近停判定阈值, rad/s (输出轴)
#define TARGT_CAR_TRANSLATION_CONTACT_TORQUE_NM         (0.2f)      // 硬限位区撞限位力矩反馈阈值, Nm
#define TARGT_CAR_TRANSLATION_CONTACT_OMEGA_RADPS       (0.5f)      // 撞限位速度停滞判定阈值, rad/s (输出轴, |ω|须低于该值)
#define TARGT_CAR_TRANSLATION_STALL_CONTACT_MIN_SPEED_MPS (0.08f)   // 任意位置撞限位判定所需最小推动速度指令, m/s (避开正弦过零/起步微小指令)
#define TARGT_CAR_TRANSLATION_MOTION_OMEGA_RADPS        (1.5f)      // 有效运动判定阈值, rad/s (高于噪声/回差小抖动, 用于确认运动史)
#define TARGT_CAR_TRANSLATION_MOTION_CONFIRM_MS         (10U)       // 有效运动方向确认时间, ms (连续超过运动阈值才记录运动史)
#define TARGT_CAR_TRANSLATION_CONTACT_DEBOUNCE_MS       (3U)        // 硬区撞限位去抖, ms
#define TARGT_CAR_TRANSLATION_STALL_CONTACT_MOVING_MS   (20U)       // 运动中撞限位/堵转判定(同向运动史), ms
#define TARGT_CAR_TRANSLATION_STALL_CONTACT_START_MS    (800U)      // 无同向运动史(静止顶住限位/上电即顶住限位)堵转判定, ms
#define TARGT_CAR_TRANSLATION_STALL_CONTACT_TORQUE_NM   (0.3f)      // 任意位置撞限位/堵转检测所需力矩阈值, Nm (随 0.8Nm 力矩限幅降低)
#define TARGT_CAR_TRANSLATION_MOTION_HOLD_MS            (200U)      // 运动史保持时间, ms
#define TARGT_CAR_TRANSLATION_ZERO_COOLDOWN_MS          (200U)      // 零点重校准冷却时间, ms
#define TARGT_CAR_TRANSLATION_RAMP_ACCEL_MPS2           (0.8f)      // 平动加速上限, m/s^2
#define TARGT_CAR_TRANSLATION_RAMP_DECEL_MPS2           (0.4f)      // 平动减速/急停上限, m/s^2
#define TARGT_CAR_MOTOR_OMEGA_MAX_RADPS                 (45.0f)     // 与电机 VMAX 一致的输出轴角速度限幅, rad/s

// 转动传动比
// 电机内部减速比 19.20321: 编码器位置为减速前转子侧, 驱动反馈角速度为减速后输出轴角速度
// 外置齿轮减速比 2.603731: 电机输出轴→靶车转动自由度, 角速度反馈/指令均需按此换算
#define TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO    (2.603731f) // 电机输出轴→靶车转动自由度减速比
#define TARGT_CAR_ROTATION_ENCODER_TOTAL_RATIO  (50.0f)     // 转子编码器位置→靶车转角总减速比(≈19.20321×2.603731)

// 转动斜坡(靶车侧角加速度/减速度, 用于平缓变速、反向与慢慢减速急停)
#define TARGT_CAR_ROTATION_RAMP_ACCEL_RADPS2    (0.8f)  // 转动加速上限, rad/s^2 (靶车侧)
#define TARGT_CAR_ROTATION_RAMP_DECEL_RADPS2    (0.4f)  // 转动减速上限, rad/s^2 (靶车侧, 反向/急停慢慢降速)

// 随机挡参数(缓慢无规律变化, 防止力矩冲击)
#define TARGT_CAR_RANDOM_INTERVAL_DEFAULT_S     (8.0f)   // 随机目标默认更新间隔, s
#define TARGT_CAR_RANDOM_INTERVAL_MAX_S         (60.0f)  // 随机目标最大更新间隔, s
#define TARGT_CAR_RANDOM_MAX_ACCEL_RADPS2       (0.8f)   // 速度变化最大加速度, rad/s^2
#define TARGT_CAR_RANDOM_ACCEL_TAU_S            (0.8f)   // 加速度一阶平滑时间常数, s
#define TARGT_CAR_RANDOM_APPROACH_TIME_S        (2.0f)   // 目标速度跟踪时间常数, s

/**
 * @brief 靶车轴索引(数组下标)
 */
typedef enum
{
    Targt_Car_Axis_Translation = 0, // 平动轴
    Targt_Car_Axis_Rotation,        // 转动轴
    Targt_Car_Axis_Num,             // 轴数量
} targt_car_axis_e;

/**
 * @brief 靶车控制方式枚举
 */
typedef enum
{
    Targt_Car_Lock_Method = 0,   // 锁定模式, 目标速度置零
    Targt_Car_Manual_Method,     // 手动模式, 遥控器控制
    Targt_Car_Pro_Auto_Method,   // 程序自动/挡位模式, 按平动/转动挡位配置输出(匀速/正弦波/变化)
} targt_car_method_e;

/**
 * @brief 靶车单轴挡位模式
 */
typedef enum
{
    Targt_Car_Gear_Stop = 0,      // 停止挡, 输出速度置零
    Targt_Car_Gear_Constant,      // 匀速挡, 恒定速度输出
    Targt_Car_Gear_Sine,          // 正弦波挡, 速度按正弦规律变化
    Targt_Car_Gear_Varying,       // 变化挡, 在±最大幅值间按固定步进和间隔时间往返变化
    Targt_Car_Gear_Random,        // 随机挡(转动), 在±最大幅值内无规律缓慢变化
} targt_car_gear_e;

/**
 * @brief 靶车单轴挡位通道(平动/转动各一个, 独立配置与运行)
 */
typedef struct
{
    // 挡位模式
    targt_car_gear_e gear = Targt_Car_Gear_Stop;
    // 该轴速度/幅值限幅, 平动 m/s, 转动 rad/s
    float speed_limit = 0.0f;
    // 匀速挡速度 / 正弦挡幅值(带方向) / 变化挡最大幅值(取绝对值) / 随机挡最大幅值(取绝对值), 平动 m/s, 转动 rad/s
    float speed = 0.0f;
    // 正弦挡频率, Hz
    float frequency = 0.1f;
    // 正弦波发生器(仓库 wave_generator, WAVE_SINE, offset=0, amplitude=speed)
    wave_generator_t wave = {};
    // 变化挡固定步进, 平动 0.1m/s, 转动 0.5rad/s
    float varying_step = 0.1f;
    // 变化挡最低变化间隔时间, s (平动 4s, 转动 5s)
    float varying_min_step_time = 4.0f;
    // 变化挡每次变化的间隔时间, s (不低于 varying_min_step_time)
    float varying_step_time = 8.0f;
    // 变化挡当前间隔已保持时间, s
    float varying_elapsed_time = 0.0f;
    // 变化挡单程步数 N (最大幅值 = N * varying_step)
    uint8_t varying_half_steps = 0U;
    // 变化挡当前档位索引 0..2N (0=-A, 2N=+A)
    uint8_t varying_level_index = 0U;
    // 变化挡当前方向: +1 向 +A, -1 向 -A
    int8_t varying_direction = 1;
    // 随机挡: 随机目标更新间隔, s (不低于该轴最低变化间隔)
    float random_interval = TARGT_CAR_RANDOM_INTERVAL_DEFAULT_S;
    // 随机挡: 当前间隔已保持时间, s
    float random_elapsed_time = 0.0f;
    // 随机挡: 当前随机目标速度, 平动 m/s, 转动 rad/s
    float random_target = 0.0f;
    // 随机挡: 平滑后的速度变化率(加速度), rad/s^2
    float random_accel = 0.0f;
    // 随机挡: 伪随机数状态(xorshift32)
    uint32_t random_seed = 0x9E3779B9U;
    // 挡位目标速度输出, 平动 m/s, 转动 rad/s (未经斜坡限制)
    float output = 0.0f;
} targt_car_gear_channel_t;

/**
 * @brief 靶车控制总结构体
 */
typedef struct
{
    // 遥控器对象指针
    crsf_class *crsf = nullptr;

/*------------------------------------靶车整体状态观测量---------------------------------------------*/

    // 当前平动速度, m/s (由平动电机输出轴角速度换算)
    float now_translation_speed = 0.0f;
    // 当前转动角速度, rad/s (电机输出轴反馈角速度已按外置齿轮比 2.603731 折算为靶车转动角速度)
    float now_rotation_speed = 0.0f;

    // 平动电机反馈角速度(滤波后, 靶车方向), rad/s
    float now_translation_omega = 0.0f;
    // 靶车转动角速度(滤波后, 已折算外置齿轮减速比), rad/s
    float now_rotation_omega = 0.0f;

    // 平动转子侧多圈角度(减速前), rad
    float translation_raw_rotor_angle = 0.0f;
    // 平动编码器零点偏移, rad (相对位置 = 原始角 - zero_offset)
    float translation_zero_offset_rad = 0.0f;
    // 平动相对正端限位的编码器位置, 转子侧 rad
    float translation_position_rotor_rad = 0.0f;
    // 平动相对正端限位的直线位置, m (0=正端限位/默认上电端点, -STROKE_M=负端限位)
    float translation_position_m = 0.0f;
    // 平动输出轴力矩反馈与下发指令, Nm
    float translation_torque_feedback_nm = 0.0f;
    float translation_torque_cmd_nm = 0.0f;
    // 平动速度环输出轴角速度误差, rad/s
    float translation_speed_error_radps = 0.0f;
    // 平动速度环积分量, rad
    float translation_speed_integral = 0.0f;
    // 平动位置软限位处理后的目标速度, m/s
    float translation_limited_speed = 0.0f;
    // 平动位置限幅目标速度符号(-1/0/+1), 用于目标反向时清零速度环积分
    int8_t translation_limited_speed_sign = 0;
    // 平动当前是否处于位置软限位减速区(限制积分只允许制动方向)
    bool translation_position_limiting = false;
    // 平动自动往复方向: +1 向正端, -1 向负端 (平动速度只设置幅值, 方向自动往复)
    int8_t translation_travel_direction = -1;
    // 平动编码器角度有效与零点是否已经确定(上电端点直接建立, 撞限位时重新校准确定)
    bool translation_angle_valid = false;
    bool translation_zero_calibrated = false;
    // 平动撞限位零点校准次数(仅撞击限位/堵转校准累加, 上电端点不计入)
    uint32_t translation_zero_cal_count = 0U;
    // 平动硬区撞限位去抖 / 任意位置堵转去抖 / 运动确认与保持 / 零点校准冷却, ms
    uint8_t translation_contact_debounce = 0U;
    uint16_t translation_stall_contact_debounce_ms = 0U;
    uint8_t translation_motion_confirm_ms = 0U;
    uint16_t translation_motion_hold_ms = 0U;
    int8_t translation_motion_sign = 0;
    uint16_t translation_zero_cooldown_ms = 0U;

    // 平动电机存活状态, true 表示在线
    bool translation_alive_status = false;
    // 转动电机存活状态, true 表示在线
    bool rotation_alive_status = false;
    // 平动轴掉线锁存, 该轴掉线后置位; 该轴恢复在线并切回 LOCK/调用解除接口后清除
    bool translation_error_latched = false;
    // 转动轴掉线锁存, 该轴掉线后置位; 该轴恢复在线并切回 LOCK/调用解除接口后清除
    bool rotation_error_latched = false;
    // 靶车错误标志位, true 表示存在电机掉线(任一轴离线或安全守护未就绪)
    bool error_flag = true;
    // 综合掉线锁存标志位, true 表示任一轴存在掉线锁存(各轴输出按自身在线/锁存状态独立判别)
    bool error_latched = false;

/*---------------------------------------靶车整体控制对象------------------------------------------*/

    // 目标平动速度(摇杆给出), m/s
    float target_translation_speed = 0.0f;
    // 目标转动角速度, rad/s
    float target_rotation_speed = 0.0f;

    // 斜坡输出平动速度, m/s
    float slope_translation_speed = 0.0f;
    // 斜坡输出转动角速度, rad/s
    float slope_rotation_speed = 0.0f;

    // 平动速度斜坡对象, m/s
    slope_class slope_translation;
    // 转动角速度斜坡对象, rad/s
    slope_class slope_rotation;

    // 电机反馈速度低通滤波器数组, 下标见 targt_car_axis_e
    low_pass_filter_class lowpass_filter[Targt_Car_Axis_Num];

/*------------------------------------挡位控制(平动/转动独立)-------------------------------------*/

    // 平动挡位通道
    targt_car_gear_channel_t translation_gear;
    // 转动挡位通道
    targt_car_gear_channel_t rotation_gear;

/*------------------------------------电机控制量和测量量---------------------------------------------*/

    // 电机目标角速度(电机输出轴), rad/s, 下标见 targt_car_axis_e; 转动轴已乘外置齿轮比
    float motor_target_omega[Targt_Car_Axis_Num] = {};
    // 电机测量角速度(电机输出轴, 未滤波), rad/s; 转动轴需再除以外置齿轮比得靶车转动角速度
    float motor_now_omega[Targt_Car_Axis_Num] = {};
    // 电机 MOS 温度, ℃
    float motor_mos_temperature[Targt_Car_Axis_Num] = {};
    // 电机线圈温度, ℃
    float motor_rotor_temperature[Targt_Car_Axis_Num] = {};

/*------------------------------------电机对象创建---------------------------------------------*/

    // 平动电机对象
    dm_motor_normal_class translation_motor;
    // 转动电机对象
    dm_motor_normal_class rotation_motor;

/*-------------------------------------靶车控制状态---------------------------------------------*/

    // 当前靶车控制方式
    targt_car_method_e now_method = Targt_Car_Lock_Method;
    // 上一次靶车控制方式
    targt_car_method_e last_method = Targt_Car_Lock_Method;
    // 共享目标控制方式(由 LCD/串口等外部输入设置, 遥控器左拨动开关变化时也会同步更新)
    targt_car_method_e target_method = Targt_Car_Lock_Method;
    // 目标控制方式是否有效, true 表示 now_method 跟随 target_method
    bool target_method_valid = false;

} targt_car_t;

extern targt_car_t targt_car;

/*-------------------------------------对外接口---------------------------------------------*/

void targt_car_init(void);
void targt_car_update_mode(void);
void targt_car_update_measure(void);
void targt_car_whole_remote_control(void);

void targt_car_set_translation_speed(const float &__speed);
void targt_car_set_rotation_speed(const float &__speed);
void targt_car_set_speed(const float &__translation_speed, const float &__rotation_speed);

void targt_car_set_translation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency);
void targt_car_set_rotation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency);
void targt_car_set_translation_varying(const float &__amplitude, const float &__step_time);
void targt_car_set_rotation_varying(const float &__amplitude, const float &__step_time);
void targt_car_set_rotation_random(const float &__amplitude, const float &__interval);
void targt_car_set_translation_gear_speed(const float &__speed);
void targt_car_set_rotation_gear_speed(const float &__speed);
void targt_car_set_translation_gear_frequency(const float &__frequency);
void targt_car_set_rotation_gear_frequency(const float &__frequency);

void targt_car_set_target_method(const targt_car_method_e &__method);
void targt_car_clear_error_latch(void);
void targt_car_whole_auto_control(void);
void targt_car_overall_mobile_control(void);
void targt_car_motor_calculate(void);

extern "C" void car_runing(void *argument);