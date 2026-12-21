/**
 * @file targt_car.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车控制实现
 * @note  平动电机使用传统模式 MIT 力矩控制(Motor_DM_Control_Method_Normal_MIT):
 *        应用层速度 PI 闭环输出力矩(限幅 0.8Nm), 基于转子编码器位置做软限位与停止带限速;
 *        默认上电位置位于端点, 上电首帧直接建立零点并正常运行(不做专门校准),
 *        仅在检测到撞限位/堵转时按撞击端重新判断零点并校准;
 *        转动电机使用传统模式速度控制(Motor_DM_Control_Method_Normal_Omega):
 *        平动电机输出轴角速度 -> 靶车平动线速度; 转动电机输出轴(电机内部减速后)角速度经外置
 *        2.603731 减速齿轮驱动靶车转动自由度, 靶车转动角速度 = 反馈角速度 / 2.603731;
 *        上电默认锁定(目标速度置零); 遥控器左拨动开关与 LCD 屏幕共享目标控制方式,
 *        任一方式均可切换目标控制方式与设置速度, 遥控器在线/离线时屏幕均可正常设置与显示;
 * @date 2026-12-20
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "targt_car.h"
#include <math.h>
#include "bsp_can.h"
#include "basic_math.h"
#include "can_distribution.h"
#include "safe_daemon_process.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// 靶车控制总结构体实例
targt_car_t targt_car;

// 遥控器在线检测分频计数(1ms 控制周期, 100 拍 = 100ms 检查一次)
static uint16_t targt_car_remote_alive_check_div = 0U;

// 遥控器上一次在线状态与左拨动开关位置(边沿检测: 仅在重新上线或开关位置变化时更新目标控制方式)
static bool targt_car_remote_connected_last = false;
static crsf_toggle_e targt_car_remote_toggle_last = (crsf_toggle_e)0;

// 遥控器摇杆速度目标边沿记录: 仅摇杆变化或重新上线时更新共享目标速度,
// 摇杆不动时保留屏幕/其他方式设置的目标速度(后变化者生效)
static bool targt_car_remote_speed_tracking = false;
static float targt_car_remote_last_translation_speed = 0.0f;
static float targt_car_remote_last_rotation_speed = 0.0f;

/*------------------------------------挡位控制辅助函数-------------------------------------------*/

/**
 * @brief 将挡位通道恢复为默认参数配置(停止挡/零速/默认频率与变化/随机状态)
 * @param channel 挡位通道
 * @note  保留该轴固定参数 speed_limit / varying_step / varying_min_step_time;
 *        用于电机离线时保持默认参数配置
 */
static void targt_car_gear_channel_reset_defaults(targt_car_gear_channel_t *channel)
{
    channel->gear = Targt_Car_Gear_Stop;
    channel->speed = 0.0f;
    channel->frequency = 0.1f;
    channel->output = 0.0f;
    channel->varying_step_time = 8.0f;
    channel->varying_elapsed_time = 0.0f;
    channel->varying_half_steps = 0U;
    channel->varying_level_index = 0U;
    channel->varying_direction = 1;
    channel->random_interval = TARGT_CAR_RANDOM_INTERVAL_DEFAULT_S;
    channel->random_elapsed_time = 0.0f;
    channel->random_target = 0.0f;
    channel->random_accel = 0.0f;
    channel->random_seed = 0x9E3779B9U;

    wave_generator_init(&channel->wave, WAVE_SINE, 0.1f, 0.0f, 0.0f);
    wave_generator_disable(&channel->wave);
}

static bool targt_car_gear_channel_is_default(const targt_car_gear_channel_t *channel)
{
    return (channel->gear == Targt_Car_Gear_Stop) &&
           (channel->speed == 0.0f) &&
           (channel->frequency == 0.1f) &&
           (channel->output == 0.0f) &&
           (channel->varying_step_time == 8.0f) &&
           (channel->varying_half_steps == 0U) &&
           (channel->varying_level_index == 0U) &&
           (channel->varying_direction == 1) &&
           (channel->random_interval == TARGT_CAR_RANDOM_INTERVAL_DEFAULT_S) &&
           (channel->random_target == 0.0f) &&
           (channel->random_accel == 0.0f) &&
           (channel->wave.flag.enable == false);
}

/**
 * @brief 初始化挡位通道(默认停止挡, 正弦频率 0.1Hz)
 * @param channel 挡位通道
 * @param __speed_limit 该轴速度/幅值限幅, 平动 m/s, 转动 rad/s
 * @param __varying_step 变化挡固定步进, 平动 0.1m/s, 转动 0.5rad/s
 * @param __varying_min_time 变化挡最低变化间隔时间, s
 */
static void targt_car_gear_channel_init(targt_car_gear_channel_t *channel,
                                        const float &__speed_limit,
                                        const float &__varying_step,
                                        const float &__varying_min_time)
{
    channel->speed_limit = __speed_limit;
    channel->varying_step = __varying_step;
    channel->varying_min_step_time = __varying_min_time;
    targt_car_gear_channel_reset_defaults(channel);
}

static bool targt_car_translation_online(void)
{
    return targt_car.translation_alive_status;
}

static bool targt_car_rotation_online(void)
{
    return targt_car.rotation_alive_status;
}

/**
 * @brief 电机离线轴的安全约束: 目标速度保持 0, 挡位参数保持默认配置
 * @note  平动/转动分别判断, 仅约束离线轴, 在线轴不受影响
 */
static void targt_car_axis_enforce_offline_defaults(void)
{
    if (!targt_car_translation_online())
    {
        targt_car.target_translation_speed = 0.0f;
        if (!targt_car_gear_channel_is_default(&targt_car.translation_gear))
        {
            targt_car_gear_channel_reset_defaults(&targt_car.translation_gear);
        }
    }
    if (!targt_car_rotation_online())
    {
        targt_car.target_rotation_speed = 0.0f;
        if (!targt_car_gear_channel_is_default(&targt_car.rotation_gear))
        {
            targt_car_gear_channel_reset_defaults(&targt_car.rotation_gear);
        }
    }
}

static float targt_car_sanitize_speed(const float &__speed, const float &__limit)
{
    const float safe_speed = basic_math_is_invalid_float(__speed) ? 0.0f : __speed;
    return basic_math_constrain(safe_speed, -__limit, __limit);
}

static float targt_car_sanitize_frequency(const float &__frequency)
{
    if (basic_math_is_invalid_float(__frequency))
    {
        return 0.1f;
    }
    return basic_math_constrain(__frequency, TARGT_CAR_SINE_FREQ_MIN_HZ, TARGT_CAR_SINE_FREQ_MAX_HZ);
}

static float targt_car_sanitize_varying_step_time(const float &__time, const float &__min_time)
{
    const float min_time = basic_math_is_invalid_float(__min_time) ? 0.0f : __min_time;
    if (basic_math_is_invalid_float(__time))
    {
        return (min_time > 8.0f) ? min_time : 8.0f;
    }
    return basic_math_constrain(__time, min_time, 3600.0f);
}

static float targt_car_sanitize_random_interval(const float &__interval, const float &__min_interval)
{
    const float min_interval = basic_math_is_invalid_float(__min_interval) ? 0.0f : __min_interval;
    if (basic_math_is_invalid_float(__interval))
    {
        return basic_math_constrain(TARGT_CAR_RANDOM_INTERVAL_DEFAULT_S, min_interval, TARGT_CAR_RANDOM_INTERVAL_MAX_S);
    }
    return basic_math_constrain(__interval, min_interval, TARGT_CAR_RANDOM_INTERVAL_MAX_S);
}

/**
 * @brief xorshift32 伪随机数, 映射到 [-1, 1)
 * @param seed 随机数状态(非 0)
 * @return [-1, 1) 均匀分布浮点数
 */
static float targt_car_random_unit(uint32_t *seed)
{
    uint32_t x = *seed;
    if (x == 0U)
    {
        x = 0x9E3779B9U;
    }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *seed = x;
    return ((float)(x >> 8) * (2.0f / 16777216.0f)) - 1.0f;
}

static bool targt_car_gear_is_active(const targt_car_gear_channel_t &__channel)
{
    if (__channel.gear == Targt_Car_Gear_Varying)
    {
        return (__channel.varying_half_steps > 0U) && (__channel.speed != 0.0f);
    }
    return (__channel.gear != Targt_Car_Gear_Stop) && (__channel.speed != 0.0f);
}

/**
 * @brief 配置挡位通道; 正弦挡切换时复位并启动波形发生器; 变化挡按幅值与固定步进计算往返档位
 * @param channel 挡位通道
 * @param __gear 挡位模式
 * @param __speed 匀速挡速度 / 正弦挡幅值 / 变化挡最大幅值
 * @param __frequency 正弦挡频率, Hz
 */
static void targt_car_gear_channel_config(targt_car_gear_channel_t *channel,
                                          const targt_car_gear_e &__gear, const float &__speed, const float &__frequency)
{
    const bool gear_changed = (channel->gear != __gear);

    channel->gear = __gear;
    channel->speed = targt_car_sanitize_speed(__speed, channel->speed_limit);
    channel->frequency = targt_car_sanitize_frequency(__frequency);

    if (__gear == Targt_Car_Gear_Varying)
    {
        // 变化挡: 幅值取绝对值, 最大幅值 = half_steps * step, 在 -A 与 +A 之间按间隔时间往返切换
        channel->speed = basic_math_constrain(basic_math_abs(channel->speed), 0.0f, channel->speed_limit);
        const float step = (basic_math_is_invalid_float(channel->varying_step) || (channel->varying_step <= 0.0f))
                               ? 0.1f
                               : channel->varying_step;
        int half_steps = (int)(channel->speed / step + 0.0001f);
        if (half_steps > 120)
        {
            half_steps = 120; // 保证 2*half_steps 不超过 uint8_t 范围
        }
        channel->varying_step_time = targt_car_sanitize_varying_step_time(channel->varying_step_time, channel->varying_min_step_time);
        channel->varying_half_steps = (uint8_t)half_steps;
        channel->speed = (float)half_steps * step; // 幅值按固定步进取整, 实际最大幅值即 N*step
        channel->varying_level_index = 0U;
        channel->varying_direction = 1;
        channel->varying_elapsed_time = 0.0f;
        channel->output = (half_steps > 0) ? -channel->speed : 0.0f;
        wave_generator_disable(&channel->wave);
        return;
    }

    if (__gear == Targt_Car_Gear_Random)
    {
        // 随机挡: 最大幅值取绝对值, 随机目标在 ±幅值内缓慢无规律变化(转动使用)
        channel->speed = basic_math_constrain(basic_math_abs(channel->speed), 0.0f, channel->speed_limit);
        channel->random_interval = targt_car_sanitize_random_interval(channel->random_interval, channel->varying_min_step_time);
        channel->random_elapsed_time = 0.0f;
        channel->random_accel = 0.0f;
        channel->output = 0.0f; // 从 0 缓慢起振, 由限制后的加速度平滑过渡
        // 随机种子混入当前系统节拍与轴限幅, 每次进入随机挡序列不同
        channel->random_seed = 0x9E3779B9U ^ (uint32_t)osKernelGetTickCount() ^
                               (uint32_t)(channel->speed_limit * 1000.0f);
        if (channel->random_seed == 0U)
        {
            channel->random_seed = 0xA5A5A5A5U;
        }
        channel->random_target = targt_car_random_unit(&channel->random_seed) * channel->speed;
        wave_generator_disable(&channel->wave);
        return;
    }

    if (gear_changed)
    {
        channel->varying_half_steps = 0U;
        channel->varying_level_index = 0U;
        channel->varying_direction = 1;
        channel->varying_elapsed_time = 0.0f;
        channel->random_elapsed_time = 0.0f;
        channel->random_target = 0.0f;
        channel->random_accel = 0.0f;

        if (__gear == Targt_Car_Gear_Sine)
        {
            // 重新初始化波形发生器以清除上次正弦挡遗留的平滑状态, 幅值从 0 平滑起振
            wave_generator_init(&channel->wave, WAVE_SINE, channel->frequency, 0.0f, 0.0f);
            // 平动正弦初始相位 π, 输出先从 0 向负方向变化: 默认上电位于正端限位(坐标 0),
            // 先向负方向移动可立即离开限位进入行程内, 避免起始沿正方向顶在正端限位造成堵转/误触发校准;
            // 转动正弦保持 0 初始相位
            if (channel == &targt_car.translation_gear)
            {
                channel->wave.phase = TARGT_CAR_TRANSLATION_SINE_START_PHASE_RAD;
            }
            wave_generator_set_amplitude(&channel->wave, channel->speed);
            wave_generator_reset(&channel->wave);
            wave_generator_enable(&channel->wave);
        }
        else
        {
            wave_generator_disable(&channel->wave);
        }
    }
    else if (__gear == Targt_Car_Gear_Sine)
    {
        // 同挡位参数更新: 保留相位, 由 wave_generator 参数平滑过渡
        wave_generator_set_frequency(&channel->wave, channel->frequency);
        wave_generator_set_amplitude(&channel->wave, channel->speed);
    }
}

/**
 * @brief 挡位通道单周期计算(1ms), 仅给出目标速度
 * @note  匀速挡: 恒定速度; 正弦挡: 仓库 wave_generator 输出正弦波;
 *        变化挡: 在 -A 与 +A 之间按固定步进和设定间隔时间往返切换(三角阶梯变化);
 *        目标速度的变化率由仓库斜坡函数 slope_class 限制
 */
static void targt_car_gear_channel_update(targt_car_gear_channel_t *channel)
{
    switch (channel->gear)
    {
        case Targt_Car_Gear_Constant:
            channel->output = channel->speed;
            break;

        case Targt_Car_Gear_Sine:
            // 波形发生器未使能(例如外部直接改写挡位)时安全输出 0, 避免沿用旧波形值
            channel->output = channel->wave.flag.enable ? wave_generator_calc(&channel->wave) : 0.0f;
            break;

        case Targt_Car_Gear_Varying:
        {
            const float step = (basic_math_is_invalid_float(channel->varying_step) || (channel->varying_step <= 0.0f))
                                   ? 0.1f
                                   : channel->varying_step;
            const float raw_amplitude = basic_math_is_invalid_float(channel->speed) ? 0.0f : basic_math_abs(channel->speed);
            const float amplitude = basic_math_constrain(raw_amplitude, 0.0f, channel->speed_limit);
            int half_steps = (int)(amplitude / step + 0.0001f);
            if (half_steps > 120)
            {
                half_steps = 120;
            }
            if (half_steps <= 0)
            {
                channel->varying_half_steps = 0U;
                channel->varying_level_index = 0U;
                channel->varying_direction = 1;
                channel->varying_elapsed_time = 0.0f;
                channel->output = 0.0f;
                break;
            }
            if (channel->varying_half_steps != (uint8_t)half_steps)
            {
                // 外部直接修改幅值后重新从 -A 开始
                channel->varying_half_steps = (uint8_t)half_steps;
                channel->varying_level_index = 0U;
                channel->varying_direction = 1;
                channel->varying_elapsed_time = 0.0f;
            }
            const uint8_t max_index = (uint8_t)(2U * channel->varying_half_steps);
            if (channel->varying_level_index > max_index)
            {
                channel->varying_level_index = max_index;
                channel->varying_direction = -1;
            }
            if ((channel->varying_direction != 1) && (channel->varying_direction != -1))
            {
                channel->varying_direction = 1;
            }
            const float step_time = targt_car_sanitize_varying_step_time(channel->varying_step_time, channel->varying_min_step_time);
            channel->varying_step_time = step_time;
            if (basic_math_is_invalid_float(channel->varying_elapsed_time) || (channel->varying_elapsed_time < 0.0f))
            {
                channel->varying_elapsed_time = 0.0f;
            }
            channel->varying_elapsed_time += 0.001f;
            if (channel->varying_elapsed_time >= step_time)
            {
                channel->varying_elapsed_time = 0.0f;
                int next = (int)channel->varying_level_index + (int)channel->varying_direction;
                if (next > (int)max_index)
                {
                    channel->varying_direction = -1;
                    next = (int)max_index - 1;
                }
                else if (next < 0)
                {
                    channel->varying_direction = 1;
                    next = 1;
                }
                if (next < 0)
                {
                    next = 0;
                }
                channel->varying_level_index = (uint8_t)next;
            }
            const float varying_amplitude = (float)channel->varying_half_steps * step;
            channel->output = -varying_amplitude + (float)channel->varying_level_index * step;
            break;
        }

        case Targt_Car_Gear_Random:
        {
            // 随机挡: 在 ±最大幅值内无规律缓慢变化; 每 random_interval 更新随机目标,
            // 速度变化率受最大加速度限制并做一阶平滑, 输出连续无突变, 避免力矩冲击
            const float raw_amplitude = basic_math_is_invalid_float(channel->speed) ? 0.0f : basic_math_abs(channel->speed);
            const float amplitude = basic_math_constrain(raw_amplitude, 0.0f, channel->speed_limit);
            if (amplitude <= 0.0f)
            {
                channel->random_elapsed_time = 0.0f;
                channel->random_target = 0.0f;
                channel->random_accel = 0.0f;
                channel->output = 0.0f;
                break;
            }
            const float interval = targt_car_sanitize_random_interval(channel->random_interval, channel->varying_min_step_time);
            channel->random_interval = interval;
            if (basic_math_is_invalid_float(channel->random_elapsed_time) || (channel->random_elapsed_time < 0.0f))
            {
                channel->random_elapsed_time = 0.0f;
            }
            if (basic_math_is_invalid_float(channel->random_target))
            {
                channel->random_target = 0.0f;
            }
            channel->random_target = basic_math_constrain(channel->random_target, -amplitude, amplitude);
            channel->random_elapsed_time += 0.001f;
            if (channel->random_elapsed_time >= interval)
            {
                channel->random_elapsed_time = 0.0f;
                float next_target = targt_car_random_unit(&channel->random_seed) * amplitude;
                if (basic_math_abs(next_target - channel->random_target) < (0.1f * amplitude))
                {
                    // 避免连续随机目标几乎相同, 保持无规律变化; 上一目标接近 0 时改取 ±0.5A
                    if (basic_math_abs(channel->random_target) < (0.1f * amplitude))
                    {
                        next_target = (next_target >= 0.0f) ? (0.5f * amplitude) : (-0.5f * amplitude);
                    }
                    else
                    {
                        next_target = -channel->random_target;
                    }
                }
                channel->random_target = basic_math_constrain(next_target, -amplitude, amplitude);
            }
            if (basic_math_is_invalid_float(channel->output))
            {
                channel->output = 0.0f;
            }
            if (basic_math_is_invalid_float(channel->random_accel))
            {
                channel->random_accel = 0.0f;
            }
            const float desired_accel = basic_math_constrain(
                (channel->random_target - channel->output) / TARGT_CAR_RANDOM_APPROACH_TIME_S,
                -TARGT_CAR_RANDOM_MAX_ACCEL_RADPS2,
                TARGT_CAR_RANDOM_MAX_ACCEL_RADPS2);
            const float accel_alpha = 0.001f / TARGT_CAR_RANDOM_ACCEL_TAU_S;
            channel->random_accel += (desired_accel - channel->random_accel) * accel_alpha;
            channel->output += channel->random_accel * 0.001f;
            channel->output = basic_math_constrain(channel->output, -amplitude, amplitude);
            break;
        }

        case Targt_Car_Gear_Stop:
        default:
            channel->output = 0.0f;
            break;
    }

    // 数值安全: 防止波形/外部配置产生 NaN/Inf 污染下游斜坡
    if (basic_math_is_invalid_float(channel->output))
    {
        channel->output = 0.0f;
    }
    channel->output = basic_math_constrain(channel->output, -channel->speed_limit, channel->speed_limit);
}

/*------------------------------------平动MIT力矩闭环辅助函数-------------------------------------------*/

static bool targt_car_translation_output_enabled(void)
{
    return targt_car.translation_alive_status && !targt_car.translation_error_latched;
}

/**
 * @brief 复位平动速度环状态(离线/掉线锁存/无编码器数据时调用)
 */
static void targt_car_translation_controller_reset(void)
{
    targt_car.translation_speed_error_radps = 0.0f;
    targt_car.translation_speed_integral = 0.0f;
    targt_car.translation_limited_speed = 0.0f;
    targt_car.translation_limited_speed_sign = 0;
    targt_car.translation_position_limiting = false;
    targt_car.translation_torque_cmd_nm = 0.0f;
    targt_car.motor_target_omega[Targt_Car_Axis_Translation] = 0.0f;
}

/**
 * @brief 撞限位后按当前编码器与力矩反馈方向重设零点
 * @param end_sign +1=正端限位(坐标 0), -1=负端限位(坐标 -总行程)
 */
static void targt_car_translation_apply_zero_calibration(const int8_t end_sign)
{
    if (end_sign > 0)
    {
        targt_car.translation_zero_offset_rad = targt_car.translation_raw_rotor_angle;
    }
    else
    {
        targt_car.translation_zero_offset_rad =
            targt_car.translation_raw_rotor_angle + TARGT_CAR_TRANSLATION_STROKE_ROTOR_RAD;
    }
    targt_car.translation_position_rotor_rad =
        targt_car.translation_raw_rotor_angle - targt_car.translation_zero_offset_rad;
    targt_car.translation_position_m =
        targt_car.translation_position_rotor_rad /
        TARGT_CAR_TRANSLATION_GEAR_RATIO * TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M;

    targt_car.translation_zero_calibrated = true;
    targt_car.translation_zero_cal_count++;
    targt_car.translation_zero_cooldown_ms = TARGT_CAR_TRANSLATION_ZERO_COOLDOWN_MS;
    targt_car.translation_contact_debounce = 0U;
    targt_car.translation_stall_contact_debounce_ms = 0U;
    targt_car.translation_motion_confirm_ms = 0U;
    targt_car.translation_motion_hold_ms = 0U;
    targt_car.translation_motion_sign = 0;
    targt_car.translation_speed_integral = 0.0f;
    targt_car.translation_torque_cmd_nm = 0.0f;
}

/**
 * @brief 平动撞限位检测与零点判断/校准
 * @note  只在检测到撞击限位/堵转时执行零点判断与校准(上电端点零点不计入校准次数):
 *        1) 两端硬限位区(0.01m)内: 力矩反馈达标且速度停滞持续 3ms 即校准到该端;
 *        2) 任意位置(坐标偏差/上电不在端点/中途受阻): 推动方向(需有足够推动指令)力矩反馈达到阈值
 *           且速度停滞, 已确认同向有效运动史时去抖 20ms, 否则去抖 800ms,
 *           按撞击/力矩方向判断端点并重设零点;
 *        运动史需连续 10ms 超过运动阈值(1.5rad/s)才确认, 避免正弦过零/静止低转矩起步误判撞限位
 */
static void targt_car_translation_contact_update(void)
{
    if (targt_car.translation_zero_cooldown_ms > 0U)
    {
        targt_car.translation_zero_cooldown_ms--;
    }

    if (!targt_car_translation_output_enabled() || !targt_car.translation_angle_valid)
    {
        targt_car.translation_contact_debounce = 0U;
        targt_car.translation_stall_contact_debounce_ms = 0U;
        targt_car.translation_motion_confirm_ms = 0U;
        targt_car.translation_motion_hold_ms = 0U;
        targt_car.translation_motion_sign = 0;
        return;
    }

    const float torque = targt_car.translation_torque_feedback_nm;
    const float omega = targt_car.now_translation_omega;
    // 速度停滞必须双向绝对值都低于阈值: 反向减速穿过零速区时不能误判为撞限位
    const bool omega_stalled = (basic_math_abs(omega) <= TARGT_CAR_TRANSLATION_CONTACT_OMEGA_RADPS);

    // 运动史: 只有连续超过运动阈值才确认有效运动方向(过滤静止/低速/回差小抖动),
    // 用于区分"运动中撞限位"与"静止顶住限位"
    if (basic_math_abs(omega) > TARGT_CAR_TRANSLATION_MOTION_OMEGA_RADPS)
    {
        if (targt_car.translation_motion_confirm_ms < 255U)
        {
            targt_car.translation_motion_confirm_ms++;
        }
        if (targt_car.translation_motion_confirm_ms >= TARGT_CAR_TRANSLATION_MOTION_CONFIRM_MS)
        {
            targt_car.translation_motion_hold_ms = TARGT_CAR_TRANSLATION_MOTION_HOLD_MS;
            targt_car.translation_motion_sign = (omega > 0.0f) ? (int8_t)1 : (int8_t)-1;
        }
    }
    else
    {
        targt_car.translation_motion_confirm_ms = 0U;
        if (targt_car.translation_motion_hold_ms > 0U)
        {
            targt_car.translation_motion_hold_ms--;
            if (targt_car.translation_motion_hold_ms == 0U)
            {
                targt_car.translation_motion_sign = 0;
            }
        }
    }

    const float limited_speed = targt_car.translation_limited_speed;

    // 1) 两端硬限位区检测: 力矩反馈达标且速度停滞即按所在端校准
    const float position = targt_car.translation_position_m;
    const bool positive_zone = (position >= -TARGT_CAR_TRANSLATION_HARD_LIMIT_ZONE_M);
    const bool negative_zone = (position <=
                                (-TARGT_CAR_TRANSLATION_STROKE_M + TARGT_CAR_TRANSLATION_HARD_LIMIT_ZONE_M));
    const bool positive_contact = positive_zone &&
                                  (torque >= TARGT_CAR_TRANSLATION_CONTACT_TORQUE_NM) &&
                                  omega_stalled;
    const bool negative_contact = negative_zone &&
                                  (torque <= -TARGT_CAR_TRANSLATION_CONTACT_TORQUE_NM) &&
                                  omega_stalled;

    if ((targt_car.translation_zero_cooldown_ms == 0U) && (positive_contact || negative_contact))
    {
        if (targt_car.translation_contact_debounce < 255U)
        {
            targt_car.translation_contact_debounce++;
        }
        if (targt_car.translation_contact_debounce >= TARGT_CAR_TRANSLATION_CONTACT_DEBOUNCE_MS)
        {
            targt_car_translation_apply_zero_calibration(positive_contact ? (int8_t)1 : (int8_t)-1);
            return;
        }
    }
    else
    {
        targt_car.translation_contact_debounce = 0U;
    }

    // 2) 任意位置撞限位/堵转检测(坐标存在偏差或上电不在端点时也能按撞击端校准零点)
    const bool pushing_positive = (limited_speed > TARGT_CAR_TRANSLATION_STALL_CONTACT_MIN_SPEED_MPS);
    const bool pushing_negative = (limited_speed < -TARGT_CAR_TRANSLATION_STALL_CONTACT_MIN_SPEED_MPS);
    const bool torque_pushing_positive = pushing_positive &&
                                         (torque >= TARGT_CAR_TRANSLATION_STALL_CONTACT_TORQUE_NM) &&
                                         omega_stalled;
    const bool torque_pushing_negative = pushing_negative &&
                                         (torque <= -TARGT_CAR_TRANSLATION_STALL_CONTACT_TORQUE_NM) &&
                                         omega_stalled;
    const bool stall_pushing = torque_pushing_positive || torque_pushing_negative;
    const int8_t push_sign = torque_pushing_positive ? (int8_t)1 : (int8_t)-1;
    const bool same_direction_history = (targt_car.translation_motion_hold_ms > 0U) &&
                                        (targt_car.translation_motion_sign == push_sign);

    if ((targt_car.translation_zero_cooldown_ms == 0U) && stall_pushing)
    {
        if (targt_car.translation_stall_contact_debounce_ms < 0xFFFFU)
        {
            targt_car.translation_stall_contact_debounce_ms++;
        }
        const uint16_t debounce_limit = same_direction_history
                                            ? TARGT_CAR_TRANSLATION_STALL_CONTACT_MOVING_MS
                                            : TARGT_CAR_TRANSLATION_STALL_CONTACT_START_MS;
        if (targt_car.translation_stall_contact_debounce_ms >= debounce_limit)
        {
            targt_car_translation_apply_zero_calibration(push_sign);
            return;
        }
    }
    else
    {
        targt_car.translation_stall_contact_debounce_ms = 0U;
    }
}

/**
 * @brief 平动位置软限位限速
 * @param target_speed 斜坡规划后的目标平动速度, m/s
 * @return 经软限位限速后的目标速度, m/s (距软限位停止带内置 0)
 */
static float targt_car_translation_limit_speed(const float target_speed)
{
    if (basic_math_is_invalid_float(target_speed) || !targt_car.translation_angle_valid ||
        basic_math_is_invalid_float(targt_car.translation_position_m))
    {
        return 0.0f;
    }

    float limited = basic_math_constrain(target_speed,
                                         -TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
                                         TARGT_CAR_TRANSLATION_SPEED_MAX_MPS);

    const float soft_min = -TARGT_CAR_TRANSLATION_STROKE_M + TARGT_CAR_TRANSLATION_SOFT_LIMIT_MARGIN_M;
    const float soft_max = -TARGT_CAR_TRANSLATION_SOFT_LIMIT_MARGIN_M;
    const float position = targt_car.translation_position_m;

    // 朝限位方向运动时按规划减速度的制动曲线限速: v_allow = sqrt(2*a_plan*可用距离),
    // 保证高速时提前减速; 进入停止带/低于最小速度后目标置0, 由速度环主动制动
    if (limited > 0.0f)
    {
        const float usable_distance =
            (soft_max - position) - TARGT_CAR_TRANSLATION_POSITION_STOP_BAND_M;
        float allow = (usable_distance > 0.0f)
                          ? sqrtf(2.0f * TARGT_CAR_TRANSLATION_POSITION_PLAN_DECEL_MPS2 * usable_distance)
                          : 0.0f;
        allow = basic_math_constrain(allow, 0.0f, TARGT_CAR_TRANSLATION_SPEED_MAX_MPS);
        if (allow <= TARGT_CAR_TRANSLATION_POSITION_MIN_SPEED_MPS + 0.0005f)
        {
            allow = 0.0f;
        }
        if (limited > allow)
        {
            limited = allow;
        }
    }
    else if (limited < 0.0f)
    {
        const float usable_distance =
            (position - soft_min) - TARGT_CAR_TRANSLATION_POSITION_STOP_BAND_M;
        float allow = (usable_distance > 0.0f)
                          ? sqrtf(2.0f * TARGT_CAR_TRANSLATION_POSITION_PLAN_DECEL_MPS2 * usable_distance)
                          : 0.0f;
        allow = basic_math_constrain(allow, 0.0f, TARGT_CAR_TRANSLATION_SPEED_MAX_MPS);
        if (allow <= TARGT_CAR_TRANSLATION_POSITION_MIN_SPEED_MPS + 0.0005f)
        {
            allow = 0.0f;
        }
        if (limited < -allow)
        {
            limited = -allow;
        }
    }

    return limited;
}

/**
 * @brief 平动速度 PI 闭环: 目标平动速度 -> 输出轴目标角速度 -> 力矩指令
 * @note  位置软限位先修正目标速度; 力矩指令限幅 0.8Nm; 零目标近停时切零力矩防爬行
 */
static void targt_car_translation_control_update(void)
{
    if (!targt_car_translation_output_enabled() || !targt_car.translation_angle_valid)
    {
        targt_car_translation_controller_reset();
        return;
    }

    const float limited_speed = targt_car_translation_limit_speed(targt_car.slope_translation_speed);
    targt_car.translation_limited_speed = limited_speed;

    // 目标方向变化(含反向/进入停止带)时清零积分, 避免旧积分残留继续向原方向顶力矩
    int8_t limited_sign = 0;
    if (limited_speed > 0.001f)
    {
        limited_sign = 1;
    }
    else if (limited_speed < -0.001f)
    {
        limited_sign = -1;
    }
    if (limited_sign != targt_car.translation_limited_speed_sign)
    {
        targt_car.translation_speed_integral = 0.0f;
        targt_car.translation_limited_speed_sign = limited_sign;
    }

    // 位置限速生效时不允许积分项继续向运动方向顶力矩(只保留制动方向积分),
    // 否则加减速阶段积累的积分会在限位前阻碍制动, 造成高速冲限位
    const bool position_limiting =
        ((targt_car.slope_translation_speed > 0.001f) && (limited_speed < targt_car.slope_translation_speed - 0.0005f)) ||
        ((targt_car.slope_translation_speed < -0.001f) && (limited_speed > targt_car.slope_translation_speed + 0.0005f));
    targt_car.translation_position_limiting = position_limiting;
    if (position_limiting)
    {
        if (((limited_speed > 0.0f) && (targt_car.translation_speed_integral > 0.0f)) ||
            ((limited_speed < 0.0f) && (targt_car.translation_speed_integral < 0.0f)))
        {
            targt_car.translation_speed_integral = 0.0f;
        }
    }

    float omega_ref = limited_speed / TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M;
    if (basic_math_is_invalid_float(omega_ref))
    {
        omega_ref = 0.0f;
    }
    omega_ref = basic_math_constrain(omega_ref,
                                     -TARGT_CAR_MOTOR_OMEGA_MAX_RADPS,
                                     TARGT_CAR_MOTOR_OMEGA_MAX_RADPS);
    targt_car.motor_target_omega[Targt_Car_Axis_Translation] = omega_ref;

    float omega_feedback = targt_car.now_translation_omega;
    if (basic_math_is_invalid_float(omega_feedback))
    {
        omega_feedback = 0.0f;
    }

    const float error = omega_ref - omega_feedback;
    targt_car.translation_speed_error_radps = error;

    float torque_cmd = 0.0f;
    const bool near_stop_zero_target =
        (basic_math_abs(limited_speed) < 0.001f) &&
        (basic_math_abs(omega_feedback) < TARGT_CAR_TRANSLATION_STOP_OMEGA_RADPS);
    const bool near_limit_stalled =
        targt_car.translation_position_limiting &&
        (basic_math_abs(limited_speed) <= TARGT_CAR_TRANSLATION_POSITION_STOP_CUT_SPEED_MPS) &&
        (basic_math_abs(omega_feedback) < TARGT_CAR_TRANSLATION_STOP_OMEGA_RADPS);
    if (near_stop_zero_target || near_limit_stalled)
    {
        // 目标为零或限位减速区近停: 撤销积分并输出零力矩, 避免静止时持续顶转矩或爬行
        targt_car.translation_speed_integral = 0.0f;
    }
    else
    {
        const float dt = 0.001f;
        const float integral_limit = TARGT_CAR_TRANSLATION_SPEED_I_MAX_NM / TARGT_CAR_TRANSLATION_SPEED_KI;
        float integral_candidate = targt_car.translation_speed_integral + error * dt;
        const float trial_torque =
            TARGT_CAR_TRANSLATION_SPEED_KP * error + TARGT_CAR_TRANSLATION_SPEED_KI * integral_candidate;

        // 抗积分饱和: 已饱和且误差继续同向时停止积分
        if (((trial_torque > TARGT_CAR_TRANSLATION_TORQUE_LIMIT_NM) && (error > 0.0f)) ||
            ((trial_torque < -TARGT_CAR_TRANSLATION_TORQUE_LIMIT_NM) && (error < 0.0f)))
        {
            integral_candidate = targt_car.translation_speed_integral;
        }
        integral_candidate = basic_math_constrain(integral_candidate, -integral_limit, integral_limit);
        if (basic_math_is_invalid_float(integral_candidate))
        {
            integral_candidate = 0.0f;
        }
        targt_car.translation_speed_integral = integral_candidate;

        torque_cmd = TARGT_CAR_TRANSLATION_SPEED_KP * error +
                     TARGT_CAR_TRANSLATION_SPEED_KI * targt_car.translation_speed_integral;
        torque_cmd = basic_math_constrain(torque_cmd,
                                          -TARGT_CAR_TRANSLATION_TORQUE_LIMIT_NM,
                                          TARGT_CAR_TRANSLATION_TORQUE_LIMIT_NM);
    }

    if (basic_math_is_invalid_float(torque_cmd))
    {
        torque_cmd = 0.0f;
        targt_car.translation_speed_integral = 0.0f;
    }
    targt_car.translation_torque_cmd_nm = torque_cmd;
}

/*------------------------------------靶车电机CAN接收对象(注册到统一分发层)-------------------------------------------*/

static void targt_car_translation_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    targt_car.translation_motor.can_rx_callback(); // CAN1 0x11
}

static void targt_car_rotation_motor_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    targt_car.rotation_motor.can_rx_callback(); // CAN1 0x12
}

/**
 * @brief 初始化/复位平动速度斜坡状态(输出清零)
 */
static void targt_car_translation_slope_reset(void)
{
    targt_car.slope_translation = slope_class();
    targt_car.slope_translation.init(TARGT_CAR_TRANSLATION_RAMP_ACCEL_MPS2 * 0.001f,
                                     TARGT_CAR_TRANSLATION_RAMP_DECEL_MPS2 * 0.001f,
                                     Slope_First_TARGET);
    targt_car.slope_translation_speed = 0.0f;
}

/**
 * @brief 初始化速度斜坡状态(仅用于上电初始化, 输出清零)
 * @note  斜坡对象无对外复位接口, 通过重新构造并初始化复位内部规划量;
 *        运行中模式切换不可重置斜坡输出, 否则会造成速度阶跃和力矩冲击
 */
static void targt_car_slope_init(void)
{
    targt_car_translation_slope_reset();
    targt_car.slope_rotation = slope_class();
    // 转动斜坡按靶车侧角加速度 0.8 rad/s² 加速、0.4 rad/s² 减速/急停(1ms 步长=rad/s²×0.001),
    // 反向时先平缓降到 0 再平缓反向加速, 急停/LOCK 按 0.4 rad/s² 慢慢减速停下, 降低力矩冲击
    targt_car.slope_rotation.init(TARGT_CAR_ROTATION_RAMP_ACCEL_RADPS2 * 0.001f,
                                  TARGT_CAR_ROTATION_RAMP_DECEL_RADPS2 * 0.001f,
                                  Slope_First_TARGET);
    targt_car.slope_rotation_speed = 0.0f;
}

/**
 * @brief 靶车初始化函数
 * @note  初始化电机对象、斜坡、滤波器、CAN 接收回调与安全守护进程注册
 */
void targt_car_init(void)
{
    // 1. 绑定遥控器对象
    targt_car.crsf = &crsf;

    // 2. 初始化电机参数
    //    平动: MIT 力矩模式, 应用层自闭环速度环/位置软限位, 力矩指令在应用层限幅 0.8Nm
    //    转动: 传统模式速度控制, 驱动内部自动将发送 ID 偏移为 CAN_TX_ID + 0x200
    //    量程参数必须与 DM 上位机配置的 PMAX/VMAX/TMAX 保持一致: PMAX=3.1415926rad, VMAX=45rad/s, TMAX=18Nm
    targt_car.translation_motor.init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_MIT, 3.1415926f, 45.0f, 18.0f); // 平动电机
    targt_car.translation_motor.set_control_angle(0.0f);
    targt_car.translation_motor.set_control_omega(0.0f);
    targt_car.translation_motor.set_control_torque(0.0f);
    targt_car.translation_motor.set_k_p(0.0f);
    targt_car.translation_motor.set_k_d(0.0f);
    targt_car.rotation_motor.init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 45.0f, 18.0f);    // 转动电机

    // 3. 初始化速度斜坡(目标值优先, 无需外部反馈参与规划, 起停平滑)
    targt_car_slope_init();

    // 4. 初始化电机反馈速度低通滤波器(一阶IIR, 截止频率 50Hz, 采样周期 1ms)
    for (uint8_t i = 0; i < Targt_Car_Axis_Num; i++)
    {
        targt_car.lowpass_filter[i].init(50.0f, 0.001f);
    }

    // 5. 初始化状态量
    targt_car.now_translation_speed = 0.0f;
    targt_car.now_rotation_speed = 0.0f;
    targt_car.now_translation_omega = 0.0f;
    targt_car.now_rotation_omega = 0.0f;
    targt_car.target_translation_speed = 0.0f;
    targt_car.target_rotation_speed = 0.0f;
    targt_car.translation_alive_status = false;
    targt_car.rotation_alive_status = false;
    targt_car.translation_error_latched = false;
    targt_car.rotation_error_latched = false;
    targt_car.error_flag = true;
    targt_car.error_latched = false;

    // 平动编码器/力矩闭环/位置软限位状态复位(默认上电位置位于端点,
    // 首帧编码器直接作为正端零点基准并正常运行, 撞限位时再按撞击端重新校准)
    targt_car.translation_raw_rotor_angle = 0.0f;
    targt_car.translation_zero_offset_rad = 0.0f;
    targt_car.translation_position_rotor_rad = 0.0f;
    targt_car.translation_position_m = 0.0f;
    targt_car.translation_torque_feedback_nm = 0.0f;
    targt_car.translation_torque_cmd_nm = 0.0f;
    targt_car.translation_speed_error_radps = 0.0f;
    targt_car.translation_speed_integral = 0.0f;
    targt_car.translation_limited_speed = 0.0f;
    targt_car.translation_limited_speed_sign = 0;
    targt_car.translation_position_limiting = false;
    targt_car.translation_travel_direction = -1;
    targt_car.translation_angle_valid = false;
    targt_car.translation_zero_calibrated = false;
    targt_car.translation_zero_cal_count = 0U;
    targt_car.translation_contact_debounce = 0U;
    targt_car.translation_stall_contact_debounce_ms = 0U;
    targt_car.translation_motion_confirm_ms = 0U;
    targt_car.translation_motion_hold_ms = 0U;
    targt_car.translation_motion_sign = 0;
    targt_car.translation_zero_cooldown_ms = 0U;

    // 初始化平动/转动挡位通道(默认停止挡, 正弦频率 0.1Hz)
    // 变化挡: 平动固定步进 0.1m/s、最低间隔 4s; 转动固定步进 0.5rad/s、最低间隔 5s
    targt_car_gear_channel_init(&targt_car.translation_gear, 1.8f,
                                TARGT_CAR_TRANSLATION_VARYING_STEP, TARGT_CAR_TRANSLATION_VARYING_MIN_TIME);
    targt_car_gear_channel_init(&targt_car.rotation_gear, 8.0f,
                                TARGT_CAR_ROTATION_VARYING_STEP, TARGT_CAR_ROTATION_VARYING_MIN_TIME);

    for (uint8_t i = 0; i < Targt_Car_Axis_Num; i++)
    {
        targt_car.motor_target_omega[i] = 0.0f;
        targt_car.motor_now_omega[i] = 0.0f;
        targt_car.motor_mos_temperature[i] = 0.0f;
        targt_car.motor_rotor_temperature[i] = 0.0f;
    }

    // 6. 上电默认锁定模式, 目标速度保持为0; 目标控制方式默认锁定且未被外部输入设置
    targt_car.now_method = Targt_Car_Lock_Method;
    targt_car.last_method = Targt_Car_Lock_Method;
    targt_car.target_method = Targt_Car_Lock_Method;
    targt_car.target_method_valid = false;
    targt_car_remote_alive_check_div = 0U;
    targt_car_remote_connected_last = false;
    targt_car_remote_toggle_last = (crsf_toggle_e)0;
    targt_car_remote_speed_tracking = false;
    targt_car_remote_last_translation_speed = 0.0f;
    targt_car_remote_last_rotation_speed = 0.0f;

    // 7. 注册CAN接收回调函数到统一分发层
    can_distribution_register(1, 0x11, targt_car_translation_motor_rx_client);
    can_distribution_register(1, 0x12, targt_car_rotation_motor_rx_client);

    // 8. 注册电机离线检测回调函数到安全守护进程
    SAFE_DAEMON_PROCESS_REGISTER("targt_car_translation_motor", targt_car.translation_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
    SAFE_DAEMON_PROCESS_REGISTER("targt_car_rotation_motor", targt_car.rotation_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS);
}

/**
 * @brief 将遥控器左拨动开关稳定位置转换为控制方式
 * @param toggle 左拨动开关事件(仅稳定位置有效, 过渡状态返回 false)
 * @param method 输出控制方式
 * @return true=转换成功; false=过渡状态/未知
 */
static bool targt_car_remote_toggle_to_method(crsf_toggle_e toggle, targt_car_method_e *method)
{
    switch (toggle)
    {
        case CRSF_SWITCH_DOWN:
        case CRSF_SWITCH_UP:
            *method = Targt_Car_Lock_Method;
            return true;

        case CRSF_SWITCH_MID:
            *method = Targt_Car_Manual_Method;
            return true;

        default:
            return false;
    }
}

/**
 * @brief 更新靶车控制方式
 * @note  控制方式仲裁模型(遥控器/LCD/后续其他方式共享目标控制方式, 相互独立又相互影响):
 *        1) 遥控器重新上线或左拨动开关位置变化时, 按开关位置更新共享目标控制方式
 *           (下=锁定, 中=手动, 上=锁定), 此变化会同步刷新 LCD 显示;
 *        2) 遥控器在线且开关位置未变化时, 不重复覆盖目标控制方式, LCD/其他外部接口
 *           通过 targt_car_set_target_method() 设置的新的目标控制方式立即生效;
 *        3) 遥控器离线时, 已设置目标控制方式时按目标控制方式运行;
 *           未设置时, 挡位配置或速度接口给出非零目标后进入程序自动挡位模式,
 *           否则保持当前方式(上电默认锁定)。
 */
void targt_car_update_mode(void)
{
    if (targt_car.crsf == nullptr)
    {
        targt_car.now_method = targt_car.target_method_valid ? targt_car.target_method : Targt_Car_Lock_Method;
        return;
    }

    // 遥控器连接状态由 crsf_class::crsf_alive_check() 维护(比较帧计数窗口)
    // 控制周期 1ms, 每 100 拍检查一次, 与 CRSF 帧率 > 10Hz 匹配且避免过频误判离线
    if (targt_car_remote_alive_check_div == 0U)
    {
        targt_car.crsf->crsf_alive_check();
    }
    targt_car_remote_alive_check_div = (uint16_t)((targt_car_remote_alive_check_div + 1U) % 100U);

    if (targt_car.crsf->get_connection_status() == CRSF_STATUS_CONNECTED)
    {
        // 遥控器在线: 仅在开关位置变化(或重新上线)时更新目标控制方式,
        // 开关不动时允许 LCD/其他外部接口改写目标控制方式, 两种方式互不阻塞
        targt_car_method_e rc_method = Targt_Car_Lock_Method;
        const crsf_toggle_e rc_toggle = targt_car.crsf->get_left_toggle();
        if (targt_car_remote_toggle_to_method(rc_toggle, &rc_method) &&
            (!targt_car_remote_connected_last || (rc_toggle != targt_car_remote_toggle_last)))
        {
            targt_car_set_target_method(rc_method);
            targt_car_remote_toggle_last = rc_toggle;
        }
        targt_car_remote_connected_last = true;

        // 目标控制方式有效时作为当前控制方式; 尚未取得有效开关位置时保持锁定
        targt_car.now_method = targt_car.target_method_valid ? targt_car.target_method : Targt_Car_Lock_Method;
        return;
    }

    // 遥控器离线: 清空开关与摇杆速度记录, 下次上线重新按开关位置/摇杆值同步
    targt_car_remote_connected_last = false;
    targt_car_remote_toggle_last = (crsf_toggle_e)0;
    targt_car_remote_speed_tracking = false;

    // 已设置目标控制方式(LCD/其他外部接口)时, 直接按目标控制方式运行
    if (targt_car.target_method_valid)
    {
        targt_car.now_method = targt_car.target_method;
        return;
    }

    // 未设置目标控制方式: 挡位配置给出非零目标时进入程序自动挡位模式, 否则保持当前方式(上电默认锁定)
    if (targt_car_gear_is_active(targt_car.translation_gear) ||
        targt_car_gear_is_active(targt_car.rotation_gear))
    {
        targt_car.now_method = Targt_Car_Pro_Auto_Method;
    }
}

/**
 * @brief 更新靶车测量值
 * @note  读取两电机反馈角速度并滤波, 换算为靶车平动速度(m/s)与转动角速度(rad/s)
 */
void targt_car_update_measure(void)
{
    // 更新电机存活状态(离线检测统一由安全守护进程维护, 不再直接读取驱动状态)
    // 启动静默期/首轮评估完成前视为离线(避免未检测前被当作在线进行配置)
    const bool daemon_ready = (safe_daemon_process_is_ready() != 0U);
    targt_car.translation_alive_status = daemon_ready && (safe_daemon_process_is_online(&targt_car.translation_motor) != 0U);
    targt_car.rotation_alive_status = daemon_ready && (safe_daemon_process_is_online(&targt_car.rotation_motor) != 0U);
    // 启动静默期/首轮评估完成前 error_flag 保持 true, 且存活状态为 false, 保证上电目标速度为 0
    targt_car.error_flag = (!daemon_ready) || (!targt_car.translation_alive_status) || (!targt_car.rotation_alive_status);

    // 掉线锁存: 安全守护完成首轮评估后按轴独立锁存; 单轴掉线仅锁定该轴输出,
    // 其他在线轴仍可正常配置与运行; 该轴恢复在线后不自动恢复, 需切回 LOCK 或调用解除接口
    if (daemon_ready)
    {
        if (!targt_car.translation_alive_status)
        {
            targt_car.translation_error_latched = true;
        }
        if (!targt_car.rotation_alive_status)
        {
            targt_car.rotation_error_latched = true;
        }
    }
    targt_car.error_latched = targt_car.translation_error_latched || targt_car.rotation_error_latched;

    // 读取输出轴反馈角速度, rad/s
    targt_car.motor_now_omega[Targt_Car_Axis_Translation] = targt_car.translation_motor.get_now_omega();
    targt_car.motor_now_omega[Targt_Car_Axis_Rotation] = targt_car.rotation_motor.get_now_omega();
    if (basic_math_is_invalid_float(targt_car.motor_now_omega[Targt_Car_Axis_Translation]))
    {
        targt_car.motor_now_omega[Targt_Car_Axis_Translation] = 0.0f;
    }
    if (basic_math_is_invalid_float(targt_car.motor_now_omega[Targt_Car_Axis_Rotation]))
    {
        targt_car.motor_now_omega[Targt_Car_Axis_Rotation] = 0.0f;
    }

    // 反馈速度低通滤波
    for (uint8_t i = 0; i < Targt_Car_Axis_Num; i++)
    {
        targt_car.lowpass_filter[i].set_now_input(targt_car.motor_now_omega[i]);
        targt_car.lowpass_filter[i].low_calculate_callback();
    }

    // 统一到靶车正方向 (电机安装方向相反时对结果取反)
    targt_car.now_translation_omega = targt_car.lowpass_filter[Targt_Car_Axis_Translation].get_out();
    // 转动反馈角速度为电机输出轴(电机内部减速后)角速度, 经外置齿轮驱动靶车转动自由度, 需除以齿轮比
    targt_car.now_rotation_omega = targt_car.lowpass_filter[Targt_Car_Axis_Rotation].get_out() /
                                   TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO;

    // 平动线速度 = 输出轴角速度 * 同步轮半径; 转动角速度 = 靶车转动角速度(rad/s)
    targt_car.now_translation_speed = targt_car.now_translation_omega * TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M;
    targt_car.now_rotation_speed = targt_car.now_rotation_omega;

    // 平动编码器(减速前转子侧多圈角)与输出轴力矩反馈
    if (targt_car.translation_alive_status)
    {
        const float raw_rotor_angle = targt_car.translation_motor.get_total_angle();
        if (!basic_math_is_invalid_float(raw_rotor_angle))
        {
            if (!targt_car.translation_angle_valid)
            {
                // 默认上电位置位于端点(正端限位, 坐标 0): 首帧编码器值不要求为零,
                // 直接作为正端零点基准并正常运行, 不做专门回零/校准流程;
                // 仅在后续检测到撞限位/堵转时按撞击端重新判断零点并校准
                targt_car.translation_zero_offset_rad = raw_rotor_angle;
                targt_car.translation_zero_calibrated = true;
                targt_car.translation_angle_valid = true;
            }
            targt_car.translation_raw_rotor_angle = raw_rotor_angle;
            targt_car.translation_position_rotor_rad =
                raw_rotor_angle - targt_car.translation_zero_offset_rad;
            targt_car.translation_position_m =
                targt_car.translation_position_rotor_rad /
                TARGT_CAR_TRANSLATION_GEAR_RATIO * TARGT_CAR_TRANSLATION_PULLEY_RADIUS_M;
        }

        const float torque_feedback = targt_car.translation_motor.get_now_torque();
        targt_car.translation_torque_feedback_nm =
            basic_math_is_invalid_float(torque_feedback) ? 0.0f : torque_feedback;
    }
    else
    {
        targt_car.translation_torque_feedback_nm = 0.0f;
    }

    // 读取电机温度
    targt_car.motor_mos_temperature[Targt_Car_Axis_Translation] = targt_car.translation_motor.get_now_mos_temperature();
    targt_car.motor_mos_temperature[Targt_Car_Axis_Rotation] = targt_car.rotation_motor.get_now_mos_temperature();
    targt_car.motor_rotor_temperature[Targt_Car_Axis_Translation] = targt_car.translation_motor.get_now_rotor_temperature();
    targt_car.motor_rotor_temperature[Targt_Car_Axis_Rotation] = targt_car.rotation_motor.get_now_rotor_temperature();

    // 平动撞限位检测与零点重校准(依赖本周期刚更新的位置/力矩/速度)
    targt_car_translation_contact_update();
}

/**
 * @brief 靶车遥控器手动控制
 * @note  右摇杆 Y 轴控制平动速度, 左摇杆 Y 轴控制转动角速度;
 *        摇杆变化或重新上线时更新共享目标速度, 摇杆不动时保留屏幕/其他方式设置的目标速度;
 *        遥控器离线时使用屏幕/挡位设置的目标速度(屏幕仍可控制)
 */
void targt_car_whole_remote_control(void)
{
    if ((targt_car.crsf == nullptr) || (targt_car.crsf->get_connection_status() != CRSF_STATUS_CONNECTED))
    {
        targt_car_remote_speed_tracking = false;
        targt_car_whole_auto_control();
        return;
    }

    // 平动速度只设置幅值(不区分正负), 遥控器摇杆只映射平动速度大小; 方向由自动往复决定
    const float rc_translation_speed = basic_math_abs(basic_math_dead_constrain(
        targt_car.crsf->get_right_y() * TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        -TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        0.08f)); // 满杆平动速度 1.8 m/s(幅值)

    const float rc_rotation_speed = basic_math_dead_constrain(
        targt_car.crsf->get_left_y() * TARGT_CAR_ROTATION_SPEED_MAX_RADPS,
        -TARGT_CAR_ROTATION_SPEED_MAX_RADPS,
        TARGT_CAR_ROTATION_SPEED_MAX_RADPS,
        0.08f); // 满杆转动角速度 8.0 rad/s

    const bool joystick_changed =
        (!targt_car_remote_speed_tracking) ||
        (basic_math_abs(rc_translation_speed - targt_car_remote_last_translation_speed) > 0.001f) ||
        (basic_math_abs(rc_rotation_speed - targt_car_remote_last_rotation_speed) > 0.001f);
    if (joystick_changed)
    {
        targt_car.target_translation_speed = rc_translation_speed;
        targt_car.target_rotation_speed = rc_rotation_speed;
        targt_car_remote_last_translation_speed = rc_translation_speed;
        targt_car_remote_last_rotation_speed = rc_rotation_speed;
        targt_car_remote_speed_tracking = true;
    }
}

/**
 * @brief 设置靶车目标平动速度幅值(同步配置平动匀速挡)
 * @param __speed 目标平动速度幅值, m/s, 取绝对值并限幅到 [0, 1.8], 方向由自动往复决定
 * @note  屏幕/外部接口设置后直接作为靶车当前目标速度幅值生效(手动/自动匀速模式均生效);
 *        MANU 与 AUTO 匀速挡下按该幅值在两端软限位之间自动往复运动;
 *        平动电机离线时忽略配置, 目标速度保持 0, 挡位保持默认参数配置
 */
void targt_car_set_translation_speed(const float &__speed)
{
    if (!targt_car_translation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    const float magnitude = basic_math_abs(targt_car_sanitize_speed(__speed, TARGT_CAR_TRANSLATION_SPEED_MAX_MPS));
    targt_car_gear_channel_config(&targt_car.translation_gear, Targt_Car_Gear_Constant,
                                  magnitude, targt_car.translation_gear.frequency);
    targt_car.target_translation_speed = magnitude;
}

/**
 * @brief 设置靶车目标转动角速度(同步配置转动匀速挡)
 * @param __speed 目标转动角速度, rad/s, 限幅到 [-8.0, 8.0]
 * @note  屏幕/外部接口设置后直接作为靶车当前目标速度生效(手动/自动模式均生效);
 *        转动电机离线时忽略配置, 目标速度保持 0, 挡位保持默认参数配置
 */
void targt_car_set_rotation_speed(const float &__speed)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car_gear_channel_config(&targt_car.rotation_gear, Targt_Car_Gear_Constant,
                                  __speed, targt_car.rotation_gear.frequency);
    targt_car.target_rotation_speed = targt_car.rotation_gear.speed;
}

/**
 * @brief 同时设置靶车目标平动速度与转动角速度(等效于同时设置平动/转动匀速挡)
 * @param __translation_speed 目标平动速度, m/s, 限幅到 [-1.8, 1.8]
 * @param __rotation_speed 目标转动角速度, rad/s, 限幅到 [-8.0, 8.0]
 * @note  设定值在程序自动挡位模式(Targt_Car_Pro_Auto_Method)下生效
 */
void targt_car_set_speed(const float &__translation_speed, const float &__rotation_speed)
{
    targt_car_set_translation_speed(__translation_speed);
    targt_car_set_rotation_speed(__rotation_speed);
}

/**
 * @brief 设置平动挡位
 * @param __gear 挡位模式(停止/匀速/正弦波/变化)
 * @param __speed 匀速挡速度幅值或正弦挡幅值, m/s, 取绝对值, 限幅 [0, 1.8]
 * @param __frequency 正弦挡频率, Hz, 范围 [0.01, 1.0]
 * @note  平动与转动挡位独立; 挡位切换时重置正弦相位, 目标速度变化由斜坡函数限制
 */
void targt_car_set_translation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency)
{
    if (!targt_car_translation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    const float magnitude = basic_math_abs(targt_car_sanitize_speed(__speed, TARGT_CAR_TRANSLATION_SPEED_MAX_MPS));
    targt_car_gear_channel_config(&targt_car.translation_gear, __gear, magnitude, __frequency);
}

/**
 * @brief 设置转动挡位
 * @param __gear 挡位模式(停止/匀速/正弦波/变化)
 * @param __speed 匀速挡速度或正弦挡幅值, rad/s, 带方向; 变化挡为最大幅值(取绝对值), 限幅 ±8.0
 * @param __frequency 正弦挡频率, Hz, 范围 [0.01, 1.0]
 * @note  平动与转动挡位独立; 挡位切换时重置正弦相位, 目标速度变化由斜坡函数限制
 */
void targt_car_set_rotation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car_gear_channel_config(&targt_car.rotation_gear, __gear, __speed, __frequency);
}

/**
 * @brief 设置平动变化挡(最大幅值与每次变化间隔时间)
 * @param __amplitude 最大变化幅值, m/s, 取绝对值, 限幅 [0, 1.8], 固定步进 0.1m/s
 * @param __step_time 每次变化间隔时间, s, 最低 4s
 * @note  在 -A 与 +A 之间按 0.1m/s 固定步进往返切换, 每个速度等级保持 __step_time
 */
void targt_car_set_translation_varying(const float &__amplitude, const float &__step_time)
{
    if (!targt_car_translation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.translation_gear.varying_step_time =
        targt_car_sanitize_varying_step_time(__step_time, targt_car.translation_gear.varying_min_step_time);
    targt_car_gear_channel_config(&targt_car.translation_gear, Targt_Car_Gear_Varying, __amplitude,
                                  targt_car.translation_gear.frequency);
}

/**
 * @brief 设置转动变化挡(最大幅值与每次变化间隔时间)
 * @param __amplitude 最大变化幅值, rad/s, 取绝对值, 限幅 [0, 8.0], 固定步进 0.5rad/s
 * @param __step_time 每次变化间隔时间, s, 最低 5s
 * @note  在 -A 与 +A 之间按 0.5rad/s 固定步进往返切换, 每个速度等级保持 __step_time
 */
void targt_car_set_rotation_varying(const float &__amplitude, const float &__step_time)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.rotation_gear.varying_step_time =
        targt_car_sanitize_varying_step_time(__step_time, targt_car.rotation_gear.varying_min_step_time);
    targt_car_gear_channel_config(&targt_car.rotation_gear, Targt_Car_Gear_Varying, __amplitude,
                                  targt_car.rotation_gear.frequency);
}

/**
 * @brief 设置转动随机挡(最大幅值与随机目标更新间隔)
 * @param __amplitude 最大幅值, rad/s, 取绝对值, 限幅 [0, 8.0]
 * @param __interval 随机目标更新间隔, s, 限幅 [5.0, 60.0], 非法值按默认 8s
 * @note  随机目标在 ±幅值内无规律取值; 输出速度按最大加速度 0.8rad/s^2 且经一阶平滑缓慢变化,
 *        叠加控制周期斜坡限速, 不会产生较大力矩冲击
 */
void targt_car_set_rotation_random(const float &__amplitude, const float &__interval)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.rotation_gear.random_interval =
        targt_car_sanitize_random_interval(__interval, targt_car.rotation_gear.varying_min_step_time);
    targt_car_gear_channel_config(&targt_car.rotation_gear, Targt_Car_Gear_Random, __amplitude,
                                  targt_car.rotation_gear.frequency);
}

/**
 * @brief 单独设置平动挡位速度/正弦幅值
 * @param __speed 平动速度幅值或正弦幅值, m/s, 取绝对值并限幅 [0, 1.8]
 */
void targt_car_set_translation_gear_speed(const float &__speed)
{
    if (!targt_car_translation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.translation_gear.speed =
        basic_math_abs(targt_car_sanitize_speed(__speed, targt_car.translation_gear.speed_limit));
    wave_generator_set_amplitude(&targt_car.translation_gear.wave, targt_car.translation_gear.speed);
}

/**
 * @brief 单独设置转动挡位速度/正弦幅值
 * @param __speed 转动角速度或正弦幅值, rad/s, 限幅 ±8.0
 */
void targt_car_set_rotation_gear_speed(const float &__speed)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.rotation_gear.speed = targt_car_sanitize_speed(__speed, targt_car.rotation_gear.speed_limit);
    wave_generator_set_amplitude(&targt_car.rotation_gear.wave, targt_car.rotation_gear.speed);
}

/**
 * @brief 设置平动正弦挡频率
 * @param __frequency 频率, Hz, 范围 [0.01, 1.0]
 */
void targt_car_set_translation_gear_frequency(const float &__frequency)
{
    if (!targt_car_translation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.translation_gear.frequency = targt_car_sanitize_frequency(__frequency);
    wave_generator_set_frequency(&targt_car.translation_gear.wave, targt_car.translation_gear.frequency);
}

/**
 * @brief 设置转动正弦挡频率
 * @param __frequency 频率, Hz, 范围 [0.01, 1.0]
 */
void targt_car_set_rotation_gear_frequency(const float &__frequency)
{
    if (!targt_car_rotation_online())
    {
        targt_car_axis_enforce_offline_defaults();
        return;
    }
    targt_car.rotation_gear.frequency = targt_car_sanitize_frequency(__frequency);
    wave_generator_set_frequency(&targt_car.rotation_gear.wave, targt_car.rotation_gear.frequency);
}

/**
 * @brief AUTO 未配置挡位时应用默认配置(仅在线轴)
 * @note  平动默认匀速 0.3 m/s; 转动默认正弦幅值 3.0 rad/s, 频率 0.1 Hz;
 *        离线轴保持默认停止挡/零速配置, 不应用 AUTO 默认配置
 */
static void targt_car_auto_apply_defaults_if_unconfigured(void)
{
    if (targt_car_translation_online() && (targt_car.translation_gear.gear == Targt_Car_Gear_Stop))
    {
        targt_car_set_translation_gear(Targt_Car_Gear_Constant, 0.3f, targt_car.translation_gear.frequency);
    }
    if (targt_car_rotation_online() && (targt_car.rotation_gear.gear == Targt_Car_Gear_Stop))
    {
        targt_car_set_rotation_gear(Targt_Car_Gear_Sine, 3.0f, 0.1f);
    }
}

/**
 * @brief 设置靶车目标控制方式(供 LCD 屏幕/串口等外部输入调用)
 * @param __method 目标控制方式(锁定/手动/程序自动)
 * @note  与遥控器共享目标控制方式: 遥控器在线时屏幕/其他外部接口同样可切换控制方式,
 *        遥控器左拨动开关位置变化或重新上线时会按开关位置再次更新目标控制方式;
 *        设置为 LOCK 时会将两轴挡位复位为停止并清零目标速度, Vset/Wset 固定为 0
 */
void targt_car_set_target_method(const targt_car_method_e &__method)
{
    if ((__method != Targt_Car_Lock_Method) &&
        (__method != Targt_Car_Manual_Method) &&
        (__method != Targt_Car_Pro_Auto_Method))
    {
        return;
    }
    if (__method == Targt_Car_Lock_Method)
    {
        // 确定 LOCK 后 Vset/Wset 均配置为 0 且不可修改(挡位复位为停止)
        targt_car_set_translation_gear(Targt_Car_Gear_Stop, 0.0f, targt_car.translation_gear.frequency);
        targt_car_set_rotation_gear(Targt_Car_Gear_Stop, 0.0f, targt_car.rotation_gear.frequency);
        targt_car.target_translation_speed = 0.0f;
        targt_car.target_rotation_speed = 0.0f;
    }
    else if (__method == Targt_Car_Pro_Auto_Method)
    {
        targt_car_auto_apply_defaults_if_unconfigured();
    }
    targt_car.target_method = __method;
    targt_car.target_method_valid = true;
}

/**
 * @brief 解除电机掉线锁存
 * @note  按轴独立解除: 当前在线的轴解除其掉线锁存, 离线轴保持锁存;
 *        无遥控器场景下由上层程序确认安全后调用。
 *        有遥控器时也可通过左拨动开关切回锁定档自动解除在线轴锁存。
 */
void targt_car_clear_error_latch(void)
{
    if (targt_car.translation_alive_status)
    {
        targt_car.translation_error_latched = false;
    }
    if (targt_car.rotation_alive_status)
    {
        targt_car.rotation_error_latched = false;
    }
    targt_car.error_latched = targt_car.translation_error_latched || targt_car.rotation_error_latched;
}

/**
 * @brief 靶车程序自动/挡位控制
 * @note  平动/转动挡位独立计算, 仅给出目标速度(不做滤波), 目标速度变化由仓库斜坡函数限制
 */
void targt_car_whole_auto_control(void)
{
    targt_car_gear_channel_update(&targt_car.translation_gear);
    targt_car_gear_channel_update(&targt_car.rotation_gear);

    targt_car.target_translation_speed = targt_car.translation_gear.output;
    targt_car.target_rotation_speed = targt_car.rotation_gear.output;
}

/**
 * @brief 靶车整体移动控制函数
 * @note  参考 chassis_overall_mobile_control(): 先按控制方式选择目标速度来源, 再做安全处理、
 *        限幅与斜坡规划, 斜坡输出作为电机速度环给定
 */
void targt_car_overall_mobile_control(void)
{
    // 更新控制方式记录; 不重置斜坡输出, 由斜坡平滑过渡到新模式目标速度
    // (若重置斜坡会令速度瞬间归零产生阶跃, 引起大力矩冲击)
    targt_car.last_method = targt_car.now_method;

    // 掉线锁存解除: 操作手切回锁定档, 在线轴解除锁存, 离线轴保持锁存
    if (targt_car.now_method == Targt_Car_Lock_Method)
    {
        if (targt_car.translation_alive_status)
        {
            targt_car.translation_error_latched = false;
        }
        if (targt_car.rotation_alive_status)
        {
            targt_car.rotation_error_latched = false;
        }
        targt_car.error_latched = targt_car.translation_error_latched || targt_car.rotation_error_latched;
    }

    // 根据当前控制方式选择目标速度来源(先更新 target_*_speed, 再进行斜坡规划)
    switch (targt_car.now_method)
    {
        case Targt_Car_Lock_Method:
            targt_car.target_translation_speed = 0.0f;
            targt_car.target_rotation_speed = 0.0f;
            break;

        case Targt_Car_Manual_Method:
            targt_car_whole_remote_control();
            break;

        case Targt_Car_Pro_Auto_Method:
            targt_car_whole_auto_control();
            break;

        default:
            targt_car.target_translation_speed = 0.0f;
            targt_car.target_rotation_speed = 0.0f;
            break;
    }

    // 目标速度数值安全与限幅: 平动 ±1.8 m/s(自动往复模式仅使用幅值), 转动 ±8.0 rad/s
    if (basic_math_is_invalid_float(targt_car.target_translation_speed))
    {
        targt_car.target_translation_speed = 0.0f;
    }
    if (basic_math_is_invalid_float(targt_car.target_rotation_speed))
    {
        targt_car.target_rotation_speed = 0.0f;
    }
    targt_car.target_translation_speed = basic_math_constrain(targt_car.target_translation_speed, -TARGT_CAR_TRANSLATION_SPEED_MAX_MPS, TARGT_CAR_TRANSLATION_SPEED_MAX_MPS);
    targt_car.target_rotation_speed = basic_math_constrain(targt_car.target_rotation_speed, -TARGT_CAR_ROTATION_SPEED_MAX_RADPS, TARGT_CAR_ROTATION_SPEED_MAX_RADPS);

    // 电机离线轴: 该自由度目标值保持 0, 挡位参数保持默认配置(仅约束离线轴, 在线轴不受影响);
    // 覆盖遥控器/外部接口/挡位对离线轴的任何设置
    targt_car_axis_enforce_offline_defaults();

    // 安全保护: 按轴独立判别, 仅在线且未掉线锁存的轴输出目标速度;
    // 离线或已锁存轴斜坡给定置零(平滑降速), 但保留逻辑目标速度便于屏幕/外部接口继续设置与显示;
    // 只要有一个电机在线且未锁存, 该轴即可按已配置的模式与参数运行
    const bool translation_output_enabled = targt_car.translation_alive_status && !targt_car.translation_error_latched;
    const bool rotation_output_enabled = targt_car.rotation_alive_status && !targt_car.rotation_error_latched;

    // 平动速度只表示幅值, MANU 与 AUTO 匀速挡在两端软限位之间按该幅值自动往复:
    // 到达换向点后翻转方向并从 0 重新建立反向斜坡, 实现平滑折返
    const bool translation_reciprocate_mode =
        (targt_car.now_method == Targt_Car_Manual_Method) ||
        ((targt_car.now_method == Targt_Car_Pro_Auto_Method) &&
         (targt_car.translation_gear.gear == Targt_Car_Gear_Constant));
    if (translation_output_enabled && translation_reciprocate_mode)
    {
        const float magnitude = basic_math_abs(targt_car.target_translation_speed);
        if (magnitude > 0.0f)
        {
            const float reverse_at_positive =
                (-TARGT_CAR_TRANSLATION_SOFT_LIMIT_MARGIN_M) -
                TARGT_CAR_TRANSLATION_POSITION_STOP_BAND_M -
                TARGT_CAR_TRANSLATION_RECIPROCATE_EXTRA_MARGIN_M;
            const float reverse_at_negative =
                (-TARGT_CAR_TRANSLATION_STROKE_M + TARGT_CAR_TRANSLATION_SOFT_LIMIT_MARGIN_M) +
                TARGT_CAR_TRANSLATION_POSITION_STOP_BAND_M +
                TARGT_CAR_TRANSLATION_RECIPROCATE_EXTRA_MARGIN_M;
            bool reverse_direction = false;
            if ((targt_car.translation_travel_direction > 0) &&
                (targt_car.translation_position_m >= reverse_at_positive))
            {
                targt_car.translation_travel_direction = -1;
                reverse_direction = true;
            }
            else if ((targt_car.translation_travel_direction < 0) &&
                     (targt_car.translation_position_m <= reverse_at_negative))
            {
                targt_car.translation_travel_direction = 1;
                reverse_direction = true;
            }
            if (reverse_direction)
            {
                targt_car_translation_slope_reset();
            }
            targt_car.target_translation_speed =
                (float)targt_car.translation_travel_direction * magnitude;
        }
    }

    const float slope_target_translation = translation_output_enabled ? targt_car.target_translation_speed : 0.0f;
    const float slope_target_rotation = rotation_output_enabled ? targt_car.target_rotation_speed : 0.0f;

    // 平动/转动速度斜坡规划(目标值优先, 限制目标速度变化率)
    targt_car.slope_translation.set_target(slope_target_translation);
    targt_car.slope_translation.slope_calculate_callback();
    targt_car.slope_translation_speed = targt_car.slope_translation.get_out();

    targt_car.slope_rotation.set_target(slope_target_rotation);
    targt_car.slope_rotation.slope_calculate_callback();
    targt_car.slope_rotation_speed = targt_car.slope_rotation.get_out();
}

/**
 * @brief 靶车电机计算与下发
 * @note  平动: 位置软限位 -> 速度 PI -> MIT 力矩指令(±0.8Nm); 转动: 传统模式速度报文
 */
void targt_car_motor_calculate(void)
{
    // 转动速度换算: 靶车目标角速度 × 外置齿轮比 2.603731 = 电机输出轴目标角速度
    const float raw_rotation_omega = targt_car.slope_rotation_speed * TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO;
    const float rotation_omega = basic_math_is_invalid_float(raw_rotation_omega) ? 0.0f : raw_rotation_omega;
    targt_car.motor_target_omega[Targt_Car_Axis_Rotation] =
        basic_math_constrain(rotation_omega, -TARGT_CAR_MOTOR_OMEGA_MAX_RADPS, TARGT_CAR_MOTOR_OMEGA_MAX_RADPS);

    // 平动 MIT 力矩闭环: 速度 PI + 位置软限位/停止带, 输出力矩指令
    targt_car_translation_control_update();
    targt_car.translation_motor.set_control_torque(targt_car.translation_torque_cmd_nm);
    targt_car.translation_motor.calculate_callback();

    targt_car.rotation_motor.set_control_omega(targt_car.motor_target_omega[Targt_Car_Axis_Rotation]);
    targt_car.rotation_motor.calculate_callback();
}

/**
 * @brief 靶车任务函数
 * @note  强定义覆盖 freertos.c 中的弱定义, 周期 1ms
 */
extern "C" void car_runing(void *argument)
{
    (void)argument;

    // 初始化靶车相关参数和电机
    targt_car_init();

    // 延时等待初始化完成
    osDelay(1000);

    for (;;)
    {
        // 1. 更新靶车控制方式
        targt_car_update_mode();

        // 2. 更新靶车测量值
        targt_car_update_measure();

        // 3. 靶车整体移动控制
        targt_car_overall_mobile_control();

        // 4. 靶车电机计算
        targt_car_motor_calculate();

        // 5. 延时等待下一次循环
        osDelay(1);
    }
}