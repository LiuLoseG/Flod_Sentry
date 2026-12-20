/**
 * @file targt_car.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车控制实现
 * @note  两台 DM3519 电机均使用传统模式速度控制(Motor_DM_Control_Method_Normal_Omega):
 *        平动电机输出轴角速度 -> 靶车平动线速度; 转动电机输出轴角速度 -> 靶车转动角速度。
 *        上电默认锁定(目标速度置零); 遥控器左拨动开关与 LCD 屏幕共享目标控制方式,
 *        任一方式均可切换目标控制方式与设置速度, 遥控器在线/离线时屏幕均可正常设置与显示;
 * @date 2026-12-20
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "targt_car.h"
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
 * @brief 初始化挡位通道(默认停止挡, 正弦频率 0.5Hz)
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
    channel->gear = Targt_Car_Gear_Stop;
    channel->speed_limit = __speed_limit;
    channel->speed = 0.0f;
    channel->frequency = 0.5f;
    channel->output = 0.0f;
    channel->varying_step = __varying_step;
    channel->varying_min_step_time = __varying_min_time;
    channel->varying_step_time = 8.0f;
    channel->varying_elapsed_time = 0.0f;
    channel->varying_half_steps = 0U;
    channel->varying_level_index = 0U;
    channel->varying_direction = 1;

    wave_generator_init(&channel->wave, WAVE_SINE, 0.5f, 0.0f, 0.0f);
    wave_generator_disable(&channel->wave);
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
        return 0.5f;
    }
    return basic_math_constrain(__frequency, 0.01f, 5.0f);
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
        channel->varying_level_index = 0U;
        channel->varying_direction = 1;
        channel->varying_elapsed_time = 0.0f;
        channel->output = (half_steps > 0) ? -((float)half_steps * step) : 0.0f;
        wave_generator_disable(&channel->wave);
        return;
    }

    if (gear_changed)
    {
        channel->varying_half_steps = 0U;
        channel->varying_level_index = 0U;
        channel->varying_direction = 1;
        channel->varying_elapsed_time = 0.0f;

        if (__gear == Targt_Car_Gear_Sine)
        {
            // 重新初始化波形发生器以清除上次正弦挡遗留的平滑状态, 幅值从 0 平滑起振
            wave_generator_init(&channel->wave, WAVE_SINE, channel->frequency, 0.0f, 0.0f);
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
 * @brief 初始化速度斜坡状态(仅用于上电初始化, 输出清零)
 * @note  斜坡对象无对外复位接口, 通过重新构造并初始化复位内部规划量;
 *        运行中模式切换不可重置斜坡输出, 否则会造成速度阶跃和力矩冲击
 */
static void targt_car_slope_init(void)
{
    targt_car.slope_translation = slope_class();
    targt_car.slope_rotation = slope_class();
    targt_car.slope_translation.init(0.015f, 0.015f, Slope_First_TARGET); // 平动斜坡步长 0.015 m/s per 1ms
    targt_car.slope_rotation.init(0.012f, 0.012f, Slope_First_TARGET);    // 转动斜坡步长 0.012 rad/s per 1ms
    targt_car.slope_translation_speed = 0.0f;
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

    // 2. 初始化电机参数(传统模式速度控制, 驱动内部自动将发送 ID 偏移为 CAN_TX_ID + 0x200)
    // 量程参数必须与 DM 上位机配置的 PMAX/VMAX/TMAX 保持一致: PMAX=3.1415926rad, VMAX=30rad/s, TMAX=10Nm
    targt_car.translation_motor.init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f); // 平动电机
    targt_car.rotation_motor.init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f);    // 转动电机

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
    targt_car.error_flag = true;
    targt_car.error_latched = false;

    // 初始化平动/转动挡位通道(默认停止挡, 正弦频率 0.5Hz)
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
    targt_car.translation_alive_status = (safe_daemon_process_is_online(&targt_car.translation_motor) != 0U);
    targt_car.rotation_alive_status = (safe_daemon_process_is_online(&targt_car.rotation_motor) != 0U);
    const bool daemon_ready = (safe_daemon_process_is_ready() != 0U);
    // 启动静默期/首轮评估完成前 error_flag 保持 true, 保证上电目标速度为 0
    targt_car.error_flag = (!daemon_ready) || (!targt_car.translation_alive_status) || (!targt_car.rotation_alive_status);

    // 掉线锁存: 安全守护完成首轮评估后, 任一电机离线即锁存, 恢复在线不自动恢复控制
    if (daemon_ready && (!targt_car.translation_alive_status || !targt_car.rotation_alive_status))
    {
        targt_car.error_latched = true;
    }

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
    targt_car.now_rotation_omega = targt_car.lowpass_filter[Targt_Car_Axis_Rotation].get_out();

    // 平动线速度 = 输出轴角速度 * 驱动轮等效半径; 转动角速度保持 rad/s
    targt_car.now_translation_speed = targt_car.now_translation_omega * 0.0761f;
    targt_car.now_rotation_speed = targt_car.now_rotation_omega;

    // 读取电机温度
    targt_car.motor_mos_temperature[Targt_Car_Axis_Translation] = targt_car.translation_motor.get_now_mos_temperature();
    targt_car.motor_mos_temperature[Targt_Car_Axis_Rotation] = targt_car.rotation_motor.get_now_mos_temperature();
    targt_car.motor_rotor_temperature[Targt_Car_Axis_Translation] = targt_car.translation_motor.get_now_rotor_temperature();
    targt_car.motor_rotor_temperature[Targt_Car_Axis_Rotation] = targt_car.rotation_motor.get_now_rotor_temperature();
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

    const float rc_translation_speed = basic_math_dead_constrain(
        targt_car.crsf->get_right_y() * TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        -TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        TARGT_CAR_TRANSLATION_SPEED_MAX_MPS,
        0.08f); // 满杆平动速度 1.8 m/s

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
 * @brief 设置靶车目标平动速度(同步配置平动匀速挡)
 * @param __speed 目标平动速度, m/s, 限幅到 [-1.8, 1.8]
 * @note  屏幕/外部接口设置后直接作为靶车当前目标速度生效(手动/自动模式均生效);
 *        锁定模式或电机离线/掉线锁存期间仍由安全逻辑将目标速度置零
 */
void targt_car_set_translation_speed(const float &__speed)
{
    targt_car_gear_channel_config(&targt_car.translation_gear, Targt_Car_Gear_Constant,
                                  __speed, targt_car.translation_gear.frequency);
    targt_car.target_translation_speed = targt_car.translation_gear.speed;
}

/**
 * @brief 设置靶车目标转动角速度(同步配置转动匀速挡)
 * @param __speed 目标转动角速度, rad/s, 限幅到 [-8.0, 8.0]
 * @note  屏幕/外部接口设置后直接作为靶车当前目标速度生效(手动/自动模式均生效);
 *        锁定模式或电机离线/掉线锁存期间仍由安全逻辑将目标速度置零
 */
void targt_car_set_rotation_speed(const float &__speed)
{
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
 * @param __speed 匀速挡速度或正弦挡幅值, m/s, 带方向, 限幅 ±1.8
 * @param __frequency 正弦挡频率, Hz, 范围 [0.01, 5.0]
 * @note  平动与转动挡位独立; 挡位切换时重置正弦相位, 目标速度变化由斜坡函数限制
 */
void targt_car_set_translation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency)
{
    targt_car_gear_channel_config(&targt_car.translation_gear, __gear, __speed, __frequency);
}

/**
 * @brief 设置转动挡位
 * @param __gear 挡位模式(停止/匀速/正弦波/变化)
 * @param __speed 匀速挡速度或正弦挡幅值, rad/s, 带方向; 变化挡为最大幅值(取绝对值), 限幅 ±8.0
 * @param __frequency 正弦挡频率, Hz, 范围 [0.01, 5.0]
 * @note  平动与转动挡位独立; 挡位切换时重置正弦相位, 目标速度变化由斜坡函数限制
 */
void targt_car_set_rotation_gear(const targt_car_gear_e &__gear, const float &__speed, const float &__frequency)
{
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
    targt_car.rotation_gear.varying_step_time =
        targt_car_sanitize_varying_step_time(__step_time, targt_car.rotation_gear.varying_min_step_time);
    targt_car_gear_channel_config(&targt_car.rotation_gear, Targt_Car_Gear_Varying, __amplitude,
                                  targt_car.rotation_gear.frequency);
}

/**
 * @brief 单独设置平动挡位速度/正弦幅值
 * @param __speed 平动速度或正弦幅值, m/s, 限幅 ±1.8
 */
void targt_car_set_translation_gear_speed(const float &__speed)
{
    targt_car.translation_gear.speed = targt_car_sanitize_speed(__speed, targt_car.translation_gear.speed_limit);
    wave_generator_set_amplitude(&targt_car.translation_gear.wave, targt_car.translation_gear.speed);
}

/**
 * @brief 单独设置转动挡位速度/正弦幅值
 * @param __speed 转动角速度或正弦幅值, rad/s, 限幅 ±8.0
 */
void targt_car_set_rotation_gear_speed(const float &__speed)
{
    targt_car.rotation_gear.speed = targt_car_sanitize_speed(__speed, targt_car.rotation_gear.speed_limit);
    wave_generator_set_amplitude(&targt_car.rotation_gear.wave, targt_car.rotation_gear.speed);
}

/**
 * @brief 设置平动正弦挡频率
 * @param __frequency 频率, Hz, 范围 [0.01, 5.0]
 */
void targt_car_set_translation_gear_frequency(const float &__frequency)
{
    targt_car.translation_gear.frequency = targt_car_sanitize_frequency(__frequency);
    wave_generator_set_frequency(&targt_car.translation_gear.wave, targt_car.translation_gear.frequency);
}

/**
 * @brief 设置转动正弦挡频率
 * @param __frequency 频率, Hz, 范围 [0.01, 5.0]
 */
void targt_car_set_rotation_gear_frequency(const float &__frequency)
{
    targt_car.rotation_gear.frequency = targt_car_sanitize_frequency(__frequency);
    wave_generator_set_frequency(&targt_car.rotation_gear.wave, targt_car.rotation_gear.frequency);
}

/**
 * @brief AUTO 未配置挡位时应用默认配置
 * @note  平动默认匀速 0.5 m/s; 转动默认正弦幅值 5 rad/s, 频率 0.5 Hz
 */
static void targt_car_auto_apply_defaults_if_unconfigured(void)
{
    if ((targt_car.translation_gear.gear == Targt_Car_Gear_Stop) &&
        (targt_car.rotation_gear.gear == Targt_Car_Gear_Stop))
    {
        targt_car_set_translation_gear(Targt_Car_Gear_Constant, 0.5f, targt_car.translation_gear.frequency);
        targt_car_set_rotation_gear(Targt_Car_Gear_Sine, 5.0f, 0.5f);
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
 * @note  仅在两电机均在线时允许解除; 无遥控器场景下由上层程序确认安全后调用。
 *        有遥控器时也可通过左拨动开关切回锁定档自动解除。
 */
void targt_car_clear_error_latch(void)
{
    if (!targt_car.error_flag)
    {
        targt_car.error_latched = false;
    }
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

    // 掉线锁存解除: 操作手切回锁定档且两电机均恢复在线
    if ((targt_car.now_method == Targt_Car_Lock_Method) && !targt_car.error_flag)
    {
        targt_car.error_latched = false;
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

    // 目标速度数值安全与限幅: 平动 ±1.8 m/s, 转动 ±8.0 rad/s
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

    // 安全保护: 任一电机掉线或掉线锁存期间斜坡给定置零(平滑降速),
    // 但保留逻辑目标速度 target_*_speed, 便于屏幕/外部接口继续设置与显示目标控制速度
    const bool safety_zero_output = targt_car.error_flag || targt_car.error_latched;
    const float slope_target_translation = safety_zero_output ? 0.0f : targt_car.target_translation_speed;
    const float slope_target_rotation = safety_zero_output ? 0.0f : targt_car.target_rotation_speed;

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
 * @note  将规划速度换算为电机输出轴角速度, 使用 DM 传统模式速度报文下发
 */
void targt_car_motor_calculate(void)
{
    // 速度换算: 平动 v(m/s) / R(m) = omega(rad/s), 转动直接为 rad/s (安装方向相反时对结果取反)
    const float raw_translation_omega = targt_car.slope_translation_speed / 0.0761f;
    const float raw_rotation_omega = targt_car.slope_rotation_speed;
    const float translation_omega = basic_math_is_invalid_float(raw_translation_omega) ? 0.0f : raw_translation_omega;
    const float rotation_omega = basic_math_is_invalid_float(raw_rotation_omega) ? 0.0f : raw_rotation_omega;

    // 二次限幅到 DM 速度模式量程, 防止超过上位机 VMAX
    targt_car.motor_target_omega[Targt_Car_Axis_Translation] = basic_math_constrain(translation_omega, -30.0f, 30.0f);
    targt_car.motor_target_omega[Targt_Car_Axis_Rotation] = basic_math_constrain(rotation_omega, -30.0f, 30.0f);

    // 速度模式下发目标角速度, 由驱动完成使能/清错/组帧发送
    targt_car.translation_motor.set_control_omega(targt_car.motor_target_omega[Targt_Car_Axis_Translation]);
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