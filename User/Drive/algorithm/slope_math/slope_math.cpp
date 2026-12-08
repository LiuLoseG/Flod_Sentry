/**
 * @file alg_slope.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 斜坡函数, 用于速度规划等
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-06-03 1.1 规划引入优先级方式
 * @date 2026-12-08 1.2 新增二维矢量斜坡 slope_vector2_class
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "slope_math.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化
 *
 * @param __increase_value 增长最大幅度
 * @param __decrease_value 降低最大幅度
 * @param __slope_first 规划优先类型, 分为目标值优先和真实值优先
 */
void slope_class::init(const float &__increase_value, const float &__decrease_value, const Enum_Slope_First &__slope_first)
{
    increase_value = __increase_value;
    decrease_value = __decrease_value;
    slope_first = __slope_first;
}

/**
 * @brief 斜坡函数调整值, 计算周期取决于调用者
 *
 */
void slope_class::slope_calculate_callback()
{
    // 规划为当前真实值优先的额外逻辑
    if (slope_first == Slope_First_REAL)
    {
        if ((target >= now_real && now_real >= now_planning) || (target <= now_real && now_real <= now_planning))
        {
            out = now_real;
        }
    }

    if (now_planning > 0.0f)
    {
        if (target > now_planning)
        {
            // 正值加速
            if (basic_math_abs(now_planning - target) > increase_value)
            {
                out += increase_value;
            }
            else
            {
                out = target;
            }
        }
        else if (target < now_planning)
        {
            // 正值减速
            if (basic_math_abs(now_planning - target) > decrease_value)
            {
                out -= decrease_value;
            }
            else
            {
                out = target;
            }
        }
    }
    else if (now_planning < 0.0f)
    {
        if (target < now_planning)
        {
            // 负值加速
            if (basic_math_abs(now_planning - target) > increase_value)
            {
                out -= increase_value;
            }
            else
            {
                out = target;
            }
        }
        else if (target > now_planning)
        {
            // 负值减速
            if (basic_math_abs(now_planning - target) > decrease_value)
            {
                out += decrease_value;
            }
            else
            {
                out = target;
            }
        }
    }
    else
    {
        if (target > now_planning)
        {
            // 0值正加速
            if (basic_math_abs(now_planning - target) > increase_value)
            {
                out += increase_value;
            }
            else
            {
                out = target;
            }
        }
        else if (target < now_planning)
        {
            // 0值负加速
            if (basic_math_abs(now_planning - target) > decrease_value)
            {
                out -= decrease_value;
            }
            else
            {
                out = target;
            }
        }
    }

    // 善后工作
    now_planning = out;
}

/**
 * @brief 初始化
 *
 * @param __increase_value 单周期最大变化量的模长, 目标模长增大时使用
 * @param __decrease_value 单周期最大变化量的模长, 目标模长减小时使用
 * @note  非法速率(负数/非有限)按 0 处理, 即该方向不推进; 负值会让输出背离目标, 非有限值会让输出失效.
 * @note  不改变当前输出与目标, 需要清空状态请调用 set_out().
 */
void slope_vector2_class::init(const float &__increase_value, const float &__decrease_value)
{
    increase_value = (basic_math_is_invalid_float(__increase_value) || __increase_value < 0.0f) ? 0.0f : __increase_value;
    decrease_value = (basic_math_is_invalid_float(__decrease_value) || __decrease_value < 0.0f) ? 0.0f : __decrease_value;
}

/**
 * @brief 二维矢量斜坡调整值, 计算周期取决于调用者
 *
 */
void slope_vector2_class::slope_calculate_callback()
{
    // 非法目标保持上一拍输出, 避免把 NaN/Inf 灌进下游运动学
    if (basic_math_is_invalid_float(target_x) || basic_math_is_invalid_float(target_y))
    {
        return;
    }

    const float delta_x = target_x - out_x;
    const float delta_y = target_y - out_y;

    // 硬件开方, 避免引入 libm 的软件 sqrtf
    float delta_modulus = 0.0f;
    arm_sqrt_f32(delta_x * delta_x + delta_y * delta_y, &delta_modulus);

    // 目标模长变大视为加速, 变小视为减速, 与一维斜坡的增/减量语义保持一致
    const float target_square = target_x * target_x + target_y * target_y;
    const float out_square = out_x * out_x + out_y * out_y;
    const float step = (target_square >= out_square) ? increase_value : decrease_value;

    if (delta_modulus > step)
    {
        // 沿"当前输出 → 目标"的连线推进一个最大步长, 合成方向不被斜坡改变
        const float rate_scale = step / delta_modulus;

        out_x += delta_x * rate_scale;
        out_y += delta_y * rate_scale;
    }
    else
    {
        // 剩余量不足一个步长, 直接吸附到目标, 避免稳态爬行
        out_x = target_x;
        out_y = target_y;
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/