/**
 * @file lcd_show.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车 LCD 显示与设置实现
 * @note  页面布局(280x240 横屏, 纯黑背景, 全部统一 24 号字):
 *          State LOCK    RC OFF     顶部左右各半屏: 左半 State + 4字母模式(LOCK/MANU/AUTO), 右半 RC ON/OFF
 *          Vnow                           +0.9m/s    当前实际平动速度(青色, 100ms 刷新)
 *          Wnow                          +3.5rad/s   当前实际转动角速度(青色, 100ms 刷新)
 *          ────────────────────────────────────────   细分隔线
 *          > Mode                            LOCK    目标控制方式(左标签右数值)
 *          Vset                           +1.2m/s    目标平动速度
 *          Wset                          -3.5rad/s   目标转动角速度
 *        当前值在上(青色), 目标值在下(白色, 选中黄色+'>'光标, 待确定橙色), 颜色区分, 字号统一。
 *        上/下键选择条目, 左/右键调整(暂存, 未确定项以橙色显示), 中间键(Press)确定当前条目并生效。
 *        MANU/AUTO 流程: 选择 Mode 后第一次按确定仅确认模式并进入参数配置(MANU 配置 Vset/Wset,
 *        AUTO 配置挡位列表), 期间目标方式与目标速度维持上次已确认值, 参数选好后按一次确定统一应用全部参数并生效。
 *        LOCK 无可配置参数, 确定后直接生效并将 Vset/Wset 清零锁定为不可修改。
 *        屏幕与遥控器共享目标控制方式: 遥控器在线/离线时均可设置与显示;
 *        遥控器左拨动开关位置变化或重新上线时会同步更新目标控制方式并刷新显示。
 * @date 2026-12-21
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "lcd_show.h"

#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "basic_math.h"
#include "targt_car.h"

typedef enum
{
    LCD_BOTTOM_CTX_NORMAL = 0,       // MANU/LOCK: Mode / Vset / Wset
    LCD_BOTTOM_CTX_AUTO_CONFIG,      // Mode=AUTO 已确认, 参数配置列表(再次确定应用全部参数)
    LCD_BOTTOM_CTX_MANUAL_SETUP,     // Mode=MANU/LOCK 已确认, 配置 Vset/Wset(再次确定应用全部参数)
    LCD_BOTTOM_CTX_AUTO_RUN,         // AUTO 运行: Vset/Wset 显示 nan 且不可修改
} lcd_bottom_ctx_e;

typedef enum
{
    LCD_AUTO_FIELD_MODE = 0, // 目标控制方式
    LCD_AUTO_FIELD_VGEAR,    // 平动挡位 CONST/SINE/VARY
    LCD_AUTO_FIELD_VSPEED,   // 平动 CONST: Vset 速度 / SINE,VARY: Vamp 最大幅值 m/s
    LCD_AUTO_FIELD_VFREQ,    // 平动 SINE 频率 Hz
    LCD_AUTO_FIELD_VTIME,    // 平动 VARY 每次变化间隔时间 s
    LCD_AUTO_FIELD_RGEAR,    // 转动挡位 CONST/SINE/VARY
    LCD_AUTO_FIELD_WSPEED,   // 转动 CONST: Wset 速度 / SINE,VARY: Wamp 最大幅值 rad/s
    LCD_AUTO_FIELD_WFREQ,    // 转动 SINE 频率 Hz
    LCD_AUTO_FIELD_WTIME,    // 转动 VARY 每次变化间隔时间 s
    LCD_AUTO_FIELD_COUNT,
} lcd_auto_field_e;

#define LCD_AUTO_VISIBLE_ROWS            3U
#define LCD_AUTO_VARY_VTIME_MIN_TENTHS   40   // 平动变化间隔最低 4.0s
#define LCD_AUTO_VARY_WTIME_MIN_TENTHS   50   // 转动变化间隔最低 5.0s
#define LCD_AUTO_VARY_TIME_MAX_TENTHS    600  // 变化间隔最高 60.0s
#define LCD_AUTO_VARY_TIME_STEP_TENTHS   10   // 变化间隔步进 1.0s

typedef enum
{
    LCD_ROW_STYLE_NORMAL = 0, // 普通: 标签浅灰/数值白
    LCD_ROW_STYLE_SELECTED,   // 选中: 整行黄色
    LCD_ROW_STYLE_PENDING,    // 待确定: 整行橙色(含箭头)
    LCD_ROW_STYLE_DISABLED,   // 不可修改: 数值显示 nan(浅灰)
} lcd_row_style_e;

typedef struct
{
    char label[10];
    char value[16];
    bool cursor;
    uint8_t style; // 见 lcd_row_style_e
} lcd_bottom_row_t;

static uint8_t lcd_cursor = 0U;
static uint8_t lcd_scroll_top = 0U;
static lcd_bottom_ctx_e lcd_bottom_ctx = LCD_BOTTOM_CTX_NORMAL;

// 编辑暂存值: 左/右键只改暂存值, 中间键确定后才写入靶车
static targt_car_method_e lcd_edit_target_method = Targt_Car_Lock_Method;
static int lcd_edit_translation_tenths = 0;
static int lcd_edit_rotation_tenths = 0;
static int lcd_manual_translation_tenths = 0; // MANU/LOCK 已确认的平动目标速度
static int lcd_manual_rotation_tenths = 0;    // MANU/LOCK 已确认的转动目标速度
static bool lcd_target_pending = false;
static bool lcd_auto_setup_active = false;   // Mode=AUTO 已按确定, 正在配置全部参数, 待再次确定应用
static bool lcd_manual_setup_active = false; // Mode=MANU/LOCK 已按确定, 正在配置全部参数, 待再次确定应用
static bool lcd_translation_pending = false;
static bool lcd_rotation_pending = false;

// AUTO 配置暂存值(默认: 平动匀速 0.5m/s; 转动正弦幅值 5rad/s, 频率 0.5Hz)
static targt_car_gear_e lcd_auto_vgear = Targt_Car_Gear_Constant;
static int lcd_auto_vamp_tenths = 5; // CONST 速度 / SINE,VARY 最大幅值, 0.1 m/s
static int lcd_auto_vfreq_tenths = 5; // 平动正弦频率 0.5 Hz
static int lcd_auto_vtime_tenths = 80; // 平动变化挡间隔时间 8.0 s
static targt_car_gear_e lcd_auto_rgear = Targt_Car_Gear_Sine;
static int lcd_auto_wamp_tenths = 50; // CONST 速度 / SINE,VARY 最大幅值, 0.1 rad/s
static int lcd_auto_wfreq_tenths = 5; // 转动正弦频率 0.5 Hz
static int lcd_auto_wtime_tenths = 80; // 转动变化挡间隔时间 8.0 s
static bool lcd_auto_pending[LCD_AUTO_FIELD_COUNT] = {};

// 实际速度显示值(0.1 单位, 每 LCD_ACTUAL_REFRESH_DIV 次循环刷新一次)
static int lcd_actual_translation_tenths = 0;
static int lcd_actual_rotation_tenths = 0;

static const char *lcd_method_name(targt_car_method_e method)
{
    switch (method)
    {
        case Targt_Car_Lock_Method:
            return "LOCK";
        case Targt_Car_Manual_Method:
            return "MANU";
        case Targt_Car_Pro_Auto_Method:
            return "AUTO";
        default:
            return "UNKN";
    }
}

static uint16_t lcd_method_color(targt_car_method_e method)
{
    switch (method)
    {
        case Targt_Car_Lock_Method:
            return RED;
        case Targt_Car_Manual_Method:
            return LCD_COLOR_MANU;
        case Targt_Car_Pro_Auto_Method:
            return LCD_COLOR_AUTO;
        default:
            return LCD_COLOR_UNKNOWN;
    }
}

static int lcd_speed_to_tenths(float speed, int max_tenths)
{
    if (basic_math_is_invalid_float(speed))
    {
        return 0;
    }
    const float scaled = speed * 10.0f;
    const int tenths = (scaled >= 0.0f) ? (int)(scaled + 0.5f) : (int)(scaled - 0.5f);
    return (int)basic_math_constrain(tenths, -max_tenths, max_tenths);
}

static void lcd_update_actual_speeds(void)
{
    lcd_actual_translation_tenths = lcd_speed_to_tenths(targt_car.now_translation_speed, LCD_TRANSLATION_SPEED_MAX_TENTHS);
    lcd_actual_rotation_tenths = lcd_speed_to_tenths(targt_car.now_rotation_speed, LCD_ROTATION_SPEED_MAX_TENTHS);
}

static targt_car_method_e lcd_get_actual_target_method(void)
{
    return targt_car.target_method_valid ? targt_car.target_method : targt_car.now_method;
}

static const char *lcd_gear_name(targt_car_gear_e gear)
{
    switch (gear)
    {
        case Targt_Car_Gear_Constant:
            return "CONST";
        case Targt_Car_Gear_Sine:
            return "SINE";
        case Targt_Car_Gear_Varying:
            return "VARY";
        default:
            return "STOP";
    }
}

static uint8_t lcd_auto_build_items(uint8_t *items)
{
    uint8_t count = 0U;
    items[count++] = (uint8_t)LCD_AUTO_FIELD_MODE;
    items[count++] = (uint8_t)LCD_AUTO_FIELD_VGEAR;
    switch (lcd_auto_vgear)
    {
        case Targt_Car_Gear_Sine:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_VSPEED; // Vamp
            items[count++] = (uint8_t)LCD_AUTO_FIELD_VFREQ;
            break;
        case Targt_Car_Gear_Varying:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_VSPEED; // Vamp 最大幅值
            items[count++] = (uint8_t)LCD_AUTO_FIELD_VTIME;  // 变化间隔时间
            break;
        case Targt_Car_Gear_Constant:
        default:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_VSPEED; // Vset
            break;
    }
    items[count++] = (uint8_t)LCD_AUTO_FIELD_RGEAR;
    switch (lcd_auto_rgear)
    {
        case Targt_Car_Gear_Sine:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WSPEED; // Wamp
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WFREQ;
            break;
        case Targt_Car_Gear_Varying:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WSPEED; // Wamp 最大幅值
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WTIME;  // 变化间隔时间
            break;
        case Targt_Car_Gear_Constant:
        default:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WSPEED; // Wset
            break;
    }
    return count;
}

static void lcd_auto_config_reset_defaults(void)
{
    lcd_auto_vgear = Targt_Car_Gear_Constant;
    lcd_auto_vamp_tenths = 5; // 0.5 m/s
    lcd_auto_vfreq_tenths = 5; // 0.5 Hz
    lcd_auto_vtime_tenths = 80; // 8.0 s
    lcd_auto_rgear = Targt_Car_Gear_Sine;
    lcd_auto_wamp_tenths = 50; // 5.0 rad/s
    lcd_auto_wfreq_tenths = 5; // 0.5 Hz
    lcd_auto_wtime_tenths = 80; // 8.0 s
    memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
}

static lcd_bottom_ctx_e lcd_get_bottom_context(void)
{
    if (!lcd_target_pending && !lcd_auto_setup_active && !lcd_manual_setup_active)
    {
        lcd_edit_target_method = lcd_get_actual_target_method();
    }

    if (lcd_auto_setup_active && (targt_car.now_method != Targt_Car_Pro_Auto_Method))
    {
        return LCD_BOTTOM_CTX_AUTO_CONFIG;
    }

    if (lcd_manual_setup_active)
    {
        return LCD_BOTTOM_CTX_MANUAL_SETUP;
    }

    if ((targt_car.now_method == Targt_Car_Pro_Auto_Method) ||
        (lcd_get_actual_target_method() == Targt_Car_Pro_Auto_Method))
    {
        return LCD_BOTTOM_CTX_AUTO_RUN;
    }
    return LCD_BOTTOM_CTX_NORMAL;
}

static void lcd_apply_manual_speeds_to_target(void);

static void lcd_enter_auto_setup(void)
{
    lcd_auto_setup_active = true;
    lcd_manual_setup_active = false;
    lcd_target_pending = false;
    lcd_edit_target_method = Targt_Car_Pro_Auto_Method;
    lcd_auto_config_reset_defaults();
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_cursor = 1U; // 模式已确定, 光标直接进入首个配置参数 VGear
    lcd_scroll_top = 0U;
}

static bool lcd_is_lock_view(lcd_bottom_ctx_e ctx)
{
    if (ctx == LCD_BOTTOM_CTX_MANUAL_SETUP)
    {
        return (lcd_edit_target_method == Targt_Car_Lock_Method);
    }
    if (ctx == LCD_BOTTOM_CTX_NORMAL)
    {
        return (lcd_get_actual_target_method() == Targt_Car_Lock_Method);
    }
    return false;
}

static void lcd_enter_manual_setup(targt_car_method_e method)
{
    lcd_manual_setup_active = true;
    lcd_auto_setup_active = false;
    lcd_target_pending = false;
    lcd_edit_target_method = method;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_edit_translation_tenths = lcd_manual_translation_tenths;
    lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
    lcd_cursor = 1U; // 模式已确定, 光标直接进入首个配置参数 Vset
    lcd_scroll_top = 0U;
}

static void lcd_apply_lock_mode(void)
{
    // LOCK 无可配置参数, 确定后直接生效: Vset/Wset 置 0 且不可修改, 目标速度/挡位清零
    lcd_manual_translation_tenths = 0;
    lcd_manual_rotation_tenths = 0;
    lcd_edit_translation_tenths = 0;
    lcd_edit_rotation_tenths = 0;
    lcd_auto_setup_active = false;
    lcd_manual_setup_active = false;
    lcd_target_pending = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
    targt_car_set_target_method(Targt_Car_Lock_Method);
}

static void lcd_confirm_manual_setup(void)
{
    lcd_manual_translation_tenths = lcd_edit_translation_tenths;
    lcd_manual_rotation_tenths = lcd_edit_rotation_tenths;
    lcd_apply_manual_speeds_to_target();
    targt_car_set_target_method(lcd_edit_target_method);
    lcd_manual_setup_active = false;
    lcd_target_pending = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_cursor = 0U; // 参数确认完成后选择指针回到 Mode 项
}

static void lcd_sync_ui_state(void)
{
    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();
    const lcd_bottom_ctx_e prev_ctx = lcd_bottom_ctx;
    if (ctx != lcd_bottom_ctx)
    {
        lcd_bottom_ctx = ctx;
        lcd_scroll_top = 0U;
        if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
        {
            if (!lcd_auto_setup_active)
            {
                lcd_enter_auto_setup();
            }
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
        }
        else if (ctx == LCD_BOTTOM_CTX_MANUAL_SETUP)
        {
            lcd_auto_setup_active = false;
            if (!lcd_manual_setup_active)
            {
                lcd_enter_manual_setup(lcd_edit_target_method);
            }
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
        }
        else if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
        {
            lcd_auto_setup_active = false;
            lcd_manual_setup_active = false;
            lcd_cursor = 0U;
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        }
        else
        {
            lcd_auto_setup_active = false;
            lcd_manual_setup_active = false;
            if (lcd_cursor > 2U)
            {
                lcd_cursor = 0U;
            }
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
            // 从 AUTO 被外部切回 MANU 时恢复屏幕保存的手动目标速度; LOCK 固定为 0
            if ((prev_ctx == LCD_BOTTOM_CTX_AUTO_RUN) &&
                (lcd_get_actual_target_method() != Targt_Car_Lock_Method))
            {
                lcd_apply_manual_speeds_to_target();
            }
        }
    }

    if (ctx == LCD_BOTTOM_CTX_NORMAL)
    {
        if (lcd_is_lock_view(ctx))
        {
            lcd_manual_translation_tenths = 0;
            lcd_manual_rotation_tenths = 0;
            lcd_edit_translation_tenths = 0;
            lcd_edit_rotation_tenths = 0;
        }
        else
        {
            if (!lcd_translation_pending)
            {
                lcd_manual_translation_tenths = lcd_speed_to_tenths(targt_car.translation_gear.speed, LCD_TRANSLATION_SPEED_MAX_TENTHS);
                lcd_edit_translation_tenths = lcd_manual_translation_tenths;
            }
            if (!lcd_rotation_pending)
            {
                lcd_manual_rotation_tenths = lcd_speed_to_tenths(targt_car.rotation_gear.speed, LCD_ROTATION_SPEED_MAX_TENTHS);
                lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
            }
        }
    }
    else if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
    {
        lcd_cursor = 0U;
    }
}

static void lcd_apply_manual_speeds_to_target(void)
{
    targt_car_set_translation_speed((float)lcd_manual_translation_tenths / 10.0f);
    targt_car_set_rotation_speed((float)lcd_manual_rotation_tenths / 10.0f);
}

static void lcd_apply_auto_config_to_target(void)
{
    const float vfreq = (float)lcd_auto_vfreq_tenths / 10.0f;
    const float vamp = (float)lcd_auto_vamp_tenths / 10.0f;
    if (lcd_auto_vgear == Targt_Car_Gear_Varying)
    {
        const float vtime = (float)lcd_auto_vtime_tenths / 10.0f;
        targt_car_set_translation_varying(basic_math_abs(vamp), vtime);
    }
    else
    {
        targt_car_set_translation_gear(lcd_auto_vgear, vamp, vfreq);
    }

    const float wfreq = (float)lcd_auto_wfreq_tenths / 10.0f;
    const float wamp = (float)lcd_auto_wamp_tenths / 10.0f;
    if (lcd_auto_rgear == Targt_Car_Gear_Varying)
    {
        const float wtime = (float)lcd_auto_wtime_tenths / 10.0f;
        targt_car_set_rotation_varying(basic_math_abs(wamp), wtime);
    }
    else
    {
        targt_car_set_rotation_gear(lcd_auto_rgear, wamp, wfreq);
    }
}

static void lcd_adjust_target_method(int direction)
{
    if (!lcd_target_pending)
    {
        lcd_edit_target_method = lcd_get_actual_target_method();
    }
    int method = (int)lcd_edit_target_method + direction;
    if (method < (int)Targt_Car_Lock_Method)
    {
        method = (int)Targt_Car_Pro_Auto_Method;
    }
    else if (method > (int)Targt_Car_Pro_Auto_Method)
    {
        method = (int)Targt_Car_Lock_Method;
    }
    lcd_edit_target_method = (targt_car_method_e)method;
    lcd_target_pending = true;
}

static void lcd_adjust_translation_speed(int direction)
{
    if (!lcd_translation_pending)
    {
        lcd_edit_translation_tenths = lcd_manual_translation_tenths;
    }
    int tenths = lcd_edit_translation_tenths + direction * LCD_TRANSLATION_SPEED_STEP_TENTHS;
    lcd_edit_translation_tenths = (int)basic_math_constrain(tenths, -LCD_TRANSLATION_SPEED_MAX_TENTHS, LCD_TRANSLATION_SPEED_MAX_TENTHS);
    lcd_translation_pending = true;
}

static void lcd_adjust_rotation_speed(int direction)
{
    if (!lcd_rotation_pending)
    {
        lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
    }
    int tenths = lcd_edit_rotation_tenths + direction * LCD_ROTATION_SPEED_STEP_TENTHS;
    lcd_edit_rotation_tenths = (int)basic_math_constrain(tenths, -LCD_ROTATION_SPEED_MAX_TENTHS, LCD_ROTATION_SPEED_MAX_TENTHS);
    lcd_rotation_pending = true;
}

static targt_car_gear_e lcd_cycle_gear(targt_car_gear_e gear, int direction)
{
    static const targt_car_gear_e gears[3] = {
        Targt_Car_Gear_Constant,
        Targt_Car_Gear_Sine,
        Targt_Car_Gear_Varying,
    };
    uint8_t index = 0U;
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if (gears[i] == gear)
        {
            index = i;
            break;
        }
    }
    int next = (int)index + direction;
    if (next < 0)
    {
        next = 2;
    }
    else if (next > 2)
    {
        next = 0;
    }
    return gears[next];
}

static void lcd_adjust_auto_item(uint8_t item, int direction)
{
    switch (item)
    {
        case LCD_AUTO_FIELD_VGEAR:
            lcd_auto_vgear = lcd_cycle_gear(lcd_auto_vgear, direction);
            if ((lcd_auto_vgear == Targt_Car_Gear_Varying) && (lcd_auto_vamp_tenths < 0))
            {
                lcd_auto_vamp_tenths = -lcd_auto_vamp_tenths;
                lcd_auto_pending[LCD_AUTO_FIELD_VSPEED] = true;
            }
            lcd_auto_pending[item] = true;
            break;

        case LCD_AUTO_FIELD_VSPEED:
        {
            const int lower = (lcd_auto_vgear == Targt_Car_Gear_Varying) ? 0 : -LCD_TRANSLATION_SPEED_MAX_TENTHS;
            const int tenths = lcd_auto_vamp_tenths + direction;
            lcd_auto_vamp_tenths = (int)basic_math_constrain(tenths, lower, LCD_TRANSLATION_SPEED_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_VFREQ:
        {
            const int tenths = lcd_auto_vfreq_tenths + direction;
            lcd_auto_vfreq_tenths = (int)basic_math_constrain(tenths, 1, 50);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_VTIME:
        {
            const int tenths = lcd_auto_vtime_tenths + direction * LCD_AUTO_VARY_TIME_STEP_TENTHS;
            lcd_auto_vtime_tenths = (int)basic_math_constrain(tenths, LCD_AUTO_VARY_VTIME_MIN_TENTHS, LCD_AUTO_VARY_TIME_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_RGEAR:
            lcd_auto_rgear = lcd_cycle_gear(lcd_auto_rgear, direction);
            if ((lcd_auto_rgear == Targt_Car_Gear_Varying) && (lcd_auto_wamp_tenths < 0))
            {
                lcd_auto_wamp_tenths = -lcd_auto_wamp_tenths;
                lcd_auto_pending[LCD_AUTO_FIELD_WSPEED] = true;
            }
            lcd_auto_pending[item] = true;
            break;

        case LCD_AUTO_FIELD_WSPEED:
        {
            const int lower = (lcd_auto_rgear == Targt_Car_Gear_Varying) ? 0 : -LCD_ROTATION_SPEED_MAX_TENTHS;
            const int tenths = lcd_auto_wamp_tenths + direction * LCD_ROTATION_SPEED_STEP_TENTHS;
            lcd_auto_wamp_tenths = (int)basic_math_constrain(tenths, lower, LCD_ROTATION_SPEED_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_WFREQ:
        {
            // 频率单位 0.1Hz, 范围 0.1~5.0Hz
            const int tenths = lcd_auto_wfreq_tenths + direction;
            lcd_auto_wfreq_tenths = (int)basic_math_constrain(tenths, 1, 50);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_WTIME:
        {
            const int tenths = lcd_auto_wtime_tenths + direction * LCD_AUTO_VARY_TIME_STEP_TENTHS;
            lcd_auto_wtime_tenths = (int)basic_math_constrain(tenths, LCD_AUTO_VARY_WTIME_MIN_TENTHS, LCD_AUTO_VARY_TIME_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        default:
            break;
    }
}

static void lcd_auto_clamp_view(void)
{
    uint8_t items[LCD_AUTO_FIELD_COUNT];
    const uint8_t count = lcd_auto_build_items(items);
    if (lcd_cursor >= count)
    {
        lcd_cursor = (uint8_t)(count - 1U);
    }
    if (lcd_scroll_top >= count)
    {
        lcd_scroll_top = 0U;
    }
    const uint8_t max_top = (count > LCD_AUTO_VISIBLE_ROWS) ? (uint8_t)(count - LCD_AUTO_VISIBLE_ROWS) : 0U;
    if (lcd_cursor < lcd_scroll_top)
    {
        lcd_scroll_top = lcd_cursor;
    }
    else if (lcd_cursor >= (uint8_t)(lcd_scroll_top + LCD_AUTO_VISIBLE_ROWS))
    {
        lcd_scroll_top = (uint8_t)(lcd_cursor - (LCD_AUTO_VISIBLE_ROWS - 1U));
    }
    if (lcd_scroll_top > max_top)
    {
        lcd_scroll_top = max_top;
    }
}

static void lcd_confirm_current_item(void)
{
    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();

    if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
    {
        // 模式已确认, 配置参数选好后按一次确定: 应用全部参数并启动 AUTO
        lcd_apply_auto_config_to_target();
        targt_car_set_target_method(Targt_Car_Pro_Auto_Method);
        lcd_auto_setup_active = false;
        lcd_target_pending = false;
        memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        return;
    }

    if (ctx == LCD_BOTTOM_CTX_MANUAL_SETUP)
    {
        // 模式已确认, 配置参数选好后按一次确定: 应用模式与全部手动速度参数
        lcd_confirm_manual_setup();
        return;
    }

    if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
    {
        if (lcd_cursor == 0U)
        {
            if (!lcd_target_pending)
            {
                lcd_edit_target_method = lcd_get_actual_target_method();
            }
            if (lcd_edit_target_method == Targt_Car_Pro_Auto_Method)
            {
                targt_car_set_target_method(Targt_Car_Pro_Auto_Method);
                lcd_target_pending = false;
            }
            else if (lcd_edit_target_method == Targt_Car_Lock_Method)
            {
                // LOCK 无可配置参数, 直接生效
                lcd_apply_lock_mode();
            }
            else
            {
                // 首次确定仅确认模式选择并进入手动速度配置, 暂不切换
                lcd_enter_manual_setup(lcd_edit_target_method);
            }
        }
        return;
    }

    switch (lcd_cursor)
    {
        case LCD_AUTO_FIELD_MODE:
            if (!lcd_target_pending)
            {
                lcd_edit_target_method = lcd_get_actual_target_method();
            }
            if (lcd_edit_target_method == Targt_Car_Pro_Auto_Method)
            {
                // 首次确定仅确认模式选择并进入参数配置, 不立即启动 AUTO
                lcd_enter_auto_setup();
            }
            else if (lcd_edit_target_method == Targt_Car_Lock_Method)
            {
                // LOCK 无可配置参数, 确定后直接生效(目标速度/挡位清零)
                lcd_apply_lock_mode();
            }
            else
            {
                // MANU: 先确认模式, 再配置并一次确定全部参数
                lcd_enter_manual_setup(lcd_edit_target_method);
            }
            break;

        case 1U:
        case 2U:
            // 一次确定应用当前全部手动速度配置
            lcd_manual_translation_tenths = lcd_edit_translation_tenths;
            lcd_manual_rotation_tenths = lcd_edit_rotation_tenths;
            lcd_apply_manual_speeds_to_target();
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            lcd_cursor = 0U; // 参数确认完成后选择指针回到 Mode 项
            break;

        default:
            break;
    }
}

static void lcd_move_cursor(int direction)
{
    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();
    if ((ctx == LCD_BOTTOM_CTX_AUTO_RUN) || lcd_is_lock_view(ctx))
    {
        lcd_cursor = 0U;
        lcd_scroll_top = 0U;
        return;
    }

    uint8_t auto_items[LCD_AUTO_FIELD_COUNT];
    const uint8_t count = (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
                              ? lcd_auto_build_items(auto_items)
                              : 3U;
    int next = (int)lcd_cursor + direction;
    if (next < 0)
    {
        next = (int)count - 1;
    }
    else if (next >= (int)count)
    {
        next = 0;
    }
    lcd_cursor = (uint8_t)next;

    if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
    {
        lcd_auto_clamp_view();
    }
    else
    {
        lcd_scroll_top = 0U;
    }
}

static void lcd_handle_key(lcd_key_t key)
{
    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();
    switch (key)
    {
        case LCD_KEY_UP:
            lcd_move_cursor(-1);
            break;

        case LCD_KEY_DOWN:
            lcd_move_cursor(1);
            break;

        case LCD_KEY_LEFT:
        case LCD_KEY_RIGHT:
        {
            const int direction = (key == LCD_KEY_RIGHT) ? 1 : -1;
            if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
            {
                uint8_t items[LCD_AUTO_FIELD_COUNT];
                const uint8_t count = lcd_auto_build_items(items);
                if ((lcd_cursor < count) && (items[lcd_cursor] != (uint8_t)LCD_AUTO_FIELD_MODE))
                {
                    lcd_adjust_auto_item(items[lcd_cursor], direction);
                    lcd_auto_clamp_view();
                }
            }
            else if (ctx == LCD_BOTTOM_CTX_MANUAL_SETUP)
            {
                if (lcd_cursor == 1U)
                {
                    lcd_adjust_translation_speed(direction);
                }
                else if (lcd_cursor == 2U)
                {
                    lcd_adjust_rotation_speed(direction);
                }
            }
            else if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
            {
                if (lcd_cursor == 0U)
                {
                    lcd_adjust_target_method(direction);
                }
            }
            else
            {
                switch (lcd_cursor)
                {
                    case 0U:
                        lcd_adjust_target_method(direction);
                        break;
                    case 1U:
                        lcd_adjust_translation_speed(direction);
                        break;
                    case 2U:
                        lcd_adjust_rotation_speed(direction);
                        break;
                    default:
                        break;
                }
            }
            break;
        }

        case LCD_KEY_PRESS:
            // 中间键确定: 配置阶段一次应用全部参数, 普通阶段确定模式或应用全部手动速度
            lcd_confirm_current_item();
            break;

        default:
            break;
    }
}

static void lcd_format_speed_value(char *buf, size_t buf_size, int tenths, const char *unit)
{
    const char sign = (tenths < 0) ? '-' : '+';
    const int abs_tenths = (tenths < 0) ? -tenths : tenths;
    snprintf(buf, buf_size, "%c%d.%d%s", sign, abs_tenths / 10, abs_tenths % 10, unit);
}

static void lcd_draw_right_field(uint16_t y, const char *text, uint16_t color, uint8_t width)
{
    char buf[20];
    size_t len = strlen(text);
    if (len > width)
    {
        len = width;
    }
    const uint8_t pad = (uint8_t)(width - len);
    for (uint8_t i = 0U; i < pad; i++)
    {
        buf[i] = ' ';
    }
    memcpy(&buf[pad], text, len);
    buf[width] = '\0';
    const uint16_t x = (uint16_t)(LCD_VALUE_RIGHT_X - width * LCD_CHAR_W);
    LCD_ShowString(x, y, (const uint8_t *)buf, color, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
}

static void lcd_render_static(void)
{
    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
    LCD_DrawLine(LCD_MARGIN_X, LCD_SEP_Y, (uint16_t)(LCD_W - LCD_MARGIN_X - 1U), LCD_SEP_Y, GRAY);
}

static void lcd_render_state_row(targt_car_method_e now_method, bool rc_online)
{
    // 整行先清空，避免旧帧字符在固定域之外残留
    LCD_Fill(0, LCD_STATE_Y, LCD_W, (uint16_t)(LCD_STATE_Y + LCD_FONT_SIZE), BLACK);

    // 左半区(0..139): State + 四字母模式值(LOCK/MANU/AUTO), 不同状态用不同颜色区分
    LCD_ShowString(LCD_MARGIN_X, LCD_STATE_Y, (const uint8_t *)"State", LGRAY, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    LCD_ShowString((uint16_t)(LCD_MARGIN_X + 6U * LCD_CHAR_W), LCD_STATE_Y,
                   (const uint8_t *)lcd_method_name(now_method), lcd_method_color(now_method), BLACK,
                   (uint8_t)LCD_FONT_SIZE, 0);

    // 右半区(140..279): RC ON / RC OFF, 固定 6 字符域在右半区居中
    const char *rc_state = rc_online ? "ON" : "OFF";
    LCD_ShowString(LCD_RC_FIELD_X, LCD_STATE_Y, (const uint8_t *)"RC ", LGRAY, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    LCD_ShowString((uint16_t)(LCD_RC_FIELD_X + 3U * LCD_CHAR_W), LCD_STATE_Y,
                   (const uint8_t *)rc_state, rc_online ? GREEN : RED, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
}

static void lcd_render_reading_row(uint16_t y, const char *label, const char *value)
{
    LCD_ShowString(LCD_MARGIN_X, y, (const uint8_t *)label, LGRAY, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    lcd_draw_right_field(y, value, CYAN, LCD_VALUE_FIELD_W);
}

static void lcd_render_act_translation_row(int tenths)
{
    char value[24];
    lcd_format_speed_value(value, sizeof(value), tenths, "m/s");
    lcd_render_reading_row(LCD_ACT_TRANS_Y, "Vnow", value);
}

static void lcd_render_act_rotation_row(int tenths)
{
    char value[24];
    lcd_format_speed_value(value, sizeof(value), tenths, "rad/s");
    lcd_render_reading_row(LCD_ACT_ROT_Y, "Wnow", value);
}

static void lcd_format_frequency_value(char *buf, size_t buf_size, int tenths)
{
    snprintf(buf, buf_size, "%d.%dHz", tenths / 10, tenths % 10);
}

static void lcd_format_time_value(char *buf, size_t buf_size, int tenths)
{
    snprintf(buf, buf_size, "%d.%ds", tenths / 10, tenths % 10);
}

static void lcd_init_bottom_row(lcd_bottom_row_t *row, const char *label, const char *value,
                                bool cursor, bool pending, bool disabled)
{
    memset(row, 0, sizeof(*row));
    (void)snprintf(row->label, sizeof(row->label), "%s", label);
    (void)snprintf(row->value, sizeof(row->value), "%s", value);
    row->cursor = cursor;
    if (pending)
    {
        row->style = LCD_ROW_STYLE_PENDING;
    }
    else if (cursor)
    {
        row->style = LCD_ROW_STYLE_SELECTED;
    }
    else if (disabled)
    {
        row->style = LCD_ROW_STYLE_DISABLED;
    }
    else
    {
        row->style = LCD_ROW_STYLE_NORMAL;
    }
}

static void lcd_render_bottom_row(uint16_t y, const lcd_bottom_row_t &row)
{
    uint16_t label_color;
    uint16_t value_color;
    uint16_t cursor_color;
    if (row.style == LCD_ROW_STYLE_PENDING)
    {
        label_color = LCD_COLOR_PENDING;
        value_color = LCD_COLOR_PENDING;
        cursor_color = LCD_COLOR_PENDING;
    }
    else if (row.style == LCD_ROW_STYLE_SELECTED)
    {
        label_color = YELLOW;
        value_color = YELLOW;
        cursor_color = YELLOW;
    }
    else
    {
        label_color = LGRAY;
        value_color = (row.style == LCD_ROW_STYLE_DISABLED) ? LGRAY : WHITE;
        cursor_color = YELLOW;
    }

    if (row.cursor)
    {
        LCD_ShowString(LCD_CURSOR_X, y, (const uint8_t *)">", cursor_color, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    }
    else
    {
        // 未选中时清空光标格, 避免旧 '>' 箭头残留
        LCD_Fill(LCD_CURSOR_X, y, (uint16_t)(LCD_CURSOR_X + LCD_CHAR_W),
                 (uint16_t)(y + LCD_FONT_SIZE), BLACK);
    }
    char label_buf[12];
    const size_t label_len = strlen(row.label);
    constexpr uint8_t label_width = 8U;
    const size_t copy_len = (label_len > label_width) ? label_width : label_len;
    memcpy(label_buf, row.label, copy_len);
    for (uint8_t i = (uint8_t)copy_len; i < label_width; i++)
    {
        label_buf[i] = ' ';
    }
    label_buf[label_width] = '\0';
    LCD_ShowString(LCD_MARGIN_X, y, (const uint8_t *)label_buf, label_color, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    lcd_draw_right_field(y, row.value, value_color, LCD_VALUE_FIELD_W);
}

static void lcd_build_bottom_rows(lcd_bottom_row_t rows[3])
{
    for (uint8_t i = 0U; i < 3U; i++)
    {
        memset(&rows[i], 0, sizeof(rows[i]));
    }

    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();
    char value[24];

    if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
    {
        uint8_t auto_items[LCD_AUTO_FIELD_COUNT];
        const uint8_t auto_count = lcd_auto_build_items(auto_items);
        for (uint8_t r = 0U; r < LCD_AUTO_VISIBLE_ROWS; r++)
        {
            const uint8_t pos = (uint8_t)(lcd_scroll_top + r);
            if (pos >= auto_count)
            {
                continue;
            }
            const uint8_t field = auto_items[pos];
            const bool selected = (lcd_cursor == pos);
            switch (field)
            {
                case LCD_AUTO_FIELD_MODE:
                    lcd_init_bottom_row(&rows[r], "Mode", lcd_method_name(lcd_edit_target_method),
                                        selected, false, false);
                    break;

                case LCD_AUTO_FIELD_VGEAR:
                    lcd_init_bottom_row(&rows[r], "VGear", lcd_gear_name(lcd_auto_vgear),
                                        selected, lcd_auto_pending[field], false);
                    break;

                case LCD_AUTO_FIELD_VSPEED:
                {
                    const char *label = (lcd_auto_vgear == Targt_Car_Gear_Constant) ? "Vset" : "Vamp";
                    lcd_format_speed_value(value, sizeof(value), lcd_auto_vamp_tenths, "m/s");
                    lcd_init_bottom_row(&rows[r], label, value, selected, lcd_auto_pending[field], false);
                    break;
                }

                case LCD_AUTO_FIELD_VFREQ:
                    lcd_format_frequency_value(value, sizeof(value), lcd_auto_vfreq_tenths);
                    lcd_init_bottom_row(&rows[r], "Vfrq", value, selected, lcd_auto_pending[field], false);
                    break;

                case LCD_AUTO_FIELD_VTIME:
                    lcd_format_time_value(value, sizeof(value), lcd_auto_vtime_tenths);
                    lcd_init_bottom_row(&rows[r], "Vtime", value, selected, lcd_auto_pending[field], false);
                    break;

                case LCD_AUTO_FIELD_RGEAR:
                    lcd_init_bottom_row(&rows[r], "RGear", lcd_gear_name(lcd_auto_rgear),
                                        selected, lcd_auto_pending[field], false);
                    break;

                case LCD_AUTO_FIELD_WSPEED:
                {
                    const char *label = (lcd_auto_rgear == Targt_Car_Gear_Constant) ? "Wset" : "Wamp";
                    lcd_format_speed_value(value, sizeof(value), lcd_auto_wamp_tenths, "rad/s");
                    lcd_init_bottom_row(&rows[r], label, value, selected, lcd_auto_pending[field], false);
                    break;
                }

                case LCD_AUTO_FIELD_WFREQ:
                    lcd_format_frequency_value(value, sizeof(value), lcd_auto_wfreq_tenths);
                    lcd_init_bottom_row(&rows[r], "Wfrq", value, selected, lcd_auto_pending[field], false);
                    break;

                case LCD_AUTO_FIELD_WTIME:
                    lcd_format_time_value(value, sizeof(value), lcd_auto_wtime_tenths);
                    lcd_init_bottom_row(&rows[r], "Wtime", value, selected, lcd_auto_pending[field], false);
                    break;

                default:
                    break;
            }
        }
        return;
    }

    const bool auto_run = (ctx == LCD_BOTTOM_CTX_AUTO_RUN);
    const bool lock_view = lcd_is_lock_view(ctx);
    lcd_init_bottom_row(&rows[0], "Mode", lcd_method_name(lcd_edit_target_method),
                        lcd_cursor == 0U, lcd_target_pending, false);
    if (auto_run)
    {
        lcd_init_bottom_row(&rows[1], "Vset", "nan", false, false, true);
        lcd_init_bottom_row(&rows[2], "Wset", "nan", false, false, true);
    }
    else if (lock_view)
    {
        lcd_format_speed_value(value, sizeof(value), 0, "m/s");
        lcd_init_bottom_row(&rows[1], "Vset", value, false, false, true);
        lcd_format_speed_value(value, sizeof(value), 0, "rad/s");
        lcd_init_bottom_row(&rows[2], "Wset", value, false, false, true);
    }
    else
    {
        lcd_format_speed_value(value, sizeof(value), lcd_edit_translation_tenths, "m/s");
        lcd_init_bottom_row(&rows[1], "Vset", value, lcd_cursor == 1U, lcd_translation_pending, false);
        lcd_format_speed_value(value, sizeof(value), lcd_edit_rotation_tenths, "rad/s");
        lcd_init_bottom_row(&rows[2], "Wset", value, lcd_cursor == 2U, lcd_rotation_pending, false);
    }
}

static bool lcd_bottom_row_equal(const lcd_bottom_row_t &a, const lcd_bottom_row_t &b)
{
    return (a.cursor == b.cursor) &&
           (a.style == b.style) &&
           (strcmp(a.label, b.label) == 0) &&
           (strcmp(a.value, b.value) == 0);
}

static void lcd_refresh_view(void)
{
    static bool initialized = false;
    static targt_car_method_e last_now_method = Targt_Car_Lock_Method;
    static bool last_rc_online = false;
    static int last_actual_translation_tenths = 0;
    static int last_actual_rotation_tenths = 0;
    static lcd_bottom_row_t last_rows[3] = {};
    static const uint16_t row_y[3] = {LCD_MODE_Y, LCD_SET_TRANS_Y, LCD_SET_ROT_Y};

    lcd_sync_ui_state();

    const bool rc_online = (targt_car.crsf != nullptr) && (targt_car.crsf->get_connection_status() == CRSF_STATUS_CONNECTED);
    if (!initialized || (last_now_method != targt_car.now_method) || (last_rc_online != rc_online))
    {
        lcd_render_state_row(targt_car.now_method, rc_online);
        last_now_method = targt_car.now_method;
        last_rc_online = rc_online;
    }

    if (!initialized || (last_actual_translation_tenths != lcd_actual_translation_tenths))
    {
        lcd_render_act_translation_row(lcd_actual_translation_tenths);
        last_actual_translation_tenths = lcd_actual_translation_tenths;
    }

    if (!initialized || (last_actual_rotation_tenths != lcd_actual_rotation_tenths))
    {
        lcd_render_act_rotation_row(lcd_actual_rotation_tenths);
        last_actual_rotation_tenths = lcd_actual_rotation_tenths;
    }

    lcd_bottom_row_t rows[3];
    lcd_build_bottom_rows(rows);
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if (!initialized || !lcd_bottom_row_equal(rows[i], last_rows[i]))
        {
            lcd_render_bottom_row(row_y[i], rows[i]);
            last_rows[i] = rows[i];
        }
    }

    initialized = true;
}

extern "C" void lcd_show_task(void *argument)
{
    (void)argument;

    LCD_Init(); // LCD 初始化(SPI1)
    lcd_render_static();
    lcd_auto_config_reset_defaults();

    lcd_key_t last_key = LCD_KEY_NONE;
    uint8_t actual_refresh_div = 0U;

    for (;;)
    {
        const lcd_key_t key = get_lcd_key_state();
        if ((key != LCD_KEY_NONE) && (key != last_key))
        {
            lcd_handle_key(key);
        }
        last_key = key;

        if (actual_refresh_div == 0U)
        {
            lcd_update_actual_speeds();
        }
        actual_refresh_div = (uint8_t)((actual_refresh_div + 1U) % LCD_ACTUAL_REFRESH_DIV);

        lcd_refresh_view();

        osDelay(5);
    }
}
