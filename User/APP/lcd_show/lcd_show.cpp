/**
 * @file lcd_show.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车 LCD 显示与设置实现
 * @note  页面布局(280x240 横屏, 纯黑背景, 全部统一 24 号字):
 *          State LOCK    RC OFF     顶部左右各半屏: 左半 State + 4字母模式(LOCK/MANU/AUTO), 右半 RC ON/OFF
 *          Vnow                           +0.9m/s    当前实际平动速度(蓝色=平动电机在线, 红色=离线, 100ms 刷新)
 *          Wnow                          +3.5rad/s   当前实际转动角速度(蓝色=转动电机在线, 红色=离线, 100ms 刷新)
 *          ────────────────────────────────────────   细分隔线
 *          > Mode                            LOCK    目标控制方式(左标签右数值)
 *          Vset                           +1.2m/s    目标平动速度
 *          Wset                          -3.5rad/s   目标转动角速度
 *        当前值在上(Vnow/Wnow 按电机在线状态分色: 在线蓝/离线红), 目标值在下(白色, 选中黄色+'>'光标, 待确定橙色), 颜色区分, 字号统一。
 *        上/下键选择条目, 左/右键调整(暂存, 未确定项以橙色显示), 中间键(Press)确定当前条目并生效。
 *        MANU/AUTO 流程: 箭头在 Mode 行左右键切换模式时立即显示所选模式的配置界面(MANU 显示 Vset/Wset,
 *        AUTO 显示按 VGear/RGear 动态生成的挡位配置列表), 未确定前 Mode 行呈橙色待确定, 靶车目标方式与速度不变;
 *        第一次按确定仅确认模式选择并进入参数配置(光标落在首个参数), 期间目标方式与目标速度仍维持上次已确认值,
 *        参数选好后按一次确定统一应用全部参数并生效; LOCK 无可配置参数, 确定后直接生效并将 Vset/Wset 清零锁定为不可修改。
 *        电机离线轴约束(平动/转动分别判断): 离线轴目标速度保持 0、挡位参数保持默认配置,
 *        MANU 下该轴速度固定 +0.0 且不可修改; 离线轴参数行可被选中但显示浅灰,
 *        左右键调整/中间键确认均被忽略; 在线轴参数可正常修改、配置与确认。
 *        非LOCK模式下双击中间确定键(500ms 内两次按下): 紧急切 LOCK, 目标速度经斜坡平滑降至 0,
 *        屏幕立即切到 LOCK 界面并显示设定速度 0。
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
    LCD_BOTTOM_CTX_AUTO_CONFIG,      // 选中或已确认 AUTO 待应用参数: AUTO 配置列表
    LCD_BOTTOM_CTX_AUTO_RUN,         // AUTO 运行: Vset/Wset 显示 nan 且不可修改
} lcd_bottom_ctx_e;

typedef enum
{
    LCD_AUTO_FIELD_MODE = 0, // 目标控制方式
    LCD_AUTO_FIELD_VGEAR,    // 平动挡位 CONST/SINE/VARY
    LCD_AUTO_FIELD_VSPEED,   // 平动 CONST: Vset 速度 / SINE,VARY: Vamp 最大幅值 m/s
    LCD_AUTO_FIELD_VFREQ,    // 平动 SINE 频率 Hz
    LCD_AUTO_FIELD_VTIME,    // 平动 VARY 每次变化间隔时间 s
    LCD_AUTO_FIELD_RGEAR,    // 转动挡位 CONST/SINE/VARY/RAND
    LCD_AUTO_FIELD_WSPEED,   // 转动 CONST: Wset 速度 / SINE,VARY,RAND: Wamp 最大幅值 rad/s
    LCD_AUTO_FIELD_WFREQ,    // 转动 SINE 频率 Hz
    LCD_AUTO_FIELD_WTIME,    // 转动 VARY/RAND 变化/更新间隔时间 s
    LCD_AUTO_FIELD_COUNT,
} lcd_auto_field_e;

#define LCD_AUTO_VISIBLE_ROWS            3U
#define LCD_AUTO_VARY_VTIME_MIN_TENTHS   40   // 平动变化间隔最低 4.0s
#define LCD_AUTO_VARY_WTIME_MIN_TENTHS   50   // 转动变化间隔最低 5.0s
#define LCD_AUTO_VARY_TIME_MAX_TENTHS    600  // 变化间隔最高 60.0s
#define LCD_AUTO_VARY_TIME_STEP_TENTHS   10   // 变化间隔步进 1.0s
#define LCD_EMERGENCY_DOUBLE_PRESS_MS    500U // 非LOCK模式下双击中间确定键紧急切LOCK的时间窗口

typedef enum
{
    LCD_ROW_STYLE_NORMAL = 0,           // 普通: 标签浅灰/数值白
    LCD_ROW_STYLE_SELECTED,             // 选中: 整行黄色
    LCD_ROW_STYLE_PENDING,              // 待确定: 整行橙色(含箭头)
    LCD_ROW_STYLE_DISABLED,             // 不可修改: 数值浅灰
    LCD_ROW_STYLE_DISABLED_SELECTED,    // 不可修改但被选中: 数值浅灰 + 黄色箭头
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
static int lcd_edit_translation_centi = LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI;
static int lcd_edit_rotation_tenths = LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS;
static int lcd_manual_translation_centi = LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI; // MANU 已确认平动目标速度, 默认 0.10m/s
static int lcd_manual_rotation_tenths = LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS;    // MANU 已确认转动目标速度, 默认 2.5rad/s
static bool lcd_target_pending = false;   // Mode 已用箭头改选但未按确定(整行橙色)
static bool lcd_config_active = false;    // Mode 已按确定, 正在配置参数待再次确定应用(目标维持上次值)
static bool lcd_translation_pending = false;
static bool lcd_rotation_pending = false;

// 进入参数配置时的目标控制方式基线: 外部(遥控器/其他接口)改写目标方式时取消配置
static targt_car_method_e lcd_setup_base_method = Targt_Car_Lock_Method;
static bool lcd_setup_base_valid = false;

// 中间确定键双击检测(紧急切 LOCK)
static uint32_t lcd_last_press_tick = 0U;
static bool lcd_last_press_valid = false;

// AUTO 配置暂存值(默认: 平动匀速 0.3m/s; 转动正弦幅值 3.0rad/s, 频率 0.1Hz)
static targt_car_gear_e lcd_auto_vgear = Targt_Car_Gear_Constant;
static int lcd_auto_vamp_centi = 30; // CONST 速度 / SINE,VARY 最大幅值, 0.01 m/s
static int lcd_auto_vfreq_centihz = 10; // 平动正弦频率 0.10 Hz, 单位 0.01Hz
static int lcd_auto_vtime_tenths = 80; // 平动变化挡间隔时间 8.0 s
static targt_car_gear_e lcd_auto_rgear = Targt_Car_Gear_Sine;
static int lcd_auto_wamp_tenths = 30; // CONST 速度 / SINE,VARY,RAND 最大幅值, 0.1 rad/s
static int lcd_auto_wfreq_centihz = 10; // 转动正弦频率 0.10 Hz, 单位 0.01Hz
static int lcd_auto_wtime_tenths = 80; // 转动变化挡间隔时间 8.0 s
static bool lcd_auto_pending[LCD_AUTO_FIELD_COUNT] = {};

// 实际速度显示值(0.1 单位, 每 LCD_ACTUAL_REFRESH_DIV 次循环刷新一次)
static int lcd_actual_translation_centi = 0;
static int lcd_actual_rotation_tenths = 0;

// 视图刷新缓存(仅内容变化时重绘)
static lcd_key_t lcd_last_key = LCD_KEY_NONE;
static uint8_t lcd_actual_refresh_div = 0U;
static bool lcd_view_initialized = false;
static targt_car_method_e lcd_last_now_method = Targt_Car_Lock_Method;
static bool lcd_last_rc_online = false;
static int lcd_last_actual_translation_centi = 0;
static int lcd_last_actual_rotation_tenths = 0;
static bool lcd_last_translation_online = false;
static bool lcd_last_rotation_online = false;
static lcd_bottom_row_t lcd_last_rows[3] = {};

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

static int lcd_speed_to_centi(float speed, int max_centi)
{
    if (basic_math_is_invalid_float(speed))
    {
        return 0;
    }
    const float scaled = speed * 100.0f;
    const int centi = (scaled >= 0.0f) ? (int)(scaled + 0.5f) : (int)(scaled - 0.5f);
    return (int)basic_math_constrain(centi, -max_centi, max_centi);
}

static void lcd_update_actual_speeds(void)
{
    lcd_actual_translation_centi = lcd_speed_to_centi(targt_car.now_translation_speed, LCD_TRANSLATION_SPEED_MAX_CENTI);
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
        case Targt_Car_Gear_Random:
            return "RAND";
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
        case Targt_Car_Gear_Random:
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WSPEED; // Wamp 最大幅值
            items[count++] = (uint8_t)LCD_AUTO_FIELD_WTIME;  // 随机目标更新间隔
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
    lcd_auto_vamp_centi = 30; // 0.30 m/s
    lcd_auto_vfreq_centihz = 10; // 0.10 Hz
    lcd_auto_vtime_tenths = 80; // 8.0 s
    lcd_auto_rgear = Targt_Car_Gear_Sine;
    lcd_auto_wamp_tenths = 30; // 3.0 rad/s
    lcd_auto_wfreq_centihz = 10; // 0.10 Hz
    lcd_auto_wtime_tenths = 80; // 8.0 s
    memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
}

static bool lcd_translation_online(void)
{
    return targt_car.translation_alive_status;
}

static bool lcd_rotation_online(void)
{
    return targt_car.rotation_alive_status;
}

static bool lcd_auto_field_axis_online(uint8_t field)
{
    switch (field)
    {
        case LCD_AUTO_FIELD_VGEAR:
        case LCD_AUTO_FIELD_VSPEED:
        case LCD_AUTO_FIELD_VFREQ:
        case LCD_AUTO_FIELD_VTIME:
            return lcd_translation_online();

        case LCD_AUTO_FIELD_RGEAR:
        case LCD_AUTO_FIELD_WSPEED:
        case LCD_AUTO_FIELD_WFREQ:
        case LCD_AUTO_FIELD_WTIME:
            return lcd_rotation_online();

        default:
            return true; // MODE 不受轴离线限制
    }
}

/**
 * @brief 离线轴安全约束: 该轴速度保持 0、参数保持默认, 清除待确定与暂存编辑
 * @note  仅约束离线轴; 在线轴可正常选择、修改与确认配置
 */
static void lcd_enforce_offline_axis_limits(void)
{
    if (!lcd_translation_online())
    {
        lcd_manual_translation_centi = 0;
        lcd_edit_translation_centi = 0;
        lcd_translation_pending = false;
        lcd_auto_vgear = Targt_Car_Gear_Constant;
        lcd_auto_vamp_centi = 30;
        lcd_auto_vfreq_centihz = 10;
        lcd_auto_vtime_tenths = 80;
        lcd_auto_pending[LCD_AUTO_FIELD_VGEAR] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_VSPEED] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_VFREQ] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_VTIME] = false;
    }
    if (!lcd_rotation_online())
    {
        lcd_manual_rotation_tenths = 0;
        lcd_edit_rotation_tenths = 0;
        lcd_rotation_pending = false;
        lcd_auto_rgear = Targt_Car_Gear_Sine;
        lcd_auto_wamp_tenths = 30;
        lcd_auto_wfreq_centihz = 10;
        lcd_auto_wtime_tenths = 80;
        lcd_auto_pending[LCD_AUTO_FIELD_RGEAR] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_WSPEED] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_WFREQ] = false;
        lcd_auto_pending[LCD_AUTO_FIELD_WTIME] = false;
    }
}

static void lcd_setup_remember_base(void)
{
    lcd_setup_base_method = lcd_get_actual_target_method();
    lcd_setup_base_valid = targt_car.target_method_valid;
}

static targt_car_method_e lcd_selected_method(void)
{
    return (lcd_target_pending || lcd_config_active) ? lcd_edit_target_method : lcd_get_actual_target_method();
}

static bool lcd_is_lock_view(lcd_bottom_ctx_e ctx)
{
    return (ctx == LCD_BOTTOM_CTX_NORMAL) && (lcd_selected_method() == Targt_Car_Lock_Method);
}

static void lcd_apply_manual_speeds_to_target(void);

/**
 * @brief 箭头切换模式时立即准备该模式的配置界面(模式未确定, 仅显示/暂存, 不写入靶车)
 * @param method 箭头选中的模式
 */
static void lcd_prepare_mode_config(targt_car_method_e method)
{
    switch (method)
    {
        case Targt_Car_Pro_Auto_Method:
            // 选中 AUTO: 立即显示 AUTO 配置列表, 初值为默认配置
            lcd_auto_config_reset_defaults();
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            break;

        case Targt_Car_Manual_Method:
            // 选中 MANU: 立即显示 Vset/Wset 配置界面, 初值取屏幕保存的手动速度
            lcd_edit_translation_centi = lcd_manual_translation_centi;
            lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
            break;

        case Targt_Car_Lock_Method:
        default:
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
            break;
    }
    lcd_enforce_offline_axis_limits();
}

static void lcd_cancel_setup_on_external_change(void)
{
    if (!lcd_target_pending && !lcd_config_active)
    {
        return;
    }
    const targt_car_method_e actual = lcd_get_actual_target_method();
    const bool target_changed = (targt_car.target_method_valid != lcd_setup_base_valid) ||
                                (targt_car.target_method_valid && (actual != lcd_setup_base_method));
    if (!target_changed)
    {
        return;
    }
    // 模式预览/配置期间目标控制方式被遥控器/其他接口改写: 取消本次配置并跟随新的目标方式
    lcd_target_pending = false;
    lcd_config_active = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
    lcd_edit_target_method = actual;
    lcd_cursor = 0U;
    lcd_scroll_top = 0U;
    lcd_auto_config_reset_defaults();
}

static lcd_bottom_ctx_e lcd_get_bottom_context(void)
{
    lcd_cancel_setup_on_external_change();

    if (!lcd_target_pending && !lcd_config_active)
    {
        lcd_edit_target_method = lcd_get_actual_target_method();
    }

    const targt_car_method_e selected = lcd_selected_method();
    if (selected == Targt_Car_Pro_Auto_Method)
    {
        // 箭头选中 AUTO 或已确认 AUTO 待应用参数: 立即显示 AUTO 配置列表;
        // AUTO 已生效: 显示 nan 运行界面
        return (lcd_target_pending || lcd_config_active) ? LCD_BOTTOM_CTX_AUTO_CONFIG
                                                         : LCD_BOTTOM_CTX_AUTO_RUN;
    }
    return LCD_BOTTOM_CTX_NORMAL;
}

static void lcd_apply_lock_mode(void)
{
    // LOCK 无可配置参数, 确定后直接生效: Vset/Wset 置 0 且不可修改, 目标速度/挡位清零;
    // 斜坡输出不在此处重置, 由 1ms 控制任务的斜坡函数平滑降至 0;
    // 屏幕保存的手动速度恢复为 MANU 默认值(在线轴 0.10m/s、2.5rad/s; 离线轴保持 0), 便于下次进入 MANU 从默认开始
    lcd_manual_translation_centi = lcd_translation_online() ? LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI : 0;
    lcd_manual_rotation_tenths = lcd_rotation_online() ? LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS : 0;
    lcd_edit_translation_centi = lcd_manual_translation_centi;
    lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
    lcd_target_pending = false;
    lcd_config_active = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_edit_target_method = Targt_Car_Lock_Method;
    lcd_cursor = 0U;
    lcd_scroll_top = 0U;
    memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
    targt_car_set_target_method(Targt_Car_Lock_Method);
}

static void lcd_confirm_manual_setup(void)
{
    // 离线轴保持 0, 不应用其暂存值; 在线轴正常应用
    if (!lcd_translation_online())
    {
        lcd_edit_translation_centi = 0;
    }
    if (!lcd_rotation_online())
    {
        lcd_edit_rotation_tenths = 0;
    }
    lcd_manual_translation_centi = lcd_edit_translation_centi;
    lcd_manual_rotation_tenths = lcd_edit_rotation_tenths;
    lcd_apply_manual_speeds_to_target();
    targt_car_set_target_method(Targt_Car_Manual_Method);
    lcd_edit_target_method = Targt_Car_Manual_Method;
    lcd_target_pending = false;
    lcd_config_active = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_cursor = 0U; // 参数确认完成后选择指针回到 Mode 项
}

static void lcd_sync_ui_state(void)
{
    lcd_enforce_offline_axis_limits();
    const lcd_bottom_ctx_e ctx = lcd_get_bottom_context();
    const lcd_bottom_ctx_e prev_ctx = lcd_bottom_ctx;
    if (ctx != lcd_bottom_ctx)
    {
        lcd_bottom_ctx = ctx;
        lcd_scroll_top = 0U;
        if (ctx == LCD_BOTTOM_CTX_AUTO_CONFIG)
        {
            if (!lcd_config_active)
            {
                lcd_cursor = 0U;
            }
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
        }
        else if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
        {
            lcd_cursor = 0U;
            lcd_translation_pending = false;
            lcd_rotation_pending = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        }
        else
        {
            if (lcd_cursor > 2U)
            {
                lcd_cursor = 0U;
            }
            // 从 AUTO 被外部切回 MANU 时恢复屏幕保存的手动目标速度
            if ((prev_ctx == LCD_BOTTOM_CTX_AUTO_RUN) && !lcd_target_pending && !lcd_config_active &&
                (lcd_get_actual_target_method() == Targt_Car_Manual_Method))
            {
                lcd_translation_pending = false;
                lcd_rotation_pending = false;
                lcd_edit_translation_centi = lcd_manual_translation_centi;
                lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
                lcd_apply_manual_speeds_to_target();
            }
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        }
    }

    if (ctx == LCD_BOTTOM_CTX_NORMAL)
    {
        const targt_car_method_e selected = lcd_selected_method();
        if (selected == Targt_Car_Lock_Method)
        {
            // LOCK 界面: 光标固定在 Mode, Vset/Wset 固定显示 0 不可修改
            lcd_cursor = 0U;
            lcd_scroll_top = 0U;
            if (!lcd_target_pending && !lcd_config_active && (lcd_get_actual_target_method() == Targt_Car_Lock_Method))
            {
                // 仅已生效 LOCK 时恢复 MANU 默认设定(在线轴 0.10m/s、2.5rad/s, 离线轴保持 0); 预览 LOCK 时保留, 便于切回 MANU
                lcd_manual_translation_centi = lcd_translation_online() ? LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI : 0;
                lcd_manual_rotation_tenths = lcd_rotation_online() ? LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS : 0;
                lcd_edit_translation_centi = lcd_manual_translation_centi;
                lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
                lcd_translation_pending = false;
                lcd_rotation_pending = false;
            }
            else
            {
                if (!lcd_translation_pending)
                {
                    lcd_edit_translation_centi = lcd_manual_translation_centi;
                }
                if (!lcd_rotation_pending)
                {
                    lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
                }
            }
        }
        else if (!lcd_target_pending && !lcd_config_active &&
                 (lcd_get_actual_target_method() == Targt_Car_Manual_Method))
        {
            // MANU 已生效: 未暂存的轴跟随靶车当前挡位速度刷新
            if (!lcd_translation_pending)
            {
                lcd_manual_translation_centi = lcd_speed_to_centi(targt_car.translation_gear.speed, LCD_TRANSLATION_SPEED_MAX_CENTI);
                lcd_edit_translation_centi = lcd_manual_translation_centi;
            }
            if (!lcd_rotation_pending)
            {
                lcd_manual_rotation_tenths = lcd_speed_to_tenths(targt_car.rotation_gear.speed, LCD_ROTATION_SPEED_MAX_TENTHS);
                lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
            }
        }
        else
        {
            // 模式待确定(箭头预览 MANU): 显示屏幕保存的手动速度作为配置初值, 不写入靶车
            if (!lcd_translation_pending)
            {
                lcd_edit_translation_centi = lcd_manual_translation_centi;
            }
            if (!lcd_rotation_pending)
            {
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
    // 离线轴速度保持 0(不向离线轴下发配置); 在线轴正常应用
    if (!lcd_translation_online())
    {
        lcd_manual_translation_centi = 0;
    }
    if (!lcd_rotation_online())
    {
        lcd_manual_rotation_tenths = 0;
    }
    targt_car_set_translation_speed((float)lcd_manual_translation_centi / 100.0f);
    targt_car_set_rotation_speed((float)lcd_manual_rotation_tenths / 10.0f);
}

static void lcd_apply_auto_config_to_target(void)
{
    // 仅对在线轴应用 AUTO 配置; 离线轴保持默认参数配置(停止挡/零速)
    if (lcd_translation_online())
    {
        const float vfreq = (float)lcd_auto_vfreq_centihz / 100.0f;
        const float vamp = (float)lcd_auto_vamp_centi / 100.0f;
        if (lcd_auto_vgear == Targt_Car_Gear_Varying)
        {
            const float vtime = (float)lcd_auto_vtime_tenths / 10.0f;
            targt_car_set_translation_varying(basic_math_abs(vamp), vtime);
        }
        else
        {
            targt_car_set_translation_gear(lcd_auto_vgear, vamp, vfreq);
        }
    }

    if (lcd_rotation_online())
    {
        const float wfreq = (float)lcd_auto_wfreq_centihz / 100.0f;
        const float wamp = (float)lcd_auto_wamp_tenths / 10.0f;
        if (lcd_auto_rgear == Targt_Car_Gear_Varying)
        {
            const float wtime = (float)lcd_auto_wtime_tenths / 10.0f;
            targt_car_set_rotation_varying(basic_math_abs(wamp), wtime);
        }
        else if (lcd_auto_rgear == Targt_Car_Gear_Random)
        {
            const float wtime = (float)lcd_auto_wtime_tenths / 10.0f;
            targt_car_set_rotation_random(basic_math_abs(wamp), wtime);
        }
        else
        {
            targt_car_set_rotation_gear(lcd_auto_rgear, wamp, wfreq);
        }
    }
}

static void lcd_adjust_target_method(int direction)
{
    if (!lcd_target_pending && !lcd_config_active)
    {
        lcd_setup_remember_base();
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
    const targt_car_method_e actual = lcd_get_actual_target_method();
    const targt_car_method_e next = (targt_car_method_e)method;
    if (next == actual)
    {
        // 箭头循环回当前已生效模式: 退出预览, 恢复当前模式界面
        lcd_edit_target_method = actual;
        lcd_target_pending = false;
        lcd_config_active = false;
        lcd_translation_pending = false;
        lcd_rotation_pending = false;
        memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        lcd_cursor = 0U;
        lcd_scroll_top = 0U;
        return;
    }
    if (next != lcd_edit_target_method)
    {
        // 箭头切到新模式: 立即显示该模式的配置界面并准备暂存参数, 目标模式仍待确定
        lcd_edit_target_method = next;
        lcd_target_pending = true;
        lcd_config_active = false;
        lcd_prepare_mode_config(next);
        lcd_cursor = 0U;
        lcd_scroll_top = 0U;
    }
}

static void lcd_adjust_translation_speed(int direction)
{
    if (!lcd_translation_online())
    {
        // 平动电机离线: 速度保持 0 且不可修改
        lcd_edit_translation_centi = 0;
        lcd_translation_pending = false;
        return;
    }
    if (!lcd_translation_pending)
    {
        lcd_edit_translation_centi = lcd_manual_translation_centi;
    }
    const int centi = lcd_edit_translation_centi + direction * LCD_TRANSLATION_SPEED_STEP_CENTI;
    lcd_edit_translation_centi = (int)basic_math_constrain(centi, -LCD_TRANSLATION_SPEED_MAX_CENTI, LCD_TRANSLATION_SPEED_MAX_CENTI);
    lcd_translation_pending = true;
}

static void lcd_adjust_rotation_speed(int direction)
{
    if (!lcd_rotation_online())
    {
        // 转动电机离线: 速度保持 0 且不可修改
        lcd_edit_rotation_tenths = 0;
        lcd_rotation_pending = false;
        return;
    }
    if (!lcd_rotation_pending)
    {
        lcd_edit_rotation_tenths = lcd_manual_rotation_tenths;
    }
    int tenths = lcd_edit_rotation_tenths + direction * LCD_MANUAL_ROTATION_SPEED_STEP_TENTHS;
    lcd_edit_rotation_tenths = (int)basic_math_constrain(tenths, -LCD_ROTATION_SPEED_MAX_TENTHS, LCD_ROTATION_SPEED_MAX_TENTHS);
    lcd_rotation_pending = true;
}

static targt_car_gear_e lcd_cycle_gear(targt_car_gear_e gear, int direction, bool allow_random)
{
    static const targt_car_gear_e gears[4] = {
        Targt_Car_Gear_Constant,
        Targt_Car_Gear_Sine,
        Targt_Car_Gear_Varying,
        Targt_Car_Gear_Random,
    };
    const uint8_t count = allow_random ? 4U : 3U;
    uint8_t index = 0U;
    for (uint8_t i = 0U; i < count; i++)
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
        next = (int)count - 1;
    }
    else if (next >= (int)count)
    {
        next = 0;
    }
    return gears[next];
}

static int lcd_adjust_frequency_centihz(int centihz, int direction)
{
    if (direction == 0)
    {
        return centihz;
    }
    // 0.01~0.10Hz 每步 0.01Hz; 0.10~1.00Hz 每步 0.1Hz(0.10Hz 向上按大步进, 向下按小步进)
    int next;
    if (direction > 0)
    {
        next = centihz + ((centihz < LCD_AUTO_FREQ_MID_CENTIHZ) ? LCD_AUTO_FREQ_LOW_STEP_CENTIHZ
                                                                 : LCD_AUTO_FREQ_HIGH_STEP_CENTIHZ);
    }
    else
    {
        next = centihz - ((centihz > LCD_AUTO_FREQ_MID_CENTIHZ) ? LCD_AUTO_FREQ_HIGH_STEP_CENTIHZ
                                                                 : LCD_AUTO_FREQ_LOW_STEP_CENTIHZ);
    }
    return (int)basic_math_constrain(next, LCD_AUTO_FREQ_MIN_CENTIHZ, LCD_AUTO_FREQ_MAX_CENTIHZ);
}

static void lcd_adjust_auto_item(uint8_t item, int direction)
{
    if (!lcd_auto_field_axis_online(item))
    {
        // 离线电机参数保持默认且不可修改
        lcd_enforce_offline_axis_limits();
        return;
    }
    switch (item)
    {
        case LCD_AUTO_FIELD_VGEAR:
            lcd_auto_vgear = lcd_cycle_gear(lcd_auto_vgear, direction, false);
            if ((lcd_auto_vgear == Targt_Car_Gear_Varying) && (lcd_auto_vamp_centi < 0))
            {
                lcd_auto_vamp_centi = -lcd_auto_vamp_centi;
                lcd_auto_pending[LCD_AUTO_FIELD_VSPEED] = true;
            }
            lcd_auto_pending[item] = true;
            break;

        case LCD_AUTO_FIELD_VSPEED:
        {
            const int lower = (lcd_auto_vgear == Targt_Car_Gear_Varying) ? 0 : -LCD_TRANSLATION_SPEED_MAX_CENTI;
            const int centi = lcd_auto_vamp_centi + direction * LCD_TRANSLATION_SPEED_STEP_CENTI;
            lcd_auto_vamp_centi = (int)basic_math_constrain(centi, lower, LCD_TRANSLATION_SPEED_MAX_CENTI);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_VFREQ:
            lcd_auto_vfreq_centihz = lcd_adjust_frequency_centihz(lcd_auto_vfreq_centihz, direction);
            lcd_auto_pending[item] = true;
            break;

        case LCD_AUTO_FIELD_VTIME:
        {
            const int tenths = lcd_auto_vtime_tenths + direction * LCD_AUTO_VARY_TIME_STEP_TENTHS;
            lcd_auto_vtime_tenths = (int)basic_math_constrain(tenths, LCD_AUTO_VARY_VTIME_MIN_TENTHS, LCD_AUTO_VARY_TIME_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_RGEAR:
            lcd_auto_rgear = lcd_cycle_gear(lcd_auto_rgear, direction, true);
            if (((lcd_auto_rgear == Targt_Car_Gear_Varying) || (lcd_auto_rgear == Targt_Car_Gear_Random)) &&
                (lcd_auto_wamp_tenths < 0))
            {
                lcd_auto_wamp_tenths = -lcd_auto_wamp_tenths;
                lcd_auto_pending[LCD_AUTO_FIELD_WSPEED] = true;
            }
            lcd_auto_pending[item] = true;
            break;

        case LCD_AUTO_FIELD_WSPEED:
        {
            const int lower = ((lcd_auto_rgear == Targt_Car_Gear_Varying) ||
                               (lcd_auto_rgear == Targt_Car_Gear_Random))
                                  ? 0
                                  : -LCD_ROTATION_SPEED_MAX_TENTHS;
            const int tenths = lcd_auto_wamp_tenths + direction * LCD_ROTATION_SPEED_STEP_TENTHS;
            lcd_auto_wamp_tenths = (int)basic_math_constrain(tenths, lower, LCD_ROTATION_SPEED_MAX_TENTHS);
            lcd_auto_pending[item] = true;
            break;
        }

        case LCD_AUTO_FIELD_WFREQ:
            lcd_auto_wfreq_centihz = lcd_adjust_frequency_centihz(lcd_auto_wfreq_centihz, direction);
            lcd_auto_pending[item] = true;
            break;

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
        uint8_t items[LCD_AUTO_FIELD_COUNT];
        const uint8_t count = lcd_auto_build_items(items);
        const bool on_mode = (lcd_cursor < count) && (items[lcd_cursor] == (uint8_t)LCD_AUTO_FIELD_MODE);
        if (!on_mode)
        {
            if ((lcd_cursor < count) && !lcd_auto_field_axis_online(items[lcd_cursor]))
            {
                // 离线电机参数不可确定配置
                return;
            }
            // 配置参数选好后按一次确定: 应用在线轴参数并启动 AUTO
            lcd_apply_auto_config_to_target();
            targt_car_set_target_method(Targt_Car_Pro_Auto_Method);
            lcd_edit_target_method = Targt_Car_Pro_Auto_Method;
            lcd_target_pending = false;
            lcd_config_active = false;
            memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
            lcd_cursor = 0U;
            return;
        }
        if (lcd_target_pending)
        {
            // 首次确定: 仅确认模式选择, 光标进入首个配置参数 VGear, 目标维持上次已生效值
            lcd_target_pending = false;
            lcd_config_active = true;
            lcd_cursor = (count > 1U) ? 1U : 0U;
            lcd_auto_clamp_view();
            return;
        }
        // 模式已确认后回到 Mode 行再次确定: 应用全部参数并启动 AUTO
        lcd_apply_auto_config_to_target();
        targt_car_set_target_method(Targt_Car_Pro_Auto_Method);
        lcd_edit_target_method = Targt_Car_Pro_Auto_Method;
        lcd_target_pending = false;
        lcd_config_active = false;
        memset(lcd_auto_pending, 0, sizeof(lcd_auto_pending));
        lcd_cursor = 0U;
        return;
    }

    if (ctx == LCD_BOTTOM_CTX_AUTO_RUN)
    {
        if (lcd_cursor == 0U)
        {
            lcd_edit_target_method = Targt_Car_Pro_Auto_Method;
            lcd_target_pending = false;
            lcd_config_active = false;
            targt_car_set_target_method(Targt_Car_Pro_Auto_Method);
        }
        return;
    }

    const targt_car_method_e selected = lcd_selected_method();
    if (selected == Targt_Car_Lock_Method)
    {
        // LOCK 无可配置参数, 确定后直接生效(目标速度/挡位清零)
        lcd_apply_lock_mode();
        return;
    }

    // MANU 视图
    if (lcd_cursor == 0U)
    {
        if (lcd_target_pending)
        {
            // 首次确定: 仅确认模式选择, 光标进入首个配置参数 Vset, 目标维持上次已生效值
            lcd_target_pending = false;
            lcd_config_active = true;
            lcd_cursor = 1U;
            lcd_scroll_top = 0U;
            return;
        }
        if (lcd_config_active)
        {
            // 模式已确认后回到 Mode 行再次确定: 应用全部手动速度参数并切换到 MANU
            lcd_confirm_manual_setup();
            return;
        }
        // MANU 已生效: 模式无需改动
        return;
    }

    if (((lcd_cursor == 1U) && !lcd_translation_online()) ||
        ((lcd_cursor == 2U) && !lcd_rotation_online()))
    {
        // 离线电机速度不可确定配置
        return;
    }
    // 一次确定应用当前全部手动速度配置(含预览/配置阶段直接确定)
    lcd_confirm_manual_setup();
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
    if (key != LCD_KEY_PRESS)
    {
        lcd_last_press_valid = false; // 只有连续的中间键双击才判定为紧急操作
    }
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
                if (lcd_cursor < count)
                {
                    if (items[lcd_cursor] == (uint8_t)LCD_AUTO_FIELD_MODE)
                    {
                        // Mode 行: 左右键立即切换到对应模式的配置界面(待确定)
                        lcd_adjust_target_method(direction);
                    }
                    else
                    {
                        lcd_adjust_auto_item(items[lcd_cursor], direction);
                        lcd_auto_clamp_view();
                    }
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
                        if (!lcd_is_lock_view(ctx))
                        {
                            lcd_adjust_translation_speed(direction);
                        }
                        break;
                    case 2U:
                        if (!lcd_is_lock_view(ctx))
                        {
                            lcd_adjust_rotation_speed(direction);
                        }
                        break;
                    default:
                        break;
                }
            }
            break;
        }

        case LCD_KEY_PRESS:
        {
            // 非LOCK模式下双击中间确定键: 判定为紧急情况, 立即切 LOCK 并清零设定速度;
            // 目标速度的平滑下降由控制任务的斜坡函数保证
            const uint32_t now_tick = osKernelGetTickCount();
            const bool within_window = lcd_last_press_valid &&
                                       ((uint32_t)(now_tick - lcd_last_press_tick) <= LCD_EMERGENCY_DOUBLE_PRESS_MS);
            const bool non_lock_view = !lcd_is_lock_view(ctx);
            if (within_window && non_lock_view)
            {
                lcd_last_press_valid = false;
                lcd_apply_lock_mode();
                break;
            }
            lcd_last_press_valid = non_lock_view;
            lcd_last_press_tick = now_tick;

            // 中间键确定: 配置阶段一次应用全部参数, 普通阶段确定模式或应用全部手动速度
            lcd_confirm_current_item();
            break;
        }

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

static void lcd_format_speed_value_centi(char *buf, size_t buf_size, int centi, const char *unit)
{
    const char sign = (centi < 0) ? '-' : '+';
    const int abs_centi = (centi < 0) ? -centi : centi;
    snprintf(buf, buf_size, "%c%d.%02d%s", sign, abs_centi / 100, abs_centi % 100, unit);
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

static void lcd_render_reading_row(uint16_t y, const char *label, const char *value, uint16_t value_color)
{
    LCD_ShowString(LCD_MARGIN_X, y, (const uint8_t *)label, LGRAY, BLACK, (uint8_t)LCD_FONT_SIZE, 0);
    lcd_draw_right_field(y, value, value_color, LCD_VALUE_FIELD_W);
}

static void lcd_render_act_translation_row(int centi)
{
    char value[24];
    lcd_format_speed_value_centi(value, sizeof(value), centi, "m/s");
    // 当前平动速度数值颜色: 平动电机在线蓝色, 离线红色
    lcd_render_reading_row(LCD_ACT_TRANS_Y, "Vnow", value, lcd_translation_online() ? BLUE : RED);
}

static void lcd_render_act_rotation_row(int tenths)
{
    char value[24];
    lcd_format_speed_value(value, sizeof(value), tenths, "rad/s");
    // 当前转动角速度数值颜色: 转动电机在线蓝色, 离线红色
    lcd_render_reading_row(LCD_ACT_ROT_Y, "Wnow", value, lcd_rotation_online() ? BLUE : RED);
}

static void lcd_format_frequency_value(char *buf, size_t buf_size, int centihz)
{
    snprintf(buf, buf_size, "%d.%02dHz", centihz / 100, centihz % 100);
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
    else if (disabled)
    {
        // 离线电机参数: 可被选中但不可修改(数值浅灰, 选中时仅光标为黄色)
        row->style = cursor ? LCD_ROW_STYLE_DISABLED_SELECTED : LCD_ROW_STYLE_DISABLED;
    }
    else if (cursor)
    {
        row->style = LCD_ROW_STYLE_SELECTED;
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
        value_color = ((row.style == LCD_ROW_STYLE_DISABLED) ||
                       (row.style == LCD_ROW_STYLE_DISABLED_SELECTED))
                          ? LGRAY
                          : WHITE;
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
                                        selected, lcd_target_pending, false);
                    break;

                case LCD_AUTO_FIELD_VGEAR:
                    lcd_init_bottom_row(&rows[r], "VGear", lcd_gear_name(lcd_auto_vgear),
                                        selected, lcd_auto_pending[field], !lcd_translation_online());
                    break;

                case LCD_AUTO_FIELD_VSPEED:
                {
                    const char *label = (lcd_auto_vgear == Targt_Car_Gear_Constant) ? "Vset" : "Vamp";
                    lcd_format_speed_value_centi(value, sizeof(value), lcd_auto_vamp_centi, "m/s");
                    lcd_init_bottom_row(&rows[r], label, value, selected, lcd_auto_pending[field],
                                        !lcd_translation_online());
                    break;
                }

                case LCD_AUTO_FIELD_VFREQ:
                    lcd_format_frequency_value(value, sizeof(value), lcd_auto_vfreq_centihz);
                    lcd_init_bottom_row(&rows[r], "Vfrq", value, selected, lcd_auto_pending[field],
                                        !lcd_translation_online());
                    break;

                case LCD_AUTO_FIELD_VTIME:
                    lcd_format_time_value(value, sizeof(value), lcd_auto_vtime_tenths);
                    lcd_init_bottom_row(&rows[r], "Vtime", value, selected, lcd_auto_pending[field],
                                        !lcd_translation_online());
                    break;

                case LCD_AUTO_FIELD_RGEAR:
                    lcd_init_bottom_row(&rows[r], "RGear", lcd_gear_name(lcd_auto_rgear),
                                        selected, lcd_auto_pending[field], !lcd_rotation_online());
                    break;

                case LCD_AUTO_FIELD_WSPEED:
                {
                    const char *label = (lcd_auto_rgear == Targt_Car_Gear_Constant) ? "Wset" : "Wamp";
                    lcd_format_speed_value(value, sizeof(value), lcd_auto_wamp_tenths, "rad/s");
                    lcd_init_bottom_row(&rows[r], label, value, selected, lcd_auto_pending[field],
                                        !lcd_rotation_online());
                    break;
                }

                case LCD_AUTO_FIELD_WFREQ:
                    lcd_format_frequency_value(value, sizeof(value), lcd_auto_wfreq_centihz);
                    lcd_init_bottom_row(&rows[r], "Wfrq", value, selected, lcd_auto_pending[field],
                                        !lcd_rotation_online());
                    break;

                case LCD_AUTO_FIELD_WTIME:
                    lcd_format_time_value(value, sizeof(value), lcd_auto_wtime_tenths);
                    lcd_init_bottom_row(&rows[r], "Wtime", value, selected, lcd_auto_pending[field],
                                        !lcd_rotation_online());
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
        lcd_format_speed_value_centi(value, sizeof(value), 0, "m/s");
        lcd_init_bottom_row(&rows[1], "Vset", value, false, false, true);
        lcd_format_speed_value(value, sizeof(value), 0, "rad/s");
        lcd_init_bottom_row(&rows[2], "Wset", value, false, false, true);
    }
    else
    {
        const bool trans_online = lcd_translation_online();
        const bool rot_online = lcd_rotation_online();
        lcd_format_speed_value_centi(value, sizeof(value), trans_online ? lcd_edit_translation_centi : 0, "m/s");
        lcd_init_bottom_row(&rows[1], "Vset", value, lcd_cursor == 1U,
                            trans_online && lcd_translation_pending, !trans_online);
        lcd_format_speed_value(value, sizeof(value), rot_online ? lcd_edit_rotation_tenths : 0, "rad/s");
        lcd_init_bottom_row(&rows[2], "Wset", value, lcd_cursor == 2U,
                            rot_online && lcd_rotation_pending, !rot_online);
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
    static const uint16_t row_y[3] = {LCD_MODE_Y, LCD_SET_TRANS_Y, LCD_SET_ROT_Y};

    lcd_sync_ui_state();

    const bool rc_online = (targt_car.crsf != nullptr) && (targt_car.crsf->get_connection_status() == CRSF_STATUS_CONNECTED);
    if (!lcd_view_initialized || (lcd_last_now_method != targt_car.now_method) || (lcd_last_rc_online != rc_online))
    {
        lcd_render_state_row(targt_car.now_method, rc_online);
        lcd_last_now_method = targt_car.now_method;
        lcd_last_rc_online = rc_online;
    }

    const bool trans_online = lcd_translation_online();
    const bool rot_online = lcd_rotation_online();
    if (!lcd_view_initialized || (lcd_last_actual_translation_centi != lcd_actual_translation_centi) ||
        (lcd_last_translation_online != trans_online))
    {
        lcd_render_act_translation_row(lcd_actual_translation_centi);
        lcd_last_actual_translation_centi = lcd_actual_translation_centi;
        lcd_last_translation_online = trans_online;
    }

    if (!lcd_view_initialized || (lcd_last_actual_rotation_tenths != lcd_actual_rotation_tenths) ||
        (lcd_last_rotation_online != rot_online))
    {
        lcd_render_act_rotation_row(lcd_actual_rotation_tenths);
        lcd_last_actual_rotation_tenths = lcd_actual_rotation_tenths;
        lcd_last_rotation_online = rot_online;
    }

    lcd_bottom_row_t rows[3];
    lcd_build_bottom_rows(rows);
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if (!lcd_view_initialized || !lcd_bottom_row_equal(rows[i], lcd_last_rows[i]))
        {
            lcd_render_bottom_row(row_y[i], rows[i]);
            lcd_last_rows[i] = rows[i];
        }
    }

    lcd_view_initialized = true;
}

static void lcd_show_reset_state(void)
{
    lcd_cursor = 0U;
    lcd_scroll_top = 0U;
    lcd_bottom_ctx = LCD_BOTTOM_CTX_NORMAL;
    lcd_edit_target_method = Targt_Car_Lock_Method;
    lcd_edit_translation_centi = LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI;
    lcd_edit_rotation_tenths = LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS;
    lcd_manual_translation_centi = LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI;
    lcd_manual_rotation_tenths = LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS;
    lcd_target_pending = false;
    lcd_config_active = false;
    lcd_translation_pending = false;
    lcd_rotation_pending = false;
    lcd_setup_base_method = Targt_Car_Lock_Method;
    lcd_setup_base_valid = false;
    lcd_last_press_tick = 0U;
    lcd_last_press_valid = false;
    lcd_actual_translation_centi = 0;
    lcd_actual_rotation_tenths = 0;
    lcd_last_key = LCD_KEY_NONE;
    lcd_actual_refresh_div = 0U;
    lcd_view_initialized = false;
    lcd_last_now_method = Targt_Car_Lock_Method;
    lcd_last_rc_online = false;
    lcd_last_actual_translation_centi = 0;
    lcd_last_actual_rotation_tenths = 0;
    lcd_last_translation_online = false;
    lcd_last_rotation_online = false;
    memset(lcd_last_rows, 0, sizeof(lcd_last_rows));
    lcd_auto_config_reset_defaults();
}

static void lcd_show_init(void)
{
    lcd_show_reset_state();
    LCD_Init(); // LCD 初始化(SPI1)
    lcd_render_static();
}

static void lcd_show_step(void)
{
    const lcd_key_t key = get_lcd_key_state();
    if ((key != LCD_KEY_NONE) && (key != lcd_last_key))
    {
        lcd_handle_key(key);
    }
    lcd_last_key = key;

    if (lcd_actual_refresh_div == 0U)
    {
        lcd_update_actual_speeds();
    }
    lcd_actual_refresh_div = (uint8_t)((lcd_actual_refresh_div + 1U) % LCD_ACTUAL_REFRESH_DIV);

    lcd_refresh_view();
}

extern "C" void lcd_show_task(void *argument)
{
    (void)argument;

    lcd_show_init();

    for (;;)
    {
        lcd_show_step();
        osDelay(5);
    }
}
