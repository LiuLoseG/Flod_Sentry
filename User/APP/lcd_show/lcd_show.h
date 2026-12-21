/**
 * @file lcd_show.h
 * @author Robin Liu (19038200162@163.com)
 * @brief 靶车 LCD 显示与设置头文件
 * @note  通过 ST7789 73x219 LCD 与五向按键完成:
 *        1) 显示当前靶车控制方式(targt_car.now_method), 遥控器在线时附带 RC 标识;
 *        2) 设置目标控制方式(targt_car_set_target_method);
 *        3) 设置平动/转动目标速度(targt_car_set_translation_speed / targt_car_set_rotation_speed);
 *           平动速度仅设置幅值(0~1.8m/s, 不区分正负), 由控制层自动往复运动;
 *        左/右键暂存调整(待确定项橙色), 中间键(PRESS)确定当前条目后生效;
 *        Mode 行左右键切换模式时立即显示对应模式的配置界面(MANU 显示 Vset/Wset, AUTO 显示配置列表,
 *        LOCK 显示锁定界面), 确定前不改变靶车实际目标方式与目标速度;
 *        非LOCK界面下 500ms 内双击中间确定键: 紧急切 LOCK, 目标速度由斜坡平滑降至 0,
 *        屏幕立即切到 LOCK 界面并显示设定速度 0;
 *        电机离线轴: 目标值保持 0、参数保持默认, 界面可选中但不可修改/确认(浅灰),
 *        仅在线轴可修改和配置;
 *        与遥控器共享目标控制方式, 遥控器在线/离线时均可正常设置与显示。
 * @date 2026-12-21
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#pragma once

#include <stdint.h>

#include "adc_key.h"
#include "st7789_73x219_lcd.h"

/*------------------------------------显示布局------------------------------------*/
/* 纯黑背景, 全部统一 24 号字:
 * 上半区当前值(Vnow/Wnow 按电机在线状态分色: 在线蓝/离线红, State 模式按状态分色): State + RC / V now / W now; 下半区目标设定(白/选中黄/待确定橙): Mode / Vset / Wset */
#define LCD_FONT_SIZE           24U                                     // 统一字号(12x24)
#define LCD_CHAR_W              12U                                     // 每字符宽度
#define LCD_MARGIN_X            16U                                     // 标签左对齐 x 坐标
#define LCD_VALUE_RIGHT_X       (LCD_W - LCD_MARGIN_X)                  // 数值右对齐基准 x = 264
#define LCD_CURSOR_X            2U                                      // 选中光标 '>' x 坐标

#define LCD_STATE_Y             13U                                     // State + RC 行 y 坐标
#define LCD_ACT_TRANS_Y         51U                                     // 当前平动速度行 y 坐标
#define LCD_ACT_ROT_Y           89U                                     // 当前转动速度行 y 坐标
#define LCD_SEP_Y               121U                                    // 当前值/目标值分隔线 y 坐标
#define LCD_MODE_Y              128U                                    // 目标控制方式行 y 坐标
#define LCD_SET_TRANS_Y         166U                                    // 目标平动速度行 y 坐标
#define LCD_SET_ROT_Y           204U                                    // 目标转动速度行 y 坐标
#define LCD_VALUE_FIELD_W       10U                                     // 数值右对齐域宽度(字符数, 含前导空格用于覆盖旧值)
#define LCD_HALF_W              (LCD_W / 2U)                            // 顶部状态行左右半区宽度 = 140
#define LCD_RC_FIELD_X          (LCD_HALF_W + (LCD_HALF_W - 6U * LCD_CHAR_W) / 2U) // RC 状态域在右半区居中 x = 174

#define LCD_COLOR_PENDING       0xFD20                                  // 待确定条目颜色(橙色)
#define LCD_COLOR_MANU          BLUE                                    // State MANU 蓝色
#define LCD_COLOR_AUTO          MAGENTA                                 // State AUTO 紫色
#define LCD_COLOR_UNKNOWN       WHITE                                   // State UNKN 白色

#define LCD_ACTUAL_REFRESH_DIV  20U                                     // 实际速度刷新分频(5ms * 20 = 100ms)

/*------------------------------------速度设置参数------------------------------------*/
#define LCD_TRANSLATION_SPEED_MAX_CENTI      180                         // 平动速度幅值上限, 0.01m/s 单位(0~1.8m/s, 无正负)
#define LCD_TRANSLATION_SPEED_STEP_CENTI     5                           // 平动速度幅值步进 0.05m/s
#define LCD_ROTATION_SPEED_MAX_TENTHS       80                          // 转动速度上限, 0.1rad/s 单位(±8.0rad/s)
#define LCD_ROTATION_SPEED_STEP_TENTHS      5                           // AUTO 转动速度步进 0.5rad/s
#define LCD_MANUAL_ROTATION_SPEED_STEP_TENTHS 1                         // MANU 转动速度步进 0.1rad/s
#define LCD_MANU_TRANSLATION_SPEED_DEFAULT_CENTI 10                     // MANU 默认平动速度 0.10m/s(0.01m/s单位)
#define LCD_MANU_ROTATION_SPEED_DEFAULT_TENTHS  25                      // MANU 默认转动速度 2.5rad/s(0.1rad/s单位)
#define LCD_AUTO_FREQ_MIN_CENTIHZ           1                           // AUTO 正弦频率下限 0.01Hz(0.01Hz 单位)
#define LCD_AUTO_FREQ_MID_CENTIHZ           10                          // AUTO 正弦频率分段点 0.10Hz(0.01Hz 单位)
#define LCD_AUTO_FREQ_MAX_CENTIHZ           100                         // AUTO 正弦频率上限 1.00Hz(0.01Hz 单位)
#define LCD_AUTO_FREQ_LOW_STEP_CENTIHZ      1                           // 0.01~0.10Hz 每步 0.01Hz
#define LCD_AUTO_FREQ_HIGH_STEP_CENTIHZ     10                          // 0.10~1.00Hz 每步 0.1Hz

#ifdef __cplusplus
extern "C" {
#endif

void lcd_show_task(void *argument);

#ifdef __cplusplus
}
#endif
