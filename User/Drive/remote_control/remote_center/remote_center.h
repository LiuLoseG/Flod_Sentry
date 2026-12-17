#pragma once

#include "bsp_uart.h"
#include "crsf.h"
#include "stm32h7xx_hal_uart.h"
#include "basic_math.h"
#include "bsp_adc.h"

//拨动开关状态定义,不从0开始定义是为了防止与默认值冲突，导致误判

#define CRSF_UP      (1)         //拨动开关上档
#define CRSF_MID     (2)         //拨动开关中档
#define CRSF_DOWN    (3)         //拨动开关下档

//拨动开关事件枚举
typedef enum
{
    CRSF_SWITCH_UP = 1,                //拨动开关上档
    CRSF_SWITCH_TRIG_UP_MID,           //拨动开关上档切换至中档
    CRSF_SWITCH_TRIG_MID_UP,           //拨动开关中档切换至上档
    CRSF_SWITCH_MID,                   //拨动开关中档
    CRSF_SWITCH_TRIG_MID_DOWN,         //拨动开关中档切换至下档
    CRSF_SWITCH_TRIG_DOWN_MID,         //拨动开关下档切换至中档
    CRSF_SWITCH_DOWN,                  //拨动开关下档   
}crsf_toggle_e;

//按动开关事件枚举
typedef enum
{
    CRSF_SWITCH_PRESS = 1,              //开关按下
    CRSF_SWITCH_PRESS_FREE,             //开关按下后松开
    CRSF_SWITCH_FREE_PRESS,             //开关松开后按下
    CRSF_SWITCH_FREE,                   //开关松开，机械0位置
}crsf_push_e;

typedef enum
{
    CRSF_Connection_Status_Disable = 0,   //遥控器未连接
    CRSF_Connection_Status_Enable,        //遥控器已连接
} crsf_connection_status_e;

/**
 * @brief radio遥控器数据结构体
 */
typedef struct
{
    float right_x = 0.0f;           //右摇杆X轴 [-1, 1]
    float right_y = 0.0f;           //右摇杆Y轴 [-1, 1]
    float left_x = 0.0f;            //左摇杆X轴 [-1, 1]
    float left_y = 0.0f;            //左摇杆Y轴 [-1, 1]
    float wheel = 0.0f;             //滚轮 [-1, 1]

    crsf_push_e left_lock;          //左自锁开关事件
    crsf_push_e right_lock;         //右自锁开关事件

    crsf_push_e left_nlock;         //左非锁开关事件

    crsf_toggle_e left_toggle;      //左拨动开关事件
    crsf_toggle_e right_toggle;     //右拨动开关事件
} crsf_radio_data_t;

/**
 * @brief radio遥控器开关状态结构体
 */
typedef struct
{
    uint8_t left_lock;              //左自锁开关状态
    uint8_t right_lock;             //右自锁开关状态

    uint8_t left_nlock;             //左非锁开关状态

    uint8_t left_toggle;            //左拨动开关状态
    uint8_t right_toggle;           //右拨动开关状态
} crsf_radio_switch_state_t;

/**
 * @brief TBD遥控器数据结构体
 */
typedef struct
{
    float right_x = 0.0f;           //右摇杆X轴 [-1, 1]
    float right_y = 0.0f;           //右摇杆Y轴 [-1, 1]
    float left_x = 0.0f;            //左摇杆X轴 [-1, 1]
    float left_y = 0.0f;            //左摇杆Y轴 [-1, 1]

    float right_wheel = 0.0f;       //右滚轮 [-1, 1]
    float left_wheel = 0.0f;        //左滚轮 [-1, 1]

    crsf_push_e left_lock;          //左自锁开关事件
    crsf_push_e right_nlock;        //右非锁开关事件

    crsf_toggle_e left_toggle;      //左拨动开关事件
    crsf_toggle_e right_toggle;     //右拨动开关事件

    crsf_push_e left_switch;        //左拨动开关事件
    crsf_push_e right_switch;       //右拨动开关事件
} crsf_tbd_data_t;

/**
 * @brief TBD遥控器开关状态结构体
 */
typedef struct
{
    uint8_t left_lock;              //左自锁开关状态
    uint8_t right_nlock;            //右非锁开关状态

    uint8_t left_toggle;            //左拨动开关状态
    uint8_t right_toggle;           //右拨动开关状态

    uint8_t left_switch;            //左拨动开关状态
    uint8_t right_switch;           //右拨动开关状态
} crsf_tbd_switch_state_t;

/**
 * @brief radio遥控器数据处理类
 * @note 该类用于处理radio遥控器数据，并提供接口获取摇杆和开关状态
 */
class crsf_radio_class
{
    public:

        inline crsf_connection_status_e get_status();           // 获取遥控器连接状态

        inline float get_right_x();                             // 获取右摇杆X轴值
        inline float get_right_y();                             // 获取右摇杆Y轴值
        inline float get_left_x();                              // 获取左摇杆X轴值
        inline float get_left_y();                              // 获取左摇杆Y轴值
        inline float get_wheel();                               // 获取滚轮值

        inline crsf_push_e get_left_lock();                     // 获取左自锁开关状态
        inline crsf_push_e get_right_lock();                    // 获取右自锁开关状态

        inline crsf_push_e get_left_nlock();                    // 获取左非自锁开关状态

        inline crsf_toggle_e get_left_toggle();                 // 获取左拨动开关状态
        inline crsf_toggle_e get_right_toggle();                // 获取右拨动开关状态

        void alive_check();                                // 检查遥控器是否在线
        void crsf_calculate_callback();                         // 计算遥控器数据并更新状态

    protected:

        crsf_radio_switch_state_t switch_state;   //遥控器开关状态结构体
        crsf_radio_switch_state_t pre_state;      //上一次遥控器开关状态

        crsf_radio_data_t switch_event;  //遥控器状态事件

        float rocker_offset = 992.0f; //摇杆偏移量，用于校准摇杆中立位置
        float rocker_scale = 800.0f;  //摇杆总刻度 

        uint32_t pre_flag = 0; //上一次的标志位，用于判断遥控器数据帧是否发生变化

        crsf_connection_status_e connection_status = CRSF_Connection_Status_Disable; //遥控器连接状态

        void data_process(const crsf_channels_t *channels); //处理遥控器数据

        void judge_toggle_switch(crsf_toggle_e *toggle_switch, uint8_t status, uint8_t *pre_status);
        void judge_push_switch(crsf_push_e *push_switch, uint8_t status, uint8_t *pre_status);
};

/**
 * @brief TBD遥控器数据处理类
 * @note 该类用于处理TBD遥控器数据，并提供接口获取摇杆和开关状态
 */
class crsf_tbd_class
{
    public:

        inline crsf_connection_status_e get_status();           // 获取遥控器连接状态

        inline float get_right_x();                             // 获取右摇杆X轴值
        inline float get_right_y();                             // 获取右摇杆Y轴值
        inline float get_left_x();                              // 获取左摇杆X轴值
        inline float get_left_y();                              // 获取左摇杆Y轴值

        inline float get_right_wheel();                         // 获取右滚轮值
        inline float get_left_wheel();                          // 获取左滚轮值

        inline crsf_push_e get_left_lock();                     // 获取左自锁开关状态
        inline crsf_push_e get_right_nlock();                   // 获取右非自锁开关状态

        inline crsf_toggle_e get_left_toggle();                 // 获取左拨动开关状态
        inline crsf_toggle_e get_right_toggle();                // 获取右拨动开关状态

        inline crsf_push_e get_left_switch();                   // 获取左拨动开关(两档)状态
        inline crsf_push_e get_right_switch();                  // 获取右拨动开关(两档)状态

        void alive_check();                                     // 检查遥控器是否在线
        void crsf_battery_send();                               // 发送电池电压数据给遥控器
        void crsf_calculate_callback();                         // 计算遥控器数据并更新状态

    protected:
        crsf_tbd_switch_state_t switch_state;   // TBD遥控器开关状态结构体
        crsf_tbd_switch_state_t pre_state;      // 上一次TBD遥控器开关状态

        crsf_tbd_data_t switch_event;           // 遥控器状态事件

        float battery_voltage = 0.0f;           // 电池电压

        float rocker_offset = 992.0f;           // 摇杆偏移量，用于校准摇杆中立位置
        float roller_offset = 997.0f;           // 滚轮偏移量，用于校准滚轮中立位置
        float rocker_scale = 818.0f;            // 摇杆总刻度 
        float roller_scale = 800.0f;            // 滚轮总刻度

        uint32_t pre_flag = 0;  //上一次的标志位，用于判断遥控器数据帧是否发生变化

        uint32_t time_stamp = 0;                // 上一次发送电池电压回传帧的时间戳, 用于发送限频
        uint16_t transmit_frequency = 2; // MCU给遥控器的发送频率(默认100Hz)

        crsf_connection_status_e connection_status = CRSF_Connection_Status_Disable; // 遥控器连接状态

        void data_process(const crsf_channels_t *channels); // 处理遥控器数据

        void judge_toggle_switch(crsf_toggle_e *toggle_switch, uint8_t status, uint8_t *pre_status);
        void judge_push_switch(crsf_push_e *push_switch, uint8_t status, uint8_t *pre_status);
};

// extern crsf_radio_class crsf_radio; // radio遥控器对象实例
extern crsf_tbd_class crsf_tbd;     // TBD遥控器对象实例

/**
 * @brief 获取遥控器连接状态
 * @return 遥控器连接状态
 * @note 获取遥控器连接状态。
 */
inline crsf_connection_status_e crsf_radio_class::get_status()
{
    return (connection_status);
}

/**
 * @brief 获取右摇杆X轴值
 * @return 右摇杆X轴值 [-1, 1]
 */
inline float crsf_radio_class::get_right_x()
{
    return (switch_event.right_x);
}

/**
 * @brief 获取右摇杆Y轴值
 * @return 右摇杆Y轴值 [-1, 1]
 */
inline float crsf_radio_class::get_right_y()
{
    return (switch_event.right_y);
}


/**
 * @brief 获取左摇杆X轴值
 * @return 左摇杆X轴值 [-1, 1]
 */
inline float crsf_radio_class::get_left_x()
{
    return (switch_event.left_x);
}

/**
 * @brief 获取左摇杆Y轴值
 * @return 左摇杆Y轴值 [-1, 1]
 */
inline float crsf_radio_class::get_left_y()
{
    return (switch_event.left_y);
}

/**
 * @brief 获取滚轮值
 * @return 滚轮值 [-1, 1]
 */
inline float crsf_radio_class::get_wheel()
{
    return (switch_event.wheel);
}

/**
 * @brief 获取左自锁开关状态
 * @return 左自锁开关状态
 */
inline crsf_push_e crsf_radio_class::get_left_lock()
{
    return (switch_event.left_lock);
}

/**
 * @brief 获取右自锁开关状态
 * @return 右自锁开关状态
 */
inline crsf_push_e crsf_radio_class::get_right_lock()
{
    return (switch_event.right_lock);
}

/**
 * @brief 获取左非锁开关状态
 * @return 左非锁开关状态
 */
inline crsf_push_e crsf_radio_class::get_left_nlock()
{
    return (switch_event.left_nlock);
}

/**
 * @brief 获取左拨动开关状态
 * @return 左拨动开关状态
 */
inline crsf_toggle_e crsf_radio_class::get_left_toggle()
{
    return (switch_event.left_toggle);
}

/**
 * @brief 获取右拨动开关状态
 * @return 右拨动开关状态
 */
inline crsf_toggle_e crsf_radio_class::get_right_toggle()
{
    return (switch_event.right_toggle);
}

/**
 * @brief 获取TBD遥控器连接状态
 * @return TBD遥控器连接状态
 */
inline crsf_connection_status_e crsf_tbd_class::get_status()
{
    return (connection_status);
}

/**
 * @brief 获取右摇杆X轴值
 * @return 右摇杆X轴值 [-1, 1]
 */
inline float crsf_tbd_class::get_right_x()
{
    return (switch_event.right_x);
}

/**
 * @brief 获取右摇杆Y轴值
 * @return 右摇杆Y轴值 [-1, 1]
 */
inline float crsf_tbd_class::get_right_y()
{
    return (switch_event.right_y);
}

/**
 * @brief 获取左摇杆X轴值
 * @return 左摇杆X轴值 [-1, 1]
 */
inline float crsf_tbd_class::get_left_x()
{
    return (switch_event.left_x);
}

/**
 * @brief 获取左摇杆Y轴值
 * @return 左摇杆Y轴值 [-1, 1]
 */
inline float crsf_tbd_class::get_left_y()
{
    return (switch_event.left_y);
}

/**
 * @brief 获取右滚轮值
 * @return 右滚轮值 [-1, 1]
 */
inline float crsf_tbd_class::get_right_wheel()
{
    return (switch_event.right_wheel);
}

/**
 * @brief 获取左滚轮值
 * @return 左滚轮值 [-1, 1]
 */
inline float crsf_tbd_class::get_left_wheel()
{
    return (switch_event.left_wheel);
}

/**
 * @brief 获取左自锁开关状态
 * @return 左自锁开关状态
 */
inline crsf_push_e crsf_tbd_class::get_left_lock()
{
    return (switch_event.left_lock);
}

/**
 * @brief 获取右非自锁开关状态
 * @return 右非自锁开关状态
 */
inline crsf_push_e crsf_tbd_class::get_right_nlock()
{
    return (switch_event.right_nlock);
}

/**
 * @brief 获取左拨动开关状态
 * @return 左拨动开关状态
 */
inline crsf_toggle_e crsf_tbd_class::get_left_toggle()
{
    return (switch_event.left_toggle);
}

/**
 * @brief 获取右拨动开关状态
 * @return 右拨动开关状态
 */
inline crsf_toggle_e crsf_tbd_class::get_right_toggle()
{
    return (switch_event.right_toggle);
}

/**
 * @brief 获取左拨动开关(两档)状态
 * @return 左拨动开关状态
 */
inline crsf_push_e crsf_tbd_class::get_left_switch()
{
    return (switch_event.left_switch);
}

/**
 * @brief 获取右拨动开关(两档)状态
 * @return 右拨动开关状态
 */
inline crsf_push_e crsf_tbd_class::get_right_switch()
{
    return (switch_event.right_switch);
}

