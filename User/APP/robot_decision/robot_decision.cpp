/**
 * @file robot_decision.cpp
 * @author Robin Liu (19038200162@163.com)
 * @brief 
 * @date 2026-08-21
 * @version 0.1
 * @copyright HNAU-Robot (c) 2026
 */

#include "fdcan.h"
#include "freeRTOS.h"
#include "cmsis_os2.h"

#include "robot_decision.h"
#include "can_distribution.h"

// 调用can板间通讯类的接收数据解析函数
static void can_comm_board_rx_client(const volatile FDCAN_RxFrame_TypeDef *frame)
{
    (void)frame;
    robot_decision.can_board_communication.rx_packet();
}

/*--------------------------机器人决策相关数据--------------------------------*/
// // 发射机构用于决策的源数据
// shoot_decision_source_t shoot_decision_source;  

// 底盘用于决策的源数据(底盘坐标系)
chassis_decision_source_t chassis_decision_source;  

// 机器人决策对象
robot_decision_class robot_decision;  



/**
 * @brief 机器人决策初始化
 * @note 绑定遥控器对象与各状态机的决策对象指针
 */
void robot_decision_init(void)
{
    // 绑定遥控器对象指针
    robot_decision.crsf = &crsf;
    robot_decision.hi12_imu = &hi12_data;

    // 绑定 BMI088 解算数据指针(否则 board_imu 为野指针, 解引用会硬件异常)
    robot_decision.board_imu = &imu_frame;

    // 绑定各状态机的决策对象指针

    robot_decision.can_board_communication.init(&hfdcan3, 0x6, 0x16, 500);

    // 注册can板间通讯接收回调函数
    can_distribution_register(3, 0x6, can_comm_board_rx_client);  
}

/*--------------------------机器人热量检测状态机--------------------------------*/

/*--------------------------机器人单发/连发选择状态机--------------------------------*/

/*--------------------------机器人传输数据(USB/CAN)更新(PC/底盘)--------------------------------*/

/**
 * @brief 机器人数据传输更新
 */
void robot_data_transmission_update(void)
{
    // 优先 IMU 的 yaw 角速度; 数据无效或非有限时退回轮速正解
    float chassis_angular = robot_decision.board_imu->gyro[2];
    if ((robot_decision.board_imu->data_valid == 0U) || !isfinite(chassis_angular))
    {
        chassis_angular = chassis_decision_source.chassis_now_vw;
    }
    // 保证发到 CAN 的一定是有限值
    if (!isfinite(chassis_angular))
    {
        chassis_angular = 0.0f;
    }

    robot_decision.can_board_communication.set_chassis_vx(chassis_decision_source.chassis_now_vx);
    robot_decision.can_board_communication.set_chassis_vy(chassis_decision_source.chassis_now_vy);
    robot_decision.can_board_communication.set_chassis_vw(chassis_angular);

    robot_decision.can_board_communication.transmit_data();
}

/*--------------------------机器人传输数据解析--------------------------------*/

// 后续清除USB的数据引用
void robot_data_transfer_analyze(uint8_t *buffer, uint16_t length)
{
    // 解析PC传输过来的数据
}

/**
 * @brief 决策中心任务
 * @note 该任务主要用于机器人决策状态机的计算与更新
 * @param argument 
 */
extern "C" void decision_center_task(void *argument)
{
    // 机器人决策对象初始化
    robot_decision_init();
    osDelay(100);
    for(;;)
    {
        robot_data_transmission_update();  // 数据传输更新
        robot_decision.can_board_communication.rx_unpack();  // CAN板间通讯数据解析
        osDelay(1);  // 延时1ms
    }
}

