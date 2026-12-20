# 靶车模块说明文档

> 模块目录：`User/APP/targt_car/`
> 关联驱动：`User/Drive/brush_motor/dm_motor/`（`dm_motor_normal_class`）
> 控制任务：`car_runing()`（`Core/Src/freertos.c` 弱定义，`targt_car.cpp` 强定义）
> 文档版本：v0.1（2026-12-20）

## 1. 系统架构

### 1.1 硬件与通信模式

靶车由两台 DM3519 电机组成：

- **平动电机**：驱动轮/同步带，输出轴角速度经等效半径换算为靶车平动线速度
- **转动电机**：直接驱动目标旋转，输出轴角速度即靶车转动角速度

两电机均使用 DM 传统模式速度控制报文（`Motor_DM_Control_Method_Normal_Omega`），挂载在 FDCAN1 总线上，主控制任务周期 1ms。

### 1.2 数据流

```text
CRSF 遥控器 / 速度设置接口 / 平动·转动挡位(停止/匀速/正弦波/变化)
        ↓
target_translation_speed (m/s) / target_rotation_speed (rad/s)
        ↓ 速度斜坡规划 (Slope_First_TARGET)
slope_translation_speed / slope_rotation_speed
        ↓ 单位换算
motor_target_omega[0] (rad/s) / motor_target_omega[1] (rad/s)
        ↓ dm_motor_normal_class::set_control_omega + calculate_callback
DM3519 速度模式控制报文 (0x201 / 0x202)
        ↑
DM3519 反馈报文 (0x11 / 0x12) → can_distribution → can_rx_callback()
        ↓
反馈角速度 → 低通滤波 → now_translation_speed / now_rotation_speed
```

### 1.3 文件结构

| 文件 | 说明 |
|---|---|
| `User/APP/targt_car/targt_car.h` | 控制方式枚举、状态结构体 `targt_car_t`、对外接口声明、运动学与参数说明 |
| `User/APP/targt_car/targt_car.cpp` | 初始化、模式切换、测量、速度规划、电机下发、`car_runing()` 任务实现 |
| `User/APP/targt_car/targt_car.md` | 本模块说明文档 |
| `User/Drive/brush_motor/dm_motor/dm_motor.h/.cpp` | DM3519 驱动（传统模式速度/角度/MIT 模式、反馈解析、离线检测） |
| `User/Drive/algorithm/slope_math/` | 一维速度斜坡 `slope_class`（目标速度变化率限制） |
| `User/Drive/algorithm/wave_generator/` | 波形发生器 `wave_generator`（正弦挡目标速度生成） |
| `User/APP/safe_daemon_process/` | 统一离线检测（电机 `alive_check` 周期调用） |
| `User/Drive/data_distribution_center/can_distribution/` | CAN 接收统一分发层 |

## 2. 数据类型定义

### 2.1 控制方式枚举 `targt_car_method_e`

| 枚举值 | 含义 |
|---|---|
| `Targt_Car_Lock_Method` | 锁定模式，目标速度置零，上电默认方式 |
| `Targt_Car_Manual_Method` | 手动模式，使用 CRSF 遥控器 |
| `Targt_Car_Pro_Auto_Method` | 程序自动/挡位模式，按平动/转动独立挡位（停止/匀速/正弦波/变化）输出（可由 LCD/串口等外部接口或遥控器开关切换进入） |

### 2.2 单轴挡位模式 `targt_car_gear_e`

| 枚举值 | 含义 |
|---|---|
| `Targt_Car_Gear_Stop` | 停止挡，输出置零，上电默认 |
| `Targt_Car_Gear_Constant` | 匀速挡，输出恒定速度 `speed` |
| `Targt_Car_Gear_Sine` | 正弦波挡，由仓库 `wave_generator`（`WAVE_SINE`）生成目标速度 `speed * sin(2π f t)` |
| `Targt_Car_Gear_Varying` | 变化挡：最大幅值为 `speed`（取绝对值），在 `-A` 与 `+A` 之间按固定步进往返切换（平动步进 0.1 m/s、转动步进 0.5 rad/s），每个速度等级保持 `varying_step_time`（平动最低 4.0s、转动最低 5.0s）；仅最大幅值与变化间隔时间可配置，使用 `targt_car_set_translation_varying()` / `targt_car_set_rotation_varying()` 设置 |

每个轴使用独立挡位通道 `targt_car_gear_channel_t`：

| 字段 | 含义 |
|---|---|
| `gear` | 挡位模式 |
| `speed_limit` | 该轴速度/幅值限幅（平动 m/s、转动 rad/s），初始化时设置 |
| `speed` | 匀速挡速度 / 正弦挡幅值（带方向）/ 变化挡最大幅值（取绝对值），平动 m/s、转动 rad/s |
| `frequency` | 正弦挡频率，Hz，默认 0.5，范围 0.01~5.0，同步写入 `wave_generator` |
| `wave` | 仓库波形发生器 `wave_generator_t`（`WAVE_SINE`，`amplitude = speed`，`offset = 0`） |
| `varying_step` | 变化挡固定步进，平动 0.1 m/s、转动 0.5 rad/s（初始化固定，不通过 LCD 修改） |
| `varying_min_step_time` | 变化挡最低变化间隔时间，平动 4.0s、转动 5.0s |
| `varying_step_time` / `varying_elapsed_time` | 变化挡每次变化间隔时间 s（下限见上）/ 当前间隔已保持时间 s |
| `varying_half_steps` | 变化挡单程步数 N（最大幅值 = N × `varying_step`） |
| `varying_level_index` | 当前速度等级索引 0..2N（0 = -A，2N = +A） |
| `varying_direction` | 当前变化方向（+1 向 +A，-1 向 -A） |
| `output` | 挡位目标速度输出（未经斜坡限制），平动 m/s、转动 rad/s |

> 数组下标统一使用轴索引枚举 `targt_car_axis_e`：`Targt_Car_Axis_Translation = 0`、`Targt_Car_Axis_Rotation = 1`、`Targt_Car_Axis_Num = 2`。
> 变化挡运行时自动将 `varying_step_time` 限制为不低于该轴最低间隔（平动 4s、转动 5s）；根据 `speed` 与固定 `varying_step` 计算单程步数 N，在 `-N*step` 到 `+N*step` 间逐级上升/下降并往返循环（如转动设 5 rad/s，则 -5.0/-4.5/.../+5.0/+4.5/.../-5.0，每个速度保持设定间隔时间）；幅值/计时/波形/反馈/斜坡输出为 NaN/Inf 时安全置 0。
> 正弦挡由仓库波形发生程序 `wave_generator` 生成（`wave_generator_init` / `wave_generator_set_frequency` / `wave_generator_set_amplitude` / `wave_generator_calc`）；切入正弦挡时重新初始化 `wave_generator`（清除上次挡位遗留的平滑/相位状态，幅值从 0 平滑起振）并 `wave_generator_enable`，切到其他挡位时 `wave_generator_disable`。同挡位运行中调节幅值/频率时保留相位，`wave_generator` 默认按 0.3s 平滑过渡。
> 挡位只给出目标速度、不做滤波；目标速度的变化率由仓库斜坡函数 `slope_class`（`slope_translation` / `slope_rotation`，步长 `0.015 m/s`、`0.012 rad/s` per 1ms）直接限制，启动/切换时目标速度按斜坡逐步变化，避免速度突变冲击。

### 2.3 控制总结构体 `targt_car_t`

全局唯一实例：`targt_car`（便于 Ozone 直接搜索观察）。

| 分类 | 成员 | 单位/含义 |
|---|---|---|
| 绑定对象 | `crsf` | CRSF 遥控器对象指针 |
| 观测 | `now_translation_speed` | 当前平动速度，m/s |
| 观测 | `now_rotation_speed` | 当前转动角速度，rad/s |
| 观测 | `now_translation_omega` | 平动电机反馈角速度（滤波后），rad/s |
| 观测 | `now_rotation_omega` | 转动电机反馈角速度（滤波后），rad/s |
| 观测 | `translation_alive_status` / `rotation_alive_status` | 电机在线状态，`true` 在线 |
| 观测 | `error_flag` | 立即错误标志，任一电机离线为 `true` |
| 观测 | `error_latched` | 掉线锁存标志，需安全操作解除 |
| 控制 | `target_translation_speed` | 当前目标平动速度，m/s |
| 控制 | `target_rotation_speed` | 当前目标转动角速度，rad/s |
| 挡位 | `translation_gear` / `rotation_gear` | 平动 / 转动独立挡位通道（模式、限幅、速度、频率、目标输出、波形发生器） |
| 控制 | `slope_translation_speed` | 斜坡输出平动速度，m/s |
| 控制 | `slope_rotation_speed` | 斜坡输出转动角速度，rad/s |
| 对象 | `slope_translation` / `slope_rotation` | 一维速度斜坡对象 |
| 对象 | `lowpass_filter[Targt_Car_Axis_Num]` | 反馈速度一阶低通滤波，下标见 `targt_car_axis_e` |
| 电机量 | `motor_target_omega[Targt_Car_Axis_Num]` | 下发目标角速度（电机输出轴），rad/s |
| 电机量 | `motor_now_omega[Targt_Car_Axis_Num]` | 未滤波反馈角速度（电机输出轴），rad/s |
| 电机量 | `motor_mos_temperature[Targt_Car_Axis_Num]` / `motor_rotor_temperature[Targt_Car_Axis_Num]` | MOS / 线圈温度，℃ |
| 电机对象 | `translation_motor` / `rotation_motor` | `dm_motor_normal_class` 对象 |
| 状态 | `now_method` / `last_method` | 当前 / 上次控制方式 |
| 状态 | `target_method` / `target_method_valid` | 目标控制方式（LCD/串口等外部输入设置）/ 是否已被设置；遥控器离线时生效 |

### 2.4 驱动侧数据结构（`dm_motor.h`）

- `dm_motor_control_method`：`Motor_DM_Control_Method_Normal_Omega` 为传统模式速度控制报文
- `dm_motor_control_status`：反馈中的控制状态（使能/失能/过压/过流/过温/掉线等）
- `dm_motor_rx_data_normal`：传统模式反馈裸报文（8 字节）
- `dm_motor_tx_data_velocity`：速度控制报文（4 字节 `float control_omega`）
- `dm_motor_status`：`Motor_DM_Status_Enable` / `Motor_DM_Status_Disable`（由 `alive_check()` 维护）

## 3. 协议 / 命令码列表

### 3.1 DM3519 传统模式速度控制（FDCAN1，标准帧）

| 用途 | CAN ID | 长度 | 数据 |
|---|---|---:|---|
| 平动电机反馈 | `0x11` | 8 字节 | 状态 + 角度 + 角速度 + 扭矩 + MOS/线圈温度 |
| 平动电机速度控制 | `0x201`（配置基址 `0x01` + `0x200`） | 4 字节 | `float control_omega`，rad/s，电机输出轴 |
| 转动电机反馈 | `0x12` | 8 字节 | 同上 |
| 转动电机速度控制 | `0x202`（配置基址 `0x02` + `0x200`） | 4 字节 | `float control_omega`，rad/s，电机输出轴 |
| 使能报文 | 控制 ID（`0x201` / `0x202`） | 8 字节 | `FF FF FF FF FF FF FF FC` |
| 清错报文 | 控制 ID（`0x201` / `0x202`） | 8 字节 | `FF FF FF FF FF FF FF FB` |
| 失能报文 | 控制 ID（`0x201` / `0x202`） | 8 字节 | `FF FF FF FF FF FF FF FD` |

> 说明：`init()` 时传入的是控制 ID 基址（`0x01` / `0x02`），速度模式下驱动内部自动 `+0x200` 得到实际发送 ID。反馈 ID 与上位机 `Master_ID` 一致，控制基址与上位机 `CAN_ID` 一致，量程 PMAX/VMAX/TMAX 必须与上位机配置一致（当前 `3.1415926 / 30 / 10`）。

### 3.2 CRSF 遥控器

- 通道映射：右摇杆 Y 轴 → 平动速度；左摇杆 Y 轴 → 转动角速度；左拨动开关 → 下档锁定 / 中档手动 / 上档锁定
- 连接状态：由 `crsf_class::crsf_alive_check()` 维护 `connection_status`，`targt_car_update_mode()` 每 100ms（100 拍）调用一次 `crsf_alive_check()` 刷新连接状态
- 手动模式下遥控器离线：使用屏幕/其他外部接口设置的目标速度（挡位通道输出，默认 0），屏幕仍可直接控制
- 摇杆速度共享：遥控器在线且摇杆值变化（或重新上线）时更新共享目标速度；摇杆不动时保留屏幕/外部接口设置的目标速度（后变化者生效）
- 方式共享：遥控器重新上线或左拨动开关位置变化（边沿触发）时，按开关位置更新共享目标控制方式 `target_method`（下/上=锁定，中=手动），LCD 同步显示；开关位置不变时不会重复覆盖，LCD/其他外部接口可随时切换目标控制方式（几种方式相互独立又相互影响）

### 3.3 外部控制接口（LCD 屏幕 / 蓝牙串口等外部输入）

LCD 屏幕模块 `User/APP/lcd_show/`（ST7789 73x219，五向按键）已接入，用于显示当前控制方式并设置目标控制方式与目标速度：
- 显示 `targt_car.now_method`（当前控制方式，显示在 `State` 行并附 `RC ON`/`RC OFF` 遥控器在线标识）、`targt_car.target_method`（共享目标控制方式，显示在 `Mode` 行）、实际平动/转动速度（`Vnow`/`Wnow`，由电机反馈角速度实时计算，100ms 刷新）以及当前目标控制速度（`Vset`/`Wset`，直接对应 `targt_car.target_translation_speed` / `target_rotation_speed`）；
- 遥控器在线/离线时屏幕均可正常显示与设置，遥控器手动控制和屏幕设置可同时使用；
- 通过 `targt_car_set_target_method()` 设置目标控制方式（LOCK/MANUAL/AUTO）；
- 通过 `targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` 设置平动速度（±1.8 m/s，步进 0.1）与转动角速度（±8.0 rad/s，步进 0.5）；设置值直接作为靶车当前目标控制速度，在手动模式（MANU）下按设定值运行；LOCK 下 Vset/Wset 固定配置为 0 且不可选择修改（`targt_car_set_target_method(LOCK)` 同时将两轴挡位复位为停止并清零目标速度）；AUTO 由挡位配置/默认配置驱动，运行后 Vset/Wset 显示 `nan` 且不可选择修改；电机离线/掉线锁存期间斜坡给定和电机输出置零，逻辑目标速度保留设置值；
- MANU/AUTO 流程统一：选择 `Mode` 后第一次按中间键仅确认模式并进入参数配置（MANU 光标直接进入 `Vset`，配置 `Vset/Wset`；AUTO 光标直接进入 `VGear`，下方配置列表按当前选中的 `VGear/RGear` 模式动态显示对应属性与类型），配置阶段 `Mode` 固定不可改；在模式已确认但参数未确认期间，靶车实际目标控制方式与目标速度维持上一次已确认的值不变；参数选好后按一次中间键统一应用全部配置并生效（MANU 应用模式与全部手动速度，AUTO 应用全部挡位配置并启动，未修改则使用默认配置：平动匀速 0.5 m/s，转动正弦幅值 5 rad/s、频率 0.5 Hz）。LOCK 无可配置参数，选择 `Mode=LOCK` 按中间键后直接生效，`Vset/Wset` 固定为 0 且不可修改，两轴挡位复位为停止并清零目标速度。变化挡（VARY）仅可配置最大幅值与变化间隔时间：平动固定步进 0.1m/s、最低间隔 4s；转动固定步进 0.5rad/s、最低间隔 5s；在 ±最大幅值之间逐级往返变化；
- 左/右键调整当前选中项（暂存，未确定项整行含光标箭头以橙色显示，只有按中间键确定后才清除待确定状态），中间键（PRESS）确定并生效。

蓝牙串口等其他外部输入不在本模块实现，同样统一通过本模块对外接口设置目标控制方式、目标速度/挡位：

- `targt_car_set_target_method()`：设置共享目标控制方式（锁定/手动/程序自动），遥控器在线/离线时均有效；设置为 AUTO 且平动/转动挡位均为 Stop(未配置) 时，自动应用默认 AUTO 配置（平动匀速 0.5 m/s，转动正弦幅值 5 rad/s、频率 0.5 Hz）
- `targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` / `targt_car_set_speed()`：设置目标控制速度（同步配置匀速挡，直接写入目标速度）
- `targt_car_set_translation_gear()` / `targt_car_set_rotation_gear()`：设置单轴挡位（停止/匀速/正弦波/变化）；变化挡建议使用 `targt_car_set_translation_varying(amplitude, step_time)` / `targt_car_set_rotation_varying(amplitude, step_time)` 同时设置最大幅值与变化间隔时间
- `targt_car_set_*_gear_speed()` / `targt_car_set_*_gear_frequency()`：单独调整速度/幅值与正弦频率

多控制方式共享仲裁（相互独立又相互影响）：所有方式都只设置目标（`target_method` / 目标速度 / 挡位），不直接改写 `now_method`，由 `targt_car_update_mode()` 统一仲裁：
- 遥控器在线时：屏幕/外部接口可正常设置目标控制方式与速度并显示数据；遥控器左拨动开关位置变化或重新上线时，按开关位置更新共享目标控制方式并同步刷新屏幕（与屏幕切换互相覆盖，后变化者生效）；开关位置不变时不会重复覆盖屏幕设置；
- 遥控器离线时：屏幕/外部接口设置的目标控制方式与速度继续有效，按目标控制方式运行；
- 未设置目标控制方式时：保持原“挡位非零自动进入程序自动”逻辑。

## 4. 接口说明

### 4.1 对外接口（`targt_car.h`）

| 函数 | 说明 | 单位/范围 |
|---|---|---|
| `void targt_car_init(void)` | 绑定对象、初始化电机/斜坡/滤波、注册 CAN 与离线检测 | — |
| `void targt_car_update_mode(void)` | 根据遥控器 / 目标控制方式 / 挡位配置更新控制方式 | — |
| `void targt_car_set_translation_speed(const float &__speed)` | 设置目标平动速度并同步平动匀速挡（直接作为当前目标速度），NaN/Inf 置 0 并限幅 | m/s，±1.8 |
| `void targt_car_set_rotation_speed(const float &__speed)` | 设置目标转动角速度并同步转动匀速挡（直接作为当前目标速度），NaN/Inf 置 0 并限幅 | rad/s，±8.0 |
| `void targt_car_set_speed(const float &__translation_speed, const float &__rotation_speed)` | 同时设置平动与转动目标速度（同步匀速挡） | m/s、rad/s |
| `void targt_car_set_translation_gear(gear, speed, frequency)` | 设置平动挡位（模式/速度/频率）；`gear = Targt_Car_Gear_Varying` 时 `speed` 为最大幅值（取绝对值），间隔时间沿用当前 `varying_step_time` | m/s，Hz |
| `void targt_car_set_rotation_gear(gear, speed, frequency)` | 设置转动挡位（模式/速度/频率） | rad/s，Hz |
| `void targt_car_set_translation_varying(amplitude, step_time)` | 设置平动变化挡：最大幅值（取绝对值，限幅 1.8m/s，固定步进 0.1m/s）与变化间隔时间（最低 4s） | m/s，s |
| `void targt_car_set_rotation_varying(amplitude, step_time)` | 设置转动变化挡：最大幅值（取绝对值，限幅 8.0rad/s，固定步进 0.5rad/s）与变化间隔时间（最低 5s） | rad/s，s |
| `void targt_car_set_translation_gear_speed(const float &__speed)` | 单独修改平动挡位速度/幅值 | m/s，±1.8 |
| `void targt_car_set_rotation_gear_speed(const float &__speed)` | 单独修改转动挡位速度/幅值 | rad/s，±8.0 |
| `void targt_car_set_translation_gear_frequency(const float &__frequency)` | 单独修改平动正弦挡频率 | Hz，0.01~5.0 |
| `void targt_car_set_rotation_gear_frequency(const float &__frequency)` | 单独修改转动正弦挡频率 | Hz，0.01~5.0 |
| `void targt_car_set_target_method(const targt_car_method_e &__method)` | 设置共享目标控制方式（遥控器在线/离线均有效，非法值忽略） | LOCK / MANUAL / AUTO |
| `void targt_car_clear_error_latch(void)` | 两电机均在线时解除掉线锁存 | — |
| `void targt_car_update_measure(void)` | 更新存活状态、反馈速度滤波、温度观测 | — |
| `void targt_car_overall_mobile_control(void)` | 靶车整体移动控制：按控制方式选择目标速度、处理安全状态和限幅、执行斜坡规划 | — |
| `void targt_car_whole_remote_control(void)` | CRSF 遥控器手动映射 | m/s、rad/s |
| `void targt_car_whole_auto_control(void)` | 程序自动/挡位模式：平动/转动挡位独立计算（匀速/正弦波/变化） | — |
| `void targt_car_motor_calculate(void)` | 速度换算、二次限幅、速度模式下发 | rad/s |
| `extern "C" void car_runing(void *argument)` | 主控制任务（强定义覆盖 freertos.c 弱定义），1ms 周期 | — |

### 4.2 观测方式

模块无额外 getter，状态集中在全局 `targt_car` 结构体内，可在 Ozone / 调试器中直接观察 `targt_car.now_*`、`targt_car.error_latched`、`targt_car.motor_target_omega` 等字段。

### 4.3 驱动接口依赖（`dm_motor_normal_class`）

| 接口 | 本模块用途 |
|---|---|
| `init(hcan, rx_id, tx_id, method, pmax, vmax, tmax)` | 初始化两台电机为速度模式 |
| `set_control_omega(float)` | 设置目标输出轴角速度，rad/s |
| `calculate_callback()` | 根据反馈状态输出速度报文 / 使能 / 清错 |
| `can_rx_callback()` | CAN 接收回调中解析反馈 |
| `alive_check()` | 由安全守护进程调用，更新在线状态 |
| `get_status()` / `get_now_omega()` / `get_now_*_temperature()` | 测量值读取 |

## 5. 初始化流程

初始化入口 `targt_car_init()`，由 `car_runing()` 任务启动时立即调用：

1. 绑定 `targt_car.crsf = &crsf`。
2. 初始化电机（传统模式速度控制）：
   - `translation_motor.init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f)`
   - `rotation_motor.init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f)`
3. `targt_car_slope_init()`：上电重建斜坡对象并按 `0.015 m/s`、`0.012 rad/s`（每 1ms）初始化，输出清零。
4. 初始化两个一阶低通滤波器：截止频率 50Hz，采样周期 1ms。
5. 状态量清零：`target_*`、`now_*`、温度、存活状态；`error_flag = true`、`error_latched = false`；初始化平动/转动挡位通道（默认停止挡、正弦频率 0.5Hz、写入各轴速度限幅）。
6. 设置上电默认锁定：`now_method = last_method = Targt_Car_Lock_Method`；`target_method = Targt_Car_Lock_Method`，`target_method_valid = false`（未被外部输入设置）。
7. 注册 CAN 接收回调到统一分发层：
   - `can_distribution_register(1, 0x11, targt_car_translation_motor_rx_client)`
   - `can_distribution_register(1, 0x12, targt_car_rotation_motor_rx_client)`
8. 注册离线检测到安全守护进程：
   - `SAFE_DAEMON_PROCESS_REGISTER("targt_car_translation_motor", targt_car.translation_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS)`
   - `SAFE_DAEMON_PROCESS_REGISTER("targt_car_rotation_motor", targt_car.rotation_motor, SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS)`

初始化完成后 `car_runing()` 调用 `osDelay(1000)`，随后进入 1ms 控制循环。安全守护进程本身有 1000ms 启动静默期，首轮检测在约 1100ms 后完成；在此之前 `safe_daemon_process_is_ready()` 为 0，不会触发掉线锁存，斜坡给定和电机输出保持为 0（逻辑目标速度可由屏幕/接口设置）。

## 6. 收发逻辑

### 6.1 CAN 接收

- 总线级中断只在 `can_distribution.cpp` 处理，按 `(总线号, CAN ID)` 查表分发。
- 本模块接收回调：
  - `targt_car_translation_motor_rx_client()` → `targt_car.translation_motor.can_rx_callback()`
  - `targt_car_rotation_motor_rx_client()` → `targt_car.rotation_motor.can_rx_callback()`
- 回调中不做阻塞/日志/动态内存操作，仅由驱动完成反馈解析。

### 6.2 CAN 发送

- 由 `targt_car_motor_calculate()` 每 1ms 调用一次 `dm_motor_normal_class::calculate_callback()`。
- 驱动根据反馈状态选择发送内容：
  - 反馈状态为使能：发送 4 字节速度报文（`float control_omega`，rad/s）
  - 反馈状态为失能：发送 8 字节使能报文
  - 反馈状态异常：发送 8 字节清错报文
- 收发均通过 `bsp_fdcan_send()` 完成，应用层不直接调用 HAL。

### 6.3 发送节流

- 速度报文随 1ms 控制周期发送。
- 离线状态下安全守护进程按 `SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS = 100ms` 周期调用 `alive_check()`，离线时驱动内部重发使能报文；安全态分支仍每 1ms 调用 `calculate_callback()`，不跳过下发环节。

## 7. 反馈解析与换算

### 7.1 DM3519 反馈报文（驱动内部解析）

`dm_motor_rx_data_normal`（8 字节，打包结构）：

| 字节 | 字段 | 解析方式 |
|---|---|---|
| 0 | `can_id`（低 4 位）+ `control_status_enum`（高 4 位） | 校验 `can_id == rx_id & 0x0f`，状态写入 `control_Status` |
| 1~2 | `angle_reverse` | 大小端转换后 16 位编码器值，映射为角度 rad（量程 `angle_max = 3.1415926`） |
| 3 + 4 高 4 位 | 角速度 12 位 | 映射到 `[-omega_max, +omega_max]`，`omega_max = 30 rad/s` |
| 4 低 4 位 + 5 | 扭矩 12 位 | 映射到 `[-torque_max, +torque_max]`，`torque_max = 10 Nm` |
| 6 | `mos_temperature` | MOS 温度，℃ |
| 7 | `rotor_temperature` | 线圈温度，℃ |

驱动对 NaN/Inf 反馈量做置 0 保护。本模块使用 `get_now_omega()`、`get_now_mos_temperature()`、`get_now_rotor_temperature()`。

### 7.2 本模块换算

- 平动电机反馈角速度 → 低通滤波（50Hz、1ms）→ `now_translation_omega`（rad/s）
- 转动电机反馈角速度 → 低通滤波（50Hz、1ms）→ `now_rotation_omega`（rad/s）
- 平动线速度：`now_translation_speed = now_translation_omega * 0.0761f`（m/s）
- 转动角速度：`now_rotation_speed = now_rotation_omega`（rad/s）

控制侧换算（`targt_car_motor_calculate()`）：

- 平动：`translation_omega = slope_translation_speed / 0.0761f`（rad/s）
- 转动：`rotation_omega = slope_rotation_speed`（rad/s）
- 若实车电机安装方向相反：需在 `targt_car_update_measure()` 与 `targt_car_motor_calculate()` 的对应换算处同时取反，保证反馈方向与指令方向一致

## 8. 输出限幅

| 层级 | 位置 | 限幅值 |
|---|---|---|
| 指令层（接口） | `targt_car_set_translation_speed()` | 平动 ±1.8 m/s（等效匀速挡） |
| 指令层（接口） | `targt_car_set_rotation_speed()` | 转动 ±8.0 rad/s（等效匀速挡） |
| 指令层（挡位） | `targt_car_gear_channel_update()` | 平动 ±1.8 m/s，转动 ±8.0 rad/s |
| 指令层（遥控器） | `targt_car_whole_remote_control()` | 平动 ±1.8 m/s，转动 ±8.0 rad/s，死区 0.08 |
| 指令层（统一） | `targt_car_overall_mobile_control()` | 平动 ±1.8 m/s，转动 ±8.0 rad/s |
| 换算层 | `targt_car_motor_calculate()` | 电机目标角速度 ±30.0 rad/s |
| 驱动层 | `dm_motor_normal_class::calculate_callback()` | `control_omega` 限幅到 `±omega_max`（30 rad/s） |

平动满速换算：`1.8 / 0.0761 ≈ 23.65 rad/s`，小于电机 VMAX 30 rad/s，留有余量。

## 9. 离线检测与安全层

### 9.1 电机离线

- 检测：`safe_daemon_process` 每 `100ms` 调用 `dm_motor_normal_class::alive_check()`，其通过反馈帧计数 `flag` 与 `pre_flag` 比较判定；无新帧则 `motor_status = Motor_DM_Status_Disable`，并尝试重发使能。
- 上层动作：
  - `targt_car_update_measure()` 通过安全守护 API `safe_daemon_process_is_online()` 查询两电机在线状态，更新 `translation_alive_status` / `rotation_alive_status` / `error_flag`
  - 通过 `safe_daemon_process_is_ready()` 判断首轮评估是否完成；未就绪时 `error_flag = true` 保持目标速度为 0
  - 安全守护完成首轮评估后，任一电机离线立即置位 `error_latched`
  - 掉线或锁存期间斜坡给定置零（平滑降速，电机输出为 0），逻辑目标速度 `target_*_speed` 保留屏幕/外部接口设置值；仍继续调用 `calculate_callback()` 下发零目标/使能/清错报文
- 解除锁存：
  - 有遥控器：操作手切回锁定档且两电机在线，`targt_car_overall_mobile_control()` 自动清除 `error_latched`
  - 无遥控器：调用 `targt_car_clear_error_latch()`（仅在两电机均在线时生效）

### 9.2 遥控器离线

- 本模块未将遥控器注册到安全守护进程，由 `targt_car_update_mode()` 每 100ms 调用一次 `crsf_class::crsf_alive_check()` 刷新连接状态（帧计数窗口比较）
- 手动模式下 `get_connection_status() != CRSF_STATUS_CONNECTED` 时目标速度来自屏幕/挡位设置（未设置时为 0），屏幕仍可控制
- 无遥控器时不会阻塞程序接口控制：控制方式切换逻辑允许无遥控器场景进入程序自动模式
- 外部控制（LCD 屏幕/蓝牙串口等）通过本模块接口设置目标控制方式与目标速度/挡位，与遥控器共享目标控制方式：
  - 遥控器在线时：遥控器左拨动开关位置变化或重新上线时按开关位置更新共享目标控制方式（边沿触发）；摇杆速度变化或重新上线时更新共享目标速度；开关/摇杆不动时，LCD/外部接口仍可改写目标控制方式与目标速度，屏幕也可正常显示和设置速度；
  - 遥控器离线时：调用过 `targt_car_set_target_method()` 后按目标控制方式运行；未调用过时沿用“挡位非零进入程序自动”逻辑；屏幕仍可正常控制与设置；
  - 手动模式（遥控器离线）与自动模式的屏幕速度设置均直接作为靶车目标控制速度生效：`targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` 直接写入 `target_translation_speed` / `target_rotation_speed` 并同步匀速挡；锁定模式下目标速度为 0；电机离线/掉线锁存期间斜坡给定与电机输出置零，但逻辑目标速度保留设置值。

### 9.3 上电与模式切换安全

- 上电默认 `Targt_Car_Lock_Method`，所有目标速度为 0
- 安全守护静默期内不触发掉线锁存，但 `error_flag = true` 仍保证目标速度为零
- 模式切换（`now_method != last_method`）时不重置斜坡输出，保留当前规划速度并由斜坡平滑过渡到新模式目标速度，避免速度阶跃造成力矩冲击
- 挡位只输出目标速度、不滤波，目标速度变化由仓库斜坡函数 `slope_class` 限制，防止启动/切换速度突变冲击
- 速度接口与挡位参数对 NaN/Inf 输入置 0/默认值并限幅
- 安全层九问对应关系：

| 问题 | 本模块落点 |
|---|---|
| 遥控器离线怎么办 | `targt_car_whole_remote_control()` 判断连接状态，非在线时使用屏幕/挡位设置的目标速度（未设置时为 0） |
| 电机离线怎么办 | `safe_daemon_process` + `error_latched` 锁存 + 持续下发零指令 |
| 输出限幅在哪里 | 接口/控制/换算/驱动四层限幅，见第 8 节 |
| 锁定/安全态在哪里执行 | `Targt_Car_Lock_Method` 与 `error_latched` 分支 |
| 上电默认状态是什么 | `Targt_Car_Lock_Method`，目标速度 0，`error_latched = false` |

## 10. 使用示例

任务已由 `freertos.c` 创建，入口为 `car_runing()`，无需手动初始化。

### 10.1 无遥控器直接控制

```cpp
// 无遥控器连接时, 调用速度接口即自动进入程序自动挡位模式(等效设置匀速挡)
targt_car_set_translation_speed(1.2f); // 平动 1.2 m/s, 自动限幅 ±1.8
targt_car_set_rotation_speed(-6.0f);   // 转动 -6.0 rad/s, 自动限幅 ±8.0

// 或同时设置
targt_car_set_speed(1.2f, -6.0f);

// 停止(匀速挡速度设为0, 经斜坡平滑降到0)
targt_car_set_speed(0.0f, 0.0f);
```

### 10.2 掉线锁存后的恢复（无遥控器场景）

```cpp
if (!targt_car.error_flag)
{
    targt_car_clear_error_latch(); // 两电机均在线时解除锁存
    targt_car_set_speed(0.5f, 0.0f);
}
```

### 10.3 遥控器在线时

- 左拨动开关下档：锁定
- 左拨动开关中档：手动（右摇杆 Y 轴平动、左摇杆 Y 轴转动）
- 左拨动开关上档：锁定
- 在线时 LCD 屏幕同样可设置目标控制方式/速度并显示当前数据；拨动开关位置发生变化时会同步更新目标控制方式，之后屏幕也可再次切换（后变化者生效）

### 10.4 挡位控制（平动/转动独立）

```cpp
// 平动: 匀速 1.2 m/s; 转动: 正弦波, 幅值 6.0 rad/s, 频率 0.5 Hz
targt_car_set_translation_gear(Targt_Car_Gear_Constant, 1.2f);
targt_car_set_rotation_gear(Targt_Car_Gear_Sine, 6.0f, 0.5f);

// 单独修改速度/幅值与频率(不改变当前挡位模式)
targt_car_set_translation_gear_speed(0.8f);
targt_car_set_rotation_gear_frequency(0.2f);

// 某一轴停止, 另一轴继续运行
targt_car_set_rotation_gear(Targt_Car_Gear_Stop, 0.0f);

// 正弦挡: 幅值(速度)与频率可运行中在线调节, 不重置相位, 经 wave_generator 平滑过渡
targt_car_set_translation_gear(Targt_Car_Gear_Sine, 1.2f, 0.5f); // 幅值 1.2 m/s, 频率 0.5Hz
targt_car_set_translation_gear_speed(0.8f);                      // 调整正弦幅值, 限幅 ±1.8 m/s
targt_car_set_translation_gear_frequency(1.0f);                  // 调整正弦频率, 范围 0.01~5.0Hz
targt_car_set_rotation_gear_speed(6.0f);                         // 转动正弦幅值, 限幅 ±8.0 rad/s
targt_car_set_rotation_gear_frequency(0.2f);

// 变化挡: 仅配置最大幅值与每次变化间隔时间
// 平动: 最大幅值 0.5 m/s, 间隔 4.0s -> -0.5/-0.4/.../+0.5/+0.4/.../-0.5, 步进固定 0.1 m/s, 间隔最低 4s
targt_car_set_translation_varying(0.5f, 4.0f);
// 转动: 最大幅值 5.0 rad/s, 间隔 5.0s -> -5.0/-4.5/.../+5.0/+4.5/.../-5.0, 步进固定 0.5 rad/s, 间隔最低 5s
targt_car_set_rotation_varying(5.0f, 5.0f);
```

挡位只给出目标速度：正弦挡由仓库 `wave_generator` 生成正弦目标速度；变化挡按固定步进在 ±最大幅值之间往返切换；随后由 `slope_translation` / `slope_rotation` 斜坡函数限制每 1ms 的最大变化量，启动时按斜坡逐步加速到目标速度，无滤波环节。

### 10.5 LCD 屏幕操作（`User/APP/lcd_show/`）

屏幕显示内容（280x240 横屏）：

```text
State LOCK        RC OFF    顶部左右各占半屏: 左半 State + 四字母模式(LOCK/MANU/AUTO), 右半 RC ON/OFF; State 模式值按状态分色: LOCK 红/MANU 青(同 Vnow)/AUTO 紫/UNKN 白
Vnow              +0.9m/s   当前实际平动速度(青色, 100ms 刷新)
Wnow             +3.5rad/s  当前实际转动角速度(青色, 100ms 刷新)
─────────────────────────   细分隔线
MANU:       > Mode MANU / Vset +1.2m/s / Wset -3.5rad/s   目标方式与手动目标速度(可编辑); 确认模式后进入参数配置, 再次确定统一应用模式与全部速度
LOCK:       > Mode LOCK / Vset +0.0m/s / Wset +0.0rad/s   LOCK 无可配置参数, 确定 Mode=LOCK 后直接生效; Vset/Wset 固定为 0(浅灰不可选中/修改), 两轴挡位停止并清零
AUTO 配置:  Mode AUTO / VGear CONST / Vset +0.5m/s ...   确认 AUTO 后按 VGear/RGear 动态显示配置列表(上下键滚动, 光标从 VGear 开始)
AUTO 运行:  > Mode AUTO / Vset nan / Wset nan               AUTO 运行后 Vset/Wset 显示 nan 且不可选中修改
```

> 排版约定：
> - 全屏纯黑背景，无彩色背景块/高亮条；全部文字统一使用 12x24 字号（包括 State 与 RC），行距一致（38px）。
> - 顶部 `State` / `RC` 行左右各占半屏（各 140px）：左半屏显示 `State` + 控制方式四字母缩写（`LOCK` / `MANU` / `AUTO`），右半屏固定位置显示 `RC ON`（绿）/ `RC OFF`（红），无冒号。
> - 其余行左右两列：标签左对齐（x=16），数值右对齐（右边界 x=264）；当前值在上、目标值在下，中间以一条细灰线分隔。
> - 颜色区分当前值与目标值：当前值中 `State` 的模式值按状态分色（`LOCK` 红色、`MANU` 青色（与 `Vnow` 数值同色）、`AUTO` 紫色、`UNKN` 白色），`Vnow`、`Wnow` 为青色；目标设定普通为白色（标签浅灰）、选中行为黄色（左侧 `>` 光标）、已调整待确定行为橙色（选中时箭头/标签/数值整体橙色，优先于选中黄色）、不可修改项（`nan`）为浅灰色；标签为浅灰色。
> - 采用固定宽度字段直接覆盖刷新，避免旧字符残留；顶部状态行每次重绘前先整行清空再绘制；标签按固定 8 字符宽度左对齐补空格覆盖；按键操作：上/下选择条目，左/右调整暂存值，中间键确定。

- `UP/DOWN`：在条目间切换光标；MANU 为 3 项（Mode / Vset / Wset）；进入 MANU 参数配置时模式已确认（忽略 Mode 行左右调整）且光标直接落在 Vset/Wset 中的首个参数；LOCK 下光标仅停留在 Mode，Vset/Wset 为固定的 +0.0 且不可选中；AUTO 配置时按当前选中的 `VGear/RGear` 模式动态生成配置项（固定包含 `Mode / VGear / RGear`）：
  - 平动：`CONST` 显示 `Vset`（速度 m/s，±1.8，步进 0.1）；`SINE` 显示 `Vamp`（幅值 m/s）+ `Vfrq`（频率 0.1~5.0Hz）；`VARY` 显示 `Vamp`（最大幅值 m/s，0~1.8，步进 0.1）+ `Vtime`（每次变化间隔 s，4.0~60.0s，步进 1.0s）；
  - 转动：`CONST` 显示 `Wset`（速度 rad/s，±8.0，步进 0.5）；`SINE` 显示 `Wamp`（幅值 rad/s）+ `Wfrq`（频率 0.1~5.0Hz）；`VARY` 显示 `Wamp`（最大幅值 rad/s，0~8.0，步进 0.5）+ `Wtime`（每次变化间隔 s，5.0~60.0s，步进 1.0s）；
  可见 3 行并自动滚动，进入配置时模式已确认（忽略 Mode 行的左右调整）且光标直接落在 VGear；AUTO 运行时只有 Mode 可选（Vset/Wset 为 nan 不可选）；
- `LEFT/RIGHT`：调整当前选中项的暂存值（未确定项整行含光标箭头以橙色显示，直到按中间键确定后才恢复），此过程不立即下发；AUTO 配置项中 `VGear/RGear` 在 CONST/SINE/VARY 间循环，切换挡位后下方配置项立即按新挡位类型重排；VARY 挡仅可调最大幅值（平动 0.1m/s 步进、转动 0.5rad/s 步进）与每次变化间隔时间（1.0s 步进，平动最低 4.0s、转动最低 5.0s，固定步进分别 0.1m/s、0.5rad/s）；平动/转动正弦频率范围 0.1~5.0 Hz；
- AUTO 配置确认后进入运行画面，光标固定在 `Mode`；MANU 参数配置或普通界面确认完 `Vset/Wset` 参数后，选择指针自动回到 `Mode` 项；
- `PRESS`（中间键）：选择 `Mode=LOCK` 按确定后直接应用 LOCK 并将两轴目标速度/挡位清零，`Vset/Wset` 固定为 0 不可修改；选择 `Mode=MANU/AUTO` 时第一次按确定仅确认模式并进入参数配置（不立即切换/启动，期间实际目标方式与目标速度维持上一次已确认值），在 MANU 参数配置中再次按一次确定统一应用所选模式与当前全部手动速度，在 AUTO 参数配置中再次按一次确定统一应用当前全部配置参数并启动 AUTO（未改则默认：平动匀速 0.5 m/s，转动正弦幅值 5 rad/s、频率 0.5 Hz），随后切换到 Vset/Wset=nan 的运行画面；普通阶段在 MANU 的 Vset/Wset 上按确定同样一次应用全部手动速度；
- 上半区（当前值，统一 24 号字）：顶部一行左右各占半屏——左半显示 `State` + 当前控制方式四字母缩写（`LOCK` / `MANU` / `AUTO`，按状态分色：LOCK 红、MANU 青、AUTO 紫、UNKN 白），右半显示 `RC ON`（绿色）/ `RC OFF`（红色），无冒号、与 State 同字号；`Vnow` / `Wnow` 行显示实际平动速度与转动角速度（青色，100ms 刷新），与下方 `Vset`/`Wset` 命名格式保持一致；
- 下半区（目标值，同一 24 号字）：`Mode` 显示目标控制方式（同样使用四字母 `LOCK` / `MANU` / `AUTO`），MANU 下 `Vset` / `Wset` 显示目标速度（可编辑），LOCK 下 `Vset` / `Wset` 固定显示 `+0.0m/s` / `+0.0rad/s`（浅灰，不可选中修改）；普通为白色、选中为黄色（左侧 `>` 光标）、待确定为橙色（整行含箭头，优先于选中黄色）；AUTO 运行时 `Vset`/`Wset` 显示 `nan`（浅灰，不可修改）；
- 目标控制方式默认跟随当前控制方式显示，确定后 `target_method_valid = true`；MANU 速度设置等价于设置平动/转动匀速挡，LOCK 将两轴挡位复位为停止且 Vset/Wset 固定为 0；AUTO 运行由挡位配置驱动（VARY 变化挡在 ±最大幅值间按固定步进和设定间隔往返切换：平动步进 0.1m/s、最低间隔 4s，转动步进 0.5rad/s、最低间隔 5s）；
- 遥控器在线与离线时屏幕设置均立即生效；遥控器左拨动开关位置变化时会把共享目标控制方式更新为开关对应方式，并刷新屏幕 `State`/`Mode` 显示。

## 11. 关键参数与来源

| 参数 | 数值 | 单位 | 来源 | 状态 |
|---|---:|---|---|---|
| 控制周期 | 1 | ms | `car_runing()` `osDelay(1)` | 已实现 |
| 平动速度上限 | 1.8 | m/s | 需求给定 | 已实现 |
| 转动角速度上限 | 8.0 | rad/s | 需求给定 | 已实现 |
| 平动驱动轮等效半径 | 0.0761 | m | 暂沿用底盘轮半径 | 待实测确认 |
| 平动电机 CAN 总线 / 反馈 ID / 控制基址 | FDCAN1 / `0x11` / `0x01` | — | 按当前接线与 DM 上位机配置 | 待实车确认 |
| 转动电机 CAN 总线 / 反馈 ID / 控制基址 | FDCAN1 / `0x12` / `0x02` | — | 按当前接线与 DM 上位机配置 | 待实车确认 |
| DM3519 PMAX | 3.1415926 | rad | DM 上位机配置量程 | 需与上位机一致 |
| DM3519 VMAX | 30.0 | rad/s | 参考云台 DM 配置 | 需与上位机一致 |
| DM3519 TMAX | 10.0 | Nm | DM 驱动默认量程 | 需与上位机一致 |
| 平动斜坡步长 | 0.015 | m/s per 1ms | 参考 chassis | 待实车调整 |
| 转动斜坡步长 | 0.012 | rad/s per 1ms | 参考 chassis | 待实车调整 |
| 正弦挡默认频率 | 0.5 | Hz | 正弦挡默认值 | 可接口修改 |
| 正弦挡频率范围 | 0.01 ~ 5.0 | Hz | 参数保护限幅 | 已实现 |
| 反馈低通截止频率 | 50 | Hz | 参考 chassis，仅观测量平滑，不进入反馈环 | 已实现 |
| 遥控器死区 | 0.08 | 物理速度量 | 参考 chassis | 待实车调整 |
| 电机离线检测周期 | 100 | ms | `SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS` | 已实现 |
| 安全守护启动静默期 | 1000 | ms | `SAFE_DAEMON_PROCESS_STARTUP_DELAY_MS` | 已实现 |

## 12. 常见错误与排查

1. **电机不转**
   - 确认两台电机均接在 FDCAN1，CAN 终端电阻/接线正常；
   - 确认 DM 上位机 `Master_ID` 与反馈 ID（`0x11` / `0x12`）一致，`CAN_ID` 与控制基址（`0x01` / `0x02`）一致；
   - 确认上位机 VMAX 与代码中 `30 rad/s` 一致，否则反馈角速度换算错误、限幅也会偏差；
   - 确认安全守护已完成首轮检测（约上电 1.1s 后），`targt_car.error_flag == false`。

2. **调用速度接口无反应**
   - 无遥控器时可直接控制；
   - 遥控器在线时，若左拨动开关位置发生变化，会按开关位置更新目标控制方式（可能覆盖刚设置的模式），重新在 LCD/接口设置目标控制方式即可；
   - 确认目标控制方式为 `Targt_Car_Pro_Auto_Method`（屏幕 `Mode` 行确定为 `AUTO`）且速度非零；
   - 检查 `targt_car.error_latched` 是否为 `true`；
   - 检查 `targt_car.now_method` 是否为目标控制方式（LCD 屏幕 `Now` 行可直接查看）。

3. **方向相反**
   - 在 `targt_car_update_measure()` 与 `targt_car_motor_calculate()` 对应换算处同时取反（只改一处会导致反馈与指令方向不一致）。

4. **掉线后恢复不动作**
   - 掉线已锁存：有遥控器时先切回锁定档，两电机在线后再切回目标模式；
   - 无遥控器时在两电机均在线后调用 `targt_car_clear_error_latch()`。

5. **上电即锁存掉线**
   - 检查电机供电与 CAN 接线，确认安全守护首轮检测时电机已正常反馈；
   - 确认安全守护注册表未超容量（`SAFE_DAEMON_PROCESS_MAX`），注册失败可用 `safe_daemon_process_get_reject_count()` 观察。

6. **观测建议（Ozone）**
   - `targt_car.now_translation_speed` / `targt_car.now_rotation_speed`：实际速度观测
   - `targt_car.target_translation_speed` / `targt_car.target_rotation_speed`：控制目标
   - `targt_car.slope_translation_speed` / `targt_car.slope_rotation_speed`：斜坡输出
   - `targt_car.motor_target_omega[0..1]`：最终下发目标角速度
   - `targt_car.error_flag` / `targt_car.error_latched`：故障与锁存状态
   - `targt_car.now_method` / `targt_car.last_method`：当前控制方式与切换记录
   - `targt_car.translation_gear` / `targt_car.rotation_gear`：各轴挡位配置、目标速度 `output` 及内部波形发生器 `wave`