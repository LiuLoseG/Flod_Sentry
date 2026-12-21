# 靶车模块说明文档

> 模块目录：`User/APP/targt_car/`
> 关联驱动：`User/Drive/brush_motor/dm_motor/`（`dm_motor_normal_class`）
> 控制任务：`car_runing()`（`Core/Src/freertos.c` 弱定义，`targt_car.cpp` 强定义）
> 文档版本：v0.2（2026-12-21）

## 1. 系统架构

### 1.1 硬件与通信模式

靶车由两台 DM3519 电机组成：

- **平动电机**：使用 DM 传统模式 MIT 力矩控制报文（`Motor_DM_Control_Method_Normal_MIT`）。电机内部减速比 19.20321（编码器位置为减速前转子侧多圈角，驱动反馈角速度为减速后输出轴角速度），输出轴经直径 85mm 同步轮（半径 0.0425m）与同步带驱动靶车，其余传动比 1:1：
  - 平动线速度 `v(m/s) = 输出轴角速度 × 0.0425`
  - 直线位移 `s(m) = 转子编码器角位移(rad) / 19.20321 × 0.0425`
  - 左右限位总行程 `690.16353 rad`（转子侧）≈ `35.94 rad`（输出轴）≈ `1.52745 m`（直线）
  - 应用层自闭环速度 PI 输出力矩指令，限幅 **0.8 Nm**（降低撞限位冲击）；基于编码器位置做软限位/停止带；默认上电位置放置在端点（正端限位），上电首帧编码器值不要求为零，直接作为正端零点基准并正常运行（不做专门回零/校准，不计校准次数）；仅在检测到撞击限位/堵转时按撞击端进行零点判断与重新校准
- **转动电机**：使用 DM 传统模式速度控制报文（`Motor_DM_Control_Method_Normal_Omega`）。电机内部减速比 19.20321（编码器位置为减速前转子侧，驱动反馈角速度为减速后输出轴角速度），输出轴再经 2.603731 减速齿轮驱动靶车转动自由度：靶车转动角速度 = 电机输出轴反馈角速度 / 2.603731；下发电机输出轴目标角速度 = 靶车目标转动角速度 × 2.603731；转子编码器位置→靶车转角总减速比约 50（19.20321×2.603731）

两电机挂载在 FDCAN1 总线上，主控制任务周期 1ms。

### 1.2 数据流

```text
CRSF 遥控器 / 速度设置接口 / 平动·转动挡位(停止/匀速/正弦波/变化/随机转动)
        ↓
target_translation_speed (m/s) / target_rotation_speed (rad/s)
        ↓ 速度斜坡规划 (Slope_First_TARGET)
slope_translation_speed / slope_rotation_speed
        ↓
平动: 位置软限位/停止带限速 → 速度 PI → 力矩指令(±0.8Nm) → set_control_torque
转动: 角速度换算 → motor_target_omega[1] → set_control_omega
        ↓ calculate_callback
DM3519 MIT 力矩报文 (平动, 0x01) / 速度模式报文 (转动, 0x202)
        ↑
DM3519 反馈报文 (0x11 / 0x12) → can_distribution → can_rx_callback()
        ↓
平动: 转子多圈角→位置/零点校准; 输出轴角速度→now_translation_speed; 力矩反馈→撞限位检测
转动: 反馈角速度→低通滤波→/2.603731→now_rotation_speed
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
| `Targt_Car_Pro_Auto_Method` | 程序自动/挡位模式，按平动/转动独立挡位（停止/匀速/正弦波/变化/随机转动）输出（可由 LCD/串口等外部接口或遥控器开关切换进入） |

### 2.2 单轴挡位模式 `targt_car_gear_e`

| 枚举值 | 含义 |
|---|---|
| `Targt_Car_Gear_Stop` | 停止挡，输出置零，上电默认 |
| `Targt_Car_Gear_Constant` | 匀速挡，输出恒定速度 `speed` |
| `Targt_Car_Gear_Sine` | 正弦波挡，由仓库 `wave_generator`（`WAVE_SINE`）生成目标速度 `speed * sin(2π f t)`；平动正弦初始相位 π，输出先从 0 向负方向变化（默认上电在正端限位，先离开限位避免起始堵转/误校准），转动保持 0 相位 |
| `Targt_Car_Gear_Varying` | 变化挡：最大幅值为 `speed`（取绝对值），在 `-A` 与 `+A` 之间按固定步进往返切换（平动步进 0.1 m/s、转动步进 0.5 rad/s），每个速度等级保持 `varying_step_time`（平动最低 4.0s、转动最低 5.0s）；仅最大幅值与变化间隔时间可配置，使用 `targt_car_set_translation_varying()` / `targt_car_set_rotation_varying()` 设置 |
| `Targt_Car_Gear_Random` | 随机转动挡（AUTO 模式转动挡位）：最大幅值为 `speed`（取绝对值），每隔 `random_interval` 在 `[-A, +A]` 内随机取新目标，输出速度按最大加速度 0.8 rad/s² 且经一阶平滑缓慢变化，无规律、无突变、无力矩冲击；使用 `targt_car_set_rotation_random(amplitude, interval)` 设置 |

每个轴使用独立挡位通道 `targt_car_gear_channel_t`：

| 字段 | 含义 |
|---|---|
| `gear` | 挡位模式 |
| `speed_limit` | 该轴速度/幅值限幅（平动 m/s、转动 rad/s），初始化时设置 |
| `speed` | 匀速挡速度 / 正弦挡幅值 / 变化挡最大幅值：平动为幅值 [0,1.8]m/s（不区分正负，自动往复）；转动带方向，rad/s |
| `frequency` | 正弦挡频率，Hz，默认 0.1，范围 0.01~1.0，同步写入 `wave_generator` |
| `wave` | 仓库波形发生器 `wave_generator_t`（`WAVE_SINE`，`amplitude = speed`，`offset = 0`） |
| `varying_step` | 变化挡固定步进，平动 0.1 m/s、转动 0.5 rad/s（初始化固定，不通过 LCD 修改） |
| `varying_min_step_time` | 变化挡最低变化间隔时间，平动 4.0s、转动 5.0s |
| `varying_step_time` / `varying_elapsed_time` | 变化挡每次变化间隔时间 s（下限见上）/ 当前间隔已保持时间 s |
| `varying_half_steps` | 变化挡单程步数 N（最大幅值 = N × `varying_step`） |
| `varying_level_index` | 当前速度等级索引 0..2N（0 = -A，2N = +A） |
| `varying_direction` | 当前变化方向（+1 向 +A，-1 向 -A） |
| `random_interval` / `random_elapsed_time` | 随机挡随机目标更新间隔 s（默认 8s，下限 5s、上限 60s）/ 当前间隔已保持时间 s |
| `random_target` | 随机挡当前随机目标速度（在 ±最大幅值内取值），rad/s |
| `random_accel` | 随机挡平滑后的速度变化率（加速度），rad/s²，上限 `TARGT_CAR_RANDOM_MAX_ACCEL_RADPS2 = 0.8` |
| `random_seed` | 随机挡 xorshift32 伪随机数状态（进入随机挡时混入系统节拍，每次序列不同） |
| `output` | 挡位目标速度输出（未经斜坡限制），平动 m/s、转动 rad/s |

> 数组下标统一使用轴索引枚举 `targt_car_axis_e`：`Targt_Car_Axis_Translation = 0`、`Targt_Car_Axis_Rotation = 1`、`Targt_Car_Axis_Num = 2`。
> 变化挡运行时自动将 `varying_step_time` 限制为不低于该轴最低间隔（平动 4s、转动 5s）；根据 `speed` 与固定 `varying_step` 计算单程步数 N，在 `-N*step` 到 `+N*step` 间逐级上升/下降并往返循环（如转动设 5 rad/s，则 -5.0/-4.5/.../+5.0/+4.5/.../-5.0，每个速度保持设定间隔时间）；幅值/计时/波形/反馈/斜坡输出为 NaN/Inf 时安全置 0。
> 随机挡（`Targt_Car_Gear_Random`，用于转动）：`speed` 为最大幅值（取绝对值，限幅 8.0 rad/s）。进入时输出从 0 开始；每隔 `random_interval`（默认 8s，下限 5s，上限 60s，`targt_car_set_rotation_random()` 设置）用 xorshift32 在 `[-A, +A]` 内重新取随机目标（连续目标过近时取反以保持无规律）；输出速度按目标跟踪（时间常数 2s）计算期望加速度，限制在 `±0.8 rad/s²`，再经时间常数 0.8s 的一阶平滑后积分得到连续输出并限幅在 `±A`；速度曲线连续、加速度平滑，并再受转动斜坡（加速 0.8 rad/s²、减速 0.4 rad/s²）限制，不会产生较大力矩冲击；NaN/Inf 安全置 0。
> 正弦挡由仓库波形发生程序 `wave_generator` 生成（`wave_generator_init` / `wave_generator_set_frequency` / `wave_generator_set_amplitude` / `wave_generator_calc`）；切入正弦挡时重新初始化 `wave_generator`（清除上次挡位遗留的平滑/相位状态，幅值从 0 平滑起振）并 `wave_generator_enable`，切到其他挡位时 `wave_generator_disable`。平动切入正弦挡时设置初始相位 π（`TARGT_CAR_TRANSLATION_SINE_START_PHASE_RAD`），输出先从 0 向负方向变化（默认上电位于正端限位），避免在正端限位直接向正方向顶限位导致堵转/误校准；转动正弦保持 0 相位。同挡位运行中调节幅值/频率时保留相位，`wave_generator` 默认按 0.3s 平滑过渡。
> 挡位只给出目标速度、不做滤波；目标速度的变化率由仓库斜坡函数 `slope_class`（`slope_translation` / `slope_rotation`）直接限制：平动按加速度上限 `0.8 m/s²` 加速、减速度上限 `0.4 m/s²` 减速/急停；转动按靶车侧角加速度上限 `0.8 rad/s²` 加速、减速度上限 `0.4 rad/s²` 减速/急停，启动/切换/反向时目标速度按斜坡逐步变化，反向先平缓降到 0 再反向加速，急停 LOCK 按 0.4 rad/s² 慢慢减速停下，避免速度突变造成力矩冲击。

### 2.3 控制总结构体 `targt_car_t`

全局唯一实例：`targt_car`（便于 Ozone 直接搜索观察）。

| 分类 | 成员 | 单位/含义 |
|---|---|---|
| 绑定对象 | `crsf` | CRSF 遥控器对象指针 |
| 观测 | `now_translation_speed` | 当前平动速度，m/s |
| 观测 | `now_rotation_speed` | 当前靶车转动角速度，rad/s（已按齿轮比 2.603731 折算） |
| 观测 | `now_translation_omega` | 平动电机反馈角速度（滤波后），rad/s |
| 观测 | `now_rotation_omega` | 靶车转动角速度（转动电机输出轴反馈滤波后除以 2.603731），rad/s |
| 观测 | `translation_alive_status` / `rotation_alive_status` | 电机在线状态，`true` 在线 |
| 观测 | `translation_error_latched` / `rotation_error_latched` | 分轴掉线锁存，仅锁定对应轴输出；该轴在线并切回 LOCK/解除后清除 |
| 观测 | `error_flag` | 立即错误标志，任一电机离线为 `true`（仅用于观测，不全局封锁另一在线轴） |
| 观测 | `error_latched` | 综合掉线锁存标志，任一轴存在掉线锁存为 `true`（各轴输出按自身锁存独立判别） |
| 观测 | `translation_raw_rotor_angle` | 平动编码器原始多圈角（减速前转子侧），rad |
| 观测 | `translation_zero_offset_rad` | 平动零点偏移，rad（相对位置 = 原始角 - 偏移） |
| 观测 | `translation_position_rotor_rad` / `translation_position_m` | 平动位置（rad 转子侧 / m）：默认上电端点为正端 0，`-STROKE_M`=负端限位；撞限位重新校准后按撞击端更新 |
| 观测 | `translation_torque_feedback_nm` / `translation_torque_cmd_nm` | 平动输出轴力矩反馈 / 应用层下发力矩指令，Nm |
| 观测 | `translation_speed_error_radps` / `translation_speed_integral` | 平动速度环输出轴角速度误差 rad/s / 积分量 rad |
| 观测 | `translation_limited_speed` | 经位置软限位/停止带修正后的平动目标速度，m/s |
| 观测 | `translation_angle_valid` / `translation_zero_calibrated` | 编码器角度有效 / 零点基准已建立（上电端点默认建立，撞限位时重新校准） |
| 观测 | `translation_zero_cal_count` | 撞限位零点校准次数（仅撞限位/堵转校准累加，上电端点不计入） |
| 观测 | `translation_position_limiting` | 平动位置软限位减速区是否生效（`true` 时限制积分为制动方向） |
| 观测 | `translation_travel_direction` | 平动自动往复当前方向：`+1` 向正端，`-1` 向负端 |
| 观测 | `translation_contact_debounce` / `translation_stall_contact_debounce_ms` / `translation_motion_confirm_ms` / `translation_motion_hold_ms` / `translation_zero_cooldown_ms` | 硬区撞限位去抖 / 任意位置堵转去抖 / 运动方向确认计时 / 运动史保持 / 重校准冷却，ms |
| 控制 | `target_translation_speed` | 当前目标平动速度，m/s |
| 控制 | `target_rotation_speed` | 当前目标转动角速度，rad/s |
| 挡位 | `translation_gear` / `rotation_gear` | 平动 / 转动独立挡位通道（模式、限幅、速度、频率、目标输出、波形发生器） |
| 控制 | `slope_translation_speed` | 斜坡输出平动速度，m/s |
| 控制 | `slope_rotation_speed` | 斜坡输出转动角速度，rad/s |
| 对象 | `slope_translation` / `slope_rotation` | 一维速度斜坡对象 |
| 对象 | `lowpass_filter[Targt_Car_Axis_Num]` | 反馈速度一阶低通滤波，下标见 `targt_car_axis_e` |
| 电机量 | `motor_target_omega[Targt_Car_Axis_Num]` | 下发目标角速度（电机输出轴），rad/s；转动轴 = 靶车目标角速度 × 2.603731 |
| 电机量 | `motor_now_omega[Targt_Car_Axis_Num]` | 未滤波反馈角速度（电机输出轴，减速后），rad/s；转动轴需再除以 2.603731 得靶车转动角速度 |
| 电机量 | `motor_mos_temperature[Targt_Car_Axis_Num]` / `motor_rotor_temperature[Targt_Car_Axis_Num]` | MOS / 线圈温度，℃ |
| 电机对象 | `translation_motor` / `rotation_motor` | `dm_motor_normal_class` 对象 |
| 状态 | `now_method` / `last_method` | 当前 / 上次控制方式 |
| 状态 | `target_method` / `target_method_valid` | 目标控制方式（LCD/串口等外部输入设置）/ 是否已被设置；遥控器离线时生效 |

### 2.4 驱动侧数据结构（`dm_motor.h`）

- `dm_motor_control_method`：`Motor_DM_Control_Method_Normal_MIT` 为传统模式 MIT 力矩控制报文（平动）；`Motor_DM_Control_Method_Normal_Omega` 为传统模式速度控制报文（转动）
- `dm_motor_control_status`：反馈中的控制状态（使能/失能/过压/过流/过温/掉线等）
- `dm_motor_rx_data_normal`：传统模式反馈裸报文（8 字节）
- `dm_motor_tx_data_mit`：MIT 控制报文（8 字节，含 angle/omega/kp/kd/torque；平动仅使用 torque，kp=kd=0）
- `dm_motor_tx_data_velocity`：速度控制报文（4 字节 `float control_omega`，转动使用）
- `dm_motor_status`：`Motor_DM_Status_Enable` / `Motor_DM_Status_Disable`（由 `alive_check()` 维护）

### 2.5 平动力矩闭环、限位与零点校准

- **速度环**：参考为位置限幅后的平动速度 `limited_speed / 0.0425`（输出轴角速度 rad/s），反馈为输出轴角速度 `now_translation_omega`；PI 参数 `Kp=0.35 Nm/(rad/s)`、`Ki=0.50 Nm/rad`，积分项力矩上限 `0.60 Nm`（抑制饱和超调），总力矩指令限幅 **±0.8 Nm**；零目标且反馈接近停止（`|ω|<0.05 rad/s`）时清零积分与力矩，避免静止顶转矩/爬行；离线或掉线锁存时力矩指令清零。
- **位置软限位**：坐标以正端限位为 `0`、负端限位为 `-1.52745m`，每端留 `0.02m` 软限位余量（软范围 `[-1.50745m, -0.02m]`）。朝限位方向运动时按规划减速度制动曲线限速（`v_allow = sqrt(2 × 0.45 × 可用距离)`，m/s），并预留 `0.01m` 停止带；限速值低于 `0.04m/s` 时直接置 `0`，限位减速区限速低于 `0.06m/s` 且速度接近 0 时切零力矩，由速度环主动制动并撤销力矩，避免低速爬行/顶力矩。目标速度反向或进入停止带时清零速度环积分；位置限速生效时只允许积分向制动方向积累，禁止积分继续向运动方向顶力矩，防止高速冲限位。不做自动回推，反向由操作指令控制。
- **默认上电端点与撞限位校准**：默认上电位置放置在端点（正端限位，坐标 0）；上电时编码器值不要求为零，首个有效反馈值直接作为正端零点基准（`translation_position_m = 0`，`translation_zero_calibrated = true`，不计入校准次数），不做专门的探动/回零流程，立即按设定速度正常运行并使用软限位与自动往复。只有检测到撞击限位/堵转时才执行零点判断与校准：正端 `offset = 当前原始角`（坐标 0），负端 `offset = 当前原始角 + 总行程`（坐标 `-STROKE_M`），每次校准 `translation_zero_cal_count` 加一，冷却 `200ms`。
- **平动自动往复**：平动速度只表示幅值，不区分正负。MANU 与 AUTO 匀速挡下，控制器使用内部 `translation_travel_direction` 在两端软限位之间自动往复：到达正端换向点（软限位内侧 `0.01m` 停止带外再留 `0.01m`，即坐标约 `-0.04m`）翻转方向为负，到达负端换向点（约 `-1.487m`）翻转方向为正；换向时复位平动速度斜坡从 0 重新建立反向速度，实现平滑折返。初始方向为负。AUTO 正弦/变化挡仍由波形本身产生正反向速度；其中平动正弦初始相位为 π（先从 0 向负方向移动），从正端上电启动时先离开限位再在行程内正弦往复，避免起始向正端顶限位。
- **撞限位/堵转检测**：两端硬限位区（`0.01m`）内反馈力矩达到 `0.2Nm` 且速度双向停滞（`|ω| ≤ 0.5rad/s`）持续 `3ms` 即校准到该端；任意位置（坐标偏差/上电不在默认端点/中途受阻/软限位近停处顶住实际限位）需推动指令幅值 ≥ `0.08m/s`、反馈力矩达到 `0.3Nm` 且速度双向停滞；运动史需连续 `10ms` 超过 `1.5rad/s` 才确认（过滤正弦过零/静止低转矩起步的微小抖动），确认同向运动史时去抖 `20ms`，无同向运动史去抖 `800ms`，按撞击/力矩方向判断端点并重设零点；零点冷却 `200ms`。

## 3. 协议 / 命令码列表

### 3.1 DM3519 控制协议（FDCAN1，标准帧）

| 用途 | CAN ID | 长度 | 数据 |
|---|---|---:|---|
| 平动电机反馈 | `0x11` | 8 字节 | 状态 + 角度 + 角速度 + 扭矩 + MOS/线圈温度 |
| 平动电机 MIT 力矩控制 | `0x01`（配置基址） | 8 字节 | MIT 报文：angle/omega/kp/kd/torque，当前 `kp=kd=0`，仅 torque 生效（±0.8Nm） |
| 转动电机反馈 | `0x12` | 8 字节 | 同上 |
| 转动电机速度控制 | `0x202`（配置基址 `0x02` + `0x200`） | 4 字节 | `float control_omega`，rad/s，电机输出轴 |
| 平动使能/清错/失能 | 控制 ID `0x01` | 8 字节 | `FF...FC` / `FF...FB` / `FF...FD` |
| 转动使能/清错/失能 | 控制 ID `0x202` | 8 字节 | `FF...FC` / `FF...FB` / `FF...FD` |

> 说明：`init()` 时平动传入 MIT 控制基址 `0x01`（MIT 不偏移），转动传入控制基址 `0x02`（速度模式驱动内部自动 `+0x200` 得到 `0x202`）。反馈 ID 与上位机 `Master_ID` 一致，控制基址与上位机 `CAN_ID` 一致，量程 PMAX/VMAX/TMAX 必须与上位机配置一致（当前 `3.1415926 / 45 / 18`）。

### 3.2 CRSF 遥控器

- 通道映射：右摇杆 Y 轴 → 平动速度；左摇杆 Y 轴 → 转动角速度；左拨动开关 → 下档锁定 / 中档手动 / 上档锁定
- 连接状态：由 `crsf_class::crsf_alive_check()` 维护 `connection_status`，`targt_car_update_mode()` 每 100ms（100 拍）调用一次 `crsf_alive_check()` 刷新连接状态
- 手动模式下遥控器离线：使用屏幕/其他外部接口设置的目标速度（挡位通道输出，默认 0），屏幕仍可直接控制
- 摇杆速度共享：遥控器在线且摇杆值变化（或重新上线）时更新共享目标速度；摇杆不动时保留屏幕/外部接口设置的目标速度（后变化者生效）
- 方式共享：遥控器重新上线或左拨动开关位置变化（边沿触发）时，按开关位置更新共享目标控制方式 `target_method`（下/上=锁定，中=手动），LCD 同步显示；开关位置不变时不会重复覆盖，LCD/其他外部接口可随时切换目标控制方式（几种方式相互独立又相互影响）

### 3.3 外部控制接口（LCD 屏幕 / 蓝牙串口等外部输入）

LCD 屏幕模块 `User/APP/lcd_show/`（ST7789 73x219，五向按键）已接入，用于显示当前控制方式并设置目标控制方式与目标速度：
- 显示 `targt_car.now_method`（当前控制方式，显示在 `State` 行并附 `RC ON`/`RC OFF` 遥控器在线标识）、`targt_car.target_method`（共享目标控制方式，显示在 `Mode` 行）、实际平动/转动速度（`Vnow`/`Wnow`，由电机反馈角速度实时计算，100ms 刷新；数值颜色按对应电机在线状态分色：蓝色=在线、红色=离线）以及当前目标控制速度（`Vset`/`Wset`，直接对应 `targt_car.target_translation_speed` / `target_rotation_speed`）；
- 遥控器在线/离线时屏幕均可正常显示与设置，遥控器手动控制和屏幕设置可同时使用；
- 通过 `targt_car_set_target_method()` 设置目标控制方式（LOCK/MANUAL/AUTO）；
- 通过 `targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` 设置平动速度幅值（0~1.8 m/s，不区分正负，每步 0.05 m/s，自动往复）与转动角速度（±8.0 rad/s，MANU 每步 0.1 rad/s、AUTO 每步 0.5 rad/s）；MANU 默认设定为平动 `Vset=0.10m/s`、转动 `Wset=+2.5rad/s`（进入 MANU 配置界面时从该默认值开始，LOCK 生效后恢复默认）；设置值直接作为靶车当前目标速度，在手动模式（MANU）下按设定幅值自动往复运行；LOCK 下 Vset/Wset 固定配置为 0 且不可选择修改（`targt_car_set_target_method(LOCK)` 同时将两轴挡位复位为停止并清零目标速度）；AUTO 由挡位配置/默认配置驱动（匀速挡按设定幅值自动往复；正弦/变化挡按各自波形运行），运行后 Vset/Wset 显示 `nan` 且不可选择修改；电机离线轴目标值保持 0、参数保持默认配置，仅该轴斜坡给定和电机输出置零；只要有一个电机在线，该在线轴即可正常配置参数并按所选模式运行；
- MANU/AUTO 流程统一：`Mode` 行左右键切换模式时立即显示所选模式的配置界面（MANU 显示 `Vset/Wset`，AUTO 显示按 `VGear/RGear` 动态生成的配置列表，LOCK 显示锁定界面），此时模式为待确定（橙色），靶车实际目标控制方式与目标速度不变；第一次按中间键仅确认模式选择并进入参数配置（MANU 光标落在 `Vset`，AUTO 光标落在 `VGear`，LOCK 无可配置参数直接生效），在模式已确认但参数未确认期间，靶车实际目标控制方式与目标速度仍维持上一次已确认的值不变；若此期间遥控器/其他接口改写了目标控制方式，则自动取消当前配置并跟随新的目标方式显示；配置期间回到 `Mode` 行仍可用左右键改选其他模式；参数选好后按一次中间键统一应用全部配置并生效（MANU 应用模式与全部手动速度，AUTO 应用全部挡位配置并启动，未修改则使用默认配置：平动匀速 0.3 m/s，转动正弦幅值 3.0 rad/s、频率 0.1 Hz；未先单独确认模式而直接调整参数后按确定时同样一次应用所选模式与全部参数）。LOCK 无可配置参数，选择 `Mode=LOCK` 按中间键后直接生效，`Vset/Wset` 固定为 0 且不可修改，两轴挡位复位为停止并清零目标速度。变化挡（VARY）仅可配置最大幅值与变化间隔时间：平动固定步进 0.1m/s、最低间隔 4s；转动固定步进 0.5rad/s、最低间隔 5s；在 ±最大幅值之间逐级往返变化；随机转动挡（RAND）仅可配置最大幅值与随机目标更新间隔：在 ±最大幅值内无规律缓慢变化（最大加速度 0.8rad/s² 且加速度一阶平滑），避免力矩冲击；
- 左/右键调整当前选中项（暂存，未确定项整行含光标箭头以橙色显示，只有按中间键确定后才清除待确定状态），中间键（PRESS）确定并生效；
- **电机离线轴约束（平动/转动分别独立判断）**：`translation_alive_status` / `rotation_alive_status`（安全守护完成首轮评估前视为离线）
  - 离线轴在靶车侧：目标速度 `target_*_speed` 保持 0，挡位通道恢复并保持默认参数配置（停止挡/零速/默认频率与变化/随机状态），所有速度/挡位/变化/随机/频率设置接口对离线轴忽略；
  - 离线轴在 LCD 上：`Vset`/`Wset` 固定显示 `0.00m/s` / `+0.0rad/s`（浅灰），AUTO 配置列表中的该轴条目（`VGear/Vamp/Vfrq/Vtime` 或 `RGear/Wamp/Wfrq/Wtime`）保持默认值并显示浅灰；离线轴条目仍可被光标选中（浅灰文字 + 黄色箭头），但左右键调整与中间键确认均被忽略，不会对离线轴应用配置；AUTO 确认时仅对在线轴应用配置，离线轴保持默认；
  - 在线轴不受影响：可正常选择、修改参数、确认并应用；例如转动电机离线时，`Wset`/`RGear/Wamp/...` 保持 0 或默认且不可修改，平动 `Vset`/`VGear/Vamp/...` 可正常修改与配置；
  - 轴在线状态变化时实时生效：运行中离线会立即清除该轴待确定状态与暂存编辑值，在线后从默认值重新配置；
- 紧急 LOCK：在非 LOCK 界面（MANU/AUTO 运行或参数配置界面）下 500ms 内连续双击中间确定键，判定为紧急情况：立即将目标控制方式设为 LOCK（两轴挡位复位为停止、逻辑目标速度清零），**不重置速度斜坡**，由控制任务按斜坡限制平滑降至 0（转动按 0.4 rad/s² 缓慢减速停下，无冲击）；屏幕目标立即切到 LOCK 界面（`Mode=LOCK`、`Vset=0.00m/s`、`Wset=+0.0rad/s` 浅灰不可选、仅 `Mode` 可选）；两次确定间隔超过 500ms 或中间夹有其他按键不触发，LOCK 界面下双击不产生额外动作；

蓝牙串口等其他外部输入不在本模块实现，同样统一通过本模块对外接口设置目标控制方式、目标速度/挡位：

- `targt_car_set_target_method()`：设置共享目标控制方式（锁定/手动/程序自动），遥控器在线/离线时均有效；设置为 AUTO 时，对在线且挡位为 Stop(未配置) 的轴自动应用默认 AUTO 配置（平动匀速 0.3 m/s，转动正弦幅值 3.0 rad/s、频率 0.1 Hz），离线轴保持默认停止挡/零速
- `targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` / `targt_car_set_speed()`：设置目标控制速度（同步配置匀速挡，直接写入目标速度）；对应轴电机离线时忽略
- `targt_car_set_translation_gear()` / `targt_car_set_rotation_gear()`：设置单轴挡位（停止/匀速/正弦波/变化/随机）；变化挡建议使用 `targt_car_set_translation_varying(amplitude, step_time)` / `targt_car_set_rotation_varying(amplitude, step_time)` 同时设置最大幅值与变化间隔时间；转动随机挡建议使用 `targt_car_set_rotation_random(amplitude, interval)` 同时设置最大幅值与随机目标更新间隔；对应轴电机离线时忽略
- `targt_car_set_*_gear_speed()` / `targt_car_set_*_gear_frequency()`：单独调整速度/幅值与正弦频率；对应轴电机离线时忽略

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
| `void targt_car_set_translation_speed(const float &__speed)` | 设置目标平动速度幅值并同步平动匀速挡（取绝对值，0~1.8，MANU/匀速挡自动往复），NaN/Inf 置 0；平动离线时忽略 | m/s，0~1.8 |
| `void targt_car_set_rotation_speed(const float &__speed)` | 设置目标转动角速度并同步转动匀速挡（直接作为当前目标速度），NaN/Inf 置 0 并限幅；转动离线时忽略 | rad/s，±8.0 |
| `void targt_car_set_speed(const float &__translation_speed, const float &__rotation_speed)` | 同时设置平动与转动目标速度（同步匀速挡） | m/s、rad/s |
| `void targt_car_set_translation_gear(gear, speed, frequency)` | 设置平动挡位（模式/速度/频率）；`gear = Targt_Car_Gear_Varying` 时 `speed` 为最大幅值（取绝对值），间隔时间沿用当前 `varying_step_time` | m/s，Hz |
| `void targt_car_set_rotation_gear(gear, speed, frequency)` | 设置转动挡位（模式/速度/频率） | rad/s，Hz |
| `void targt_car_set_translation_varying(amplitude, step_time)` | 设置平动变化挡：最大幅值（取绝对值，限幅 0~1.8m/s，固定步进 0.1m/s）与变化间隔时间（最低 4s） | m/s，s |
| `void targt_car_set_rotation_varying(amplitude, step_time)` | 设置转动变化挡：最大幅值（取绝对值，限幅 8.0rad/s，固定步进 0.5rad/s）与变化间隔时间（最低 5s） | rad/s，s |
| `void targt_car_set_rotation_random(amplitude, interval)` | 设置转动随机挡：最大幅值（取绝对值，限幅 8.0rad/s）与随机目标更新间隔（5.0~60.0s，非法值按默认 8s） | rad/s，s |
| `void targt_car_set_translation_gear_speed(const float &__speed)` | 单独修改平动挡位速度/幅值（取绝对值） | m/s，0~1.8 |
| `void targt_car_set_rotation_gear_speed(const float &__speed)` | 单独修改转动挡位速度/幅值 | rad/s，±8.0 |
| `void targt_car_set_translation_gear_frequency(const float &__frequency)` | 单独修改平动正弦挡频率 | Hz，0.01~1.0 |
| `void targt_car_set_rotation_gear_frequency(const float &__frequency)` | 单独修改转动正弦挡频率 | Hz，0.01~1.0 |
| `void targt_car_set_target_method(const targt_car_method_e &__method)` | 设置共享目标控制方式（遥控器在线/离线均有效，非法值忽略） | LOCK / MANUAL / AUTO |
| `void targt_car_clear_error_latch(void)` | 按轴解除掉线锁存：当前在线轴解除锁存，离线轴保持锁存 | — |
| `void targt_car_update_measure(void)` | 更新存活状态、反馈速度滤波、平动编码器位置/力矩/零点校准、温度观测 | — |
| `void targt_car_overall_mobile_control(void)` | 靶车整体移动控制：按控制方式选择目标速度、处理安全状态和限幅、执行斜坡规划 | — |
| `void targt_car_whole_remote_control(void)` | CRSF 遥控器手动映射 | m/s、rad/s |
| `void targt_car_whole_auto_control(void)` | 程序自动/挡位模式：平动/转动挡位独立计算（匀速/正弦波/变化） | — |
| `void targt_car_motor_calculate(void)` | 平动位置软限位→速度 PI→MIT 力矩指令；转动速度换算与速度模式下发 | rad/s、Nm |
| `extern "C" void car_runing(void *argument)` | 主控制任务（强定义覆盖 freertos.c 弱定义），1ms 周期 | — |

### 4.2 观测方式

模块无额外 getter，状态集中在全局 `targt_car` 结构体内，可在 Ozone / 调试器中直接观察 `targt_car.now_*`、`targt_car.error_latched`、`targt_car.motor_target_omega` 等字段。

### 4.3 驱动接口依赖（`dm_motor_normal_class`）

| 接口 | 本模块用途 |
|---|---|
| `init(hcan, rx_id, tx_id, method, pmax, vmax, tmax)` | 初始化平动为 MIT 模式、转动为速度模式 |
| `set_control_torque(float)` | 平动 MIT 力矩指令，Nm（应用层限幅 ±0.8Nm） |
| `set_control_omega(float)` | 转动目标输出轴角速度，rad/s |
| `set_k_p(0)` / `set_k_d(0)` / `set_control_angle(0)` / `set_control_omega(0)` | 平动 MIT 仅启用前馈力矩，kp=kd=0 |
| `calculate_callback()` | 根据反馈状态输出 MIT/速度报文、使能、清错 |
| `can_rx_callback()` | CAN 接收回调中解析反馈 |
| `alive_check()` | 由安全守护进程调用，更新在线状态 |
| `get_status()` / `get_total_angle()` / `get_now_omega()` / `get_now_torque()` / `get_now_*_temperature()` | 测量值读取（平动使用多圈角、输出轴角速度与力矩反馈） |

## 5. 初始化流程

初始化入口 `targt_car_init()`，由 `car_runing()` 任务启动时立即调用：

1. 绑定 `targt_car.crsf = &crsf`。
2. 初始化电机（传统模式速度控制）：
   - `translation_motor.init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f)`
   - `rotation_motor.init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_Normal_Omega, 3.1415926f, 30.0f, 10.0f)`
3. `targt_car_slope_init()`：上电重建斜坡对象并按平动 `0.015 m/s`、转动加速 `0.8 rad/s²` / 减速 `0.4 rad/s²`（每 1ms 步长）初始化，输出清零。
4. 初始化两个一阶低通滤波器：截止频率 50Hz，采样周期 1ms。
5. 状态量清零：`target_*`、`now_*`、温度、存活状态；`translation_error_latched = false`、`rotation_error_latched = false`、`error_flag = true`、`error_latched = false`；初始化平动/转动挡位通道（默认停止挡、正弦频率 0.1Hz、写入各轴速度限幅）。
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
- 转动电机反馈角速度（电机输出轴，减速后）→ 低通滤波（50Hz、1ms）→ 除以 `TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO`（2.603731）→ `now_rotation_omega`（靶车转动角速度，rad/s）
- 平动线速度：`now_translation_speed = now_translation_omega * 0.0761f`（m/s）
- 转动角速度：`now_rotation_speed = now_rotation_omega`（rad/s，已折算外置齿轮减速比）

控制侧换算（`targt_car_motor_calculate()`）：

- 平动：`translation_omega = slope_translation_speed / 0.0761f`（rad/s）
- 转动：`rotation_omega = slope_rotation_speed * TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO`（= 靶车目标角速度 × 2.603731，电机输出轴目标角速度 rad/s）
- 编码器位置说明：驱动 `get_now_angle()` 为减速前转子侧位置，若用于靶车转角需除以总减速比约 50（`TARGT_CAR_ROTATION_ENCODER_TOTAL_RATIO`，19.20321×2.603731）；当前应用层仅使用角速度反馈，不读取角度
- 若实车电机安装方向相反：需在 `targt_car_update_measure()` 与 `targt_car_motor_calculate()` 的对应换算处同时取反，保证反馈方向与指令方向一致

## 8. 输出限幅

| 层级 | 位置 | 限幅值 |
|---|---|---|
| 指令层（接口） | `targt_car_set_translation_speed()` | 平动幅值 0~1.8 m/s（等效匀速挡，自动往复） |
| 指令层（接口） | `targt_car_set_rotation_speed()` | 转动 ±8.0 rad/s（等效匀速挡） |
| 指令层（挡位） | `targt_car_gear_channel_update()` | 平动幅值 0~1.8 m/s（自动往复），转动 ±8.0 rad/s |
| 指令层（遥控器） | `targt_car_whole_remote_control()` | 平动幅值 0~1.8 m/s，转动 ±8.0 rad/s，死区 0.08 |
| 指令层（统一） | `targt_car_overall_mobile_control()` | 平动 0~1.8 m/s 自动往复，转动 ±8.0 rad/s |
| 换算层 | `targt_car_motor_calculate()` | 电机目标角速度 ±30.0 rad/s |
| 驱动层 | `dm_motor_normal_class::calculate_callback()` | `control_omega` 限幅到 `±omega_max`（30 rad/s） |

平动满速换算：`1.8 / 0.0761 ≈ 23.65 rad/s`，小于电机 VMAX 30 rad/s，留有余量。
转动满速换算：`8.0 × 2.603731 ≈ 20.83 rad/s`，小于电机 VMAX 30 rad/s，留有余量。

## 9. 离线检测与安全层

### 9.1 电机离线

- 检测：`safe_daemon_process` 每 `100ms` 调用 `dm_motor_normal_class::alive_check()`，其通过反馈帧计数 `flag` 与 `pre_flag` 比较判定；无新帧则 `motor_status = Motor_DM_Status_Disable`，并尝试重发使能。
- 上层动作：
  - `targt_car_update_measure()` 通过安全守护 API `safe_daemon_process_is_online()` 查询两电机在线状态，更新 `translation_alive_status` / `rotation_alive_status` / `error_flag`
  - 通过 `safe_daemon_process_is_ready()` 判断首轮评估是否完成；未就绪时 `error_flag = true` 且存活状态均为 `false`，保持目标速度为 0
  - 安全守护完成首轮评估后，按轴独立锁存：离线轴立即置位自身的 `translation_error_latched` / `rotation_error_latched`；另一在线轴不受影响，可正常配置参数并按 MANU/AUTO 等已配置模式运行；`error_latched` 为两轴锁存的按位或（观测用）
  - 离线或已锁存轴的斜坡给定置零（平滑降速，该轴电机输出为 0），逻辑目标速度 `target_*_speed` 保留屏幕/外部接口设置值；仍继续调用 `calculate_callback()` 下发零目标/使能/清错报文
- 解除锁存：
  - 有遥控器：操作手切回锁定档时，当前在线轴自动解除自身锁存（离线轴保持锁存），`targt_car_overall_mobile_control()` 同步更新 `error_latched`
  - 无遥控器：调用 `targt_car_clear_error_latch()`（按轴解除，仅对当前在线轴生效）
  - 某轴恢复在线但未解除锁存前，该轴输出保持 0；另一在线轴仍按配置继续运行

### 9.2 遥控器离线

- 本模块未将遥控器注册到安全守护进程，由 `targt_car_update_mode()` 每 100ms 调用一次 `crsf_class::crsf_alive_check()` 刷新连接状态（帧计数窗口比较）
- 手动模式下 `get_connection_status() != CRSF_STATUS_CONNECTED` 时目标速度来自屏幕/挡位设置（未设置时为 0），屏幕仍可控制
- 无遥控器时不会阻塞程序接口控制：控制方式切换逻辑允许无遥控器场景进入程序自动模式
- 外部控制（LCD 屏幕/蓝牙串口等）通过本模块接口设置目标控制方式与目标速度/挡位，与遥控器共享目标控制方式：
  - 遥控器在线时：遥控器左拨动开关位置变化或重新上线时按开关位置更新共享目标控制方式（边沿触发）；摇杆速度变化或重新上线时更新共享目标速度；开关/摇杆不动时，LCD/外部接口仍可改写目标控制方式与目标速度，屏幕也可正常显示和设置速度；
  - 遥控器离线时：调用过 `targt_car_set_target_method()` 后按目标控制方式运行；未调用过时沿用“挡位非零进入程序自动”逻辑；屏幕仍可正常控制与设置；
  - 手动模式（遥控器离线）与自动模式的屏幕速度设置均直接作为靶车目标控制速度生效：`targt_car_set_translation_speed()` / `targt_car_set_rotation_speed()` 直接写入 `target_translation_speed` / `target_rotation_speed` 并同步匀速挡；锁定模式下目标速度为 0；离线或已锁存轴斜坡给定与电机输出置零，但逻辑目标速度保留设置值；在线且未锁存轴按配置正常运行。

### 9.3 上电与模式切换安全

- 上电默认 `Targt_Car_Lock_Method`，所有目标速度为 0
- 安全守护静默期内不触发掉线锁存，但存活状态均为 `false`、`error_flag = true`，保证上电阶段所有轴目标速度为零
- 模式切换（`now_method != last_method`）时不重置斜坡输出，保留当前规划速度并由斜坡平滑过渡到新模式目标速度，避免速度阶跃造成力矩冲击
- 挡位只输出目标速度、不滤波，目标速度变化由仓库斜坡函数 `slope_class` 限制，防止启动/切换速度突变冲击
- 速度接口与挡位参数对 NaN/Inf 输入置 0/默认值并限幅
- 安全层九问对应关系：

| 问题 | 本模块落点 |
|---|---|
| 遥控器离线怎么办 | `targt_car_whole_remote_control()` 判断连接状态，非在线时使用屏幕/挡位设置的目标速度（未设置时为 0） |
| 电机离线怎么办 | `safe_daemon_process` + 分轴 `translation_error_latched` / `rotation_error_latched` 锁存 + 对该轴持续下发零指令（其他在线轴仍可运行） |
| 输出限幅在哪里 | 接口/控制/换算/驱动四层限幅，见第 8 节 |
| 锁定/安全态在哪里执行 | `Targt_Car_Lock_Method` 与分轴在线/锁存输出门控分支 |
| 上电默认状态是什么 | `Targt_Car_Lock_Method`，目标速度 0，`error_latched = false` |

## 10. 使用示例

任务已由 `freertos.c` 创建，入口为 `car_runing()`，无需手动初始化。

### 10.1 无遥控器直接控制

```cpp
// 无遥控器连接时, 调用速度接口即自动进入程序自动挡位模式(等效设置匀速挡)
targt_car_set_translation_speed(1.2f); // 平动幅值 1.2 m/s, 自动往复, 限幅 0~1.8
targt_car_set_rotation_speed(-6.0f);   // 转动 -6.0 rad/s, 自动限幅 ±8.0

// 或同时设置
targt_car_set_speed(1.2f, -6.0f);

// 停止(匀速挡速度设为0, 经斜坡平滑降到0)
targt_car_set_speed(0.0f, 0.0f);
```

### 10.2 掉线锁存后的恢复（无遥控器场景）

```cpp
targt_car_clear_error_latch(); // 按轴解除: 当前在线轴解除锁存, 离线轴保持
targt_car_set_speed(0.5f, 0.0f); // 平动在线时即按设定运行, 转动离线保持 0/默认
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
targt_car_set_translation_gear_speed(0.8f);                      // 调整平动幅值, 限幅 0~1.8 m/s
targt_car_set_translation_gear_frequency(0.2f);                  // 调整正弦频率, 范围 0.01~1.0Hz
targt_car_set_rotation_gear_speed(6.0f);                         // 转动正弦幅值, 限幅 ±8.0 rad/s
targt_car_set_rotation_gear_frequency(0.2f);

// 变化挡: 仅配置最大幅值与每次变化间隔时间
// 平动: 最大幅值 0.5 m/s, 间隔 4.0s -> -0.5/-0.4/.../+0.5/+0.4/.../-0.5, 步进固定 0.1 m/s, 间隔最低 4s
targt_car_set_translation_varying(0.5f, 4.0f);
// 转动: 最大幅值 5.0 rad/s, 间隔 5.0s -> -5.0/-4.5/.../+5.0/+4.5/.../-5.0, 步进固定 0.5 rad/s, 间隔最低 5s
targt_car_set_rotation_varying(5.0f, 5.0f);
// 转动随机挡: 最大幅值 5.0 rad/s, 随机目标每 8s 更新, 速度按最大加速度 0.8 rad/s² 缓慢无规律变化
targt_car_set_rotation_random(5.0f, 8.0f);
```

挡位只给出目标速度：正弦挡由仓库 `wave_generator` 生成正弦目标速度；变化挡按固定步进在 ±最大幅值之间往返切换；随后由 `slope_translation` / `slope_rotation` 斜坡函数限制每 1ms 的最大变化量，启动时按斜坡逐步加速到目标速度，无滤波环节。

### 10.5 LCD 屏幕操作（`User/APP/lcd_show/`）

屏幕显示内容（280x240 横屏）：

```text
State LOCK        RC OFF    顶部左右各占半屏: 左半 State + 四字母模式(LOCK/MANU/AUTO), 右半 RC ON/OFF; State 模式值按状态分色: LOCK 红/MANU 蓝/AUTO 紫/UNKN 白
Vnow              0.90m/s    当前实际平动速度幅值(无正负; 蓝色=平动电机在线, 红色=离线, 100ms 刷新)
Wnow             +3.5rad/s  当前实际转动角速度(蓝色=转动电机在线, 红色=离线, 100ms 刷新)
─────────────────────────   细分隔线
MANU:       > Mode MANU / Vset 1.20m/s / Wset -3.5rad/s   目标方式与手动目标速度(可编辑; 平动仅设幅值并自动往复); 箭头切到 MANU 即显示该配置界面, 确定模式后光标进入 Vset, 再次确定统一应用模式与全部速度
LOCK:       > Mode LOCK / Vset 0.00m/s / Wset +0.0rad/s   LOCK 无可配置参数, 箭头切到 LOCK 即显示该界面, 确定 Mode=LOCK 后直接生效; Vset/Wset 固定为 0(浅灰不可选中/修改), 两轴挡位停止并清零
AUTO 配置:  Mode AUTO / VGear CONST / Vset 0.30m/s ...   箭头切到 AUTO 即按 VGear/RGear 动态显示配置列表(上下键滚动); 确定模式后光标从 VGear 开始, 再次确定统一应用并启动
AUTO 运行:  > Mode AUTO / Vset nan / Wset nan               AUTO 运行后 Vset/Wset 显示 nan 且不可选中修改
```

> 排版约定：
> - 全屏纯黑背景，无彩色背景块/高亮条；全部文字统一使用 12x24 字号（包括 State 与 RC），行距一致（38px）。
> - 顶部 `State` / `RC` 行左右各占半屏（各 140px）：左半屏显示 `State` + 控制方式四字母缩写（`LOCK` / `MANU` / `AUTO`），右半屏固定位置显示 `RC ON`（绿）/ `RC OFF`（红），无冒号。
> - 其余行左右两列：标签左对齐（x=16），数值右对齐（右边界 x=264）；当前值在上、目标值在下，中间以一条细灰线分隔。
> - 颜色区分当前值与目标值：当前值中 `State` 的模式值按状态分色（`LOCK` 红色、`MANU` 蓝色、`AUTO` 紫色、`UNKN` 白色），`Vnow`、`Wnow` 的数值按对应电机在线状态分色（在线蓝色、离线红色，电机在线状态变化时立即重绘）；目标设定普通为白色（标签浅灰）、选中行为黄色（左侧 `>` 光标）、已调整待确定行为橙色（选中时箭头/标签/数值整体橙色，优先于选中黄色）、不可修改项为浅灰色（离线轴条目选中时浅灰文字 + 黄色光标箭头）；标签为浅灰色。
> - 采用固定宽度字段直接覆盖刷新，避免旧字符残留；顶部状态行每次重绘前先整行清空再绘制；标签按固定 8 字符宽度左对齐补空格覆盖；按键操作：上/下选择条目，左/右调整暂存值，中间键确定。

- `UP/DOWN`：在条目间切换光标；MANU 为 3 项（Mode / Vset / Wset）；箭头在 `Mode` 行用左右键切换模式时立即显示该模式的配置界面（未按确定前 `Mode` 行以橙色待确定显示，靶车目标方式与速度保持不变）；首次按确定确认模式后光标直接落在 Vset/Wset 首个参数，配置期间回到 `Mode` 行仍可用左右键改选其他模式（取消当前配置并立即切到新模式界面）；LOCK 下光标仅停留在 Mode，Vset/Wset 为固定的 0.00/+0.0 且不可选中；AUTO 配置时按当前选中的 `VGear/RGear` 模式动态生成配置项（固定包含 `Mode / VGear / RGear`）：
  - 平动：`CONST` 显示 `Vset`（速度幅值 m/s，0~1.8，步进 0.05，两位小数，无正负，自动往复）；`SINE` 显示 `Vamp`（幅值 m/s，0~1.8，步进 0.05）+ `Vfrq`（频率 0.01~0.10Hz 步进 0.01Hz、0.10~1.00Hz 步进 0.1Hz，显示两位小数）；`VARY` 显示 `Vamp`（最大幅值 m/s，0~1.8，步进 0.05）+ `Vtime`（每次变化间隔 s，4.0~60.0s，步进 1.0s）；
- MANU 设定：`Vset` 默认 `0.10m/s`，每次 ±0.05 m/s（限幅 0~1.80m/s，不区分正负，自动往复）；`Wset` 默认 `+2.5rad/s`，每次 ±0.1 rad/s（步进基于当前值，限幅 ±8.0rad/s）；
  - 转动：`CONST` 显示 `Wset`（AUTO 速度 rad/s，±8.0，步进 0.5）；`SINE` 显示 `Wamp`（幅值 rad/s）+ `Wfrq`（频率 0.01~0.10Hz 步进 0.01Hz、0.10~1.00Hz 步进 0.1Hz，显示两位小数）；`VARY` 显示 `Wamp`（最大幅值 rad/s，0~8.0，步进 0.5）+ `Wtime`（每次变化间隔 s，5.0~60.0s，步进 1.0s）；`RAND` 显示 `Wamp`（最大幅值 rad/s，0~8.0，步进 0.5）+ `Wtime`（随机目标更新间隔 s，5.0~60.0s，步进 1.0s）；
  可见 3 行并自动滚动，箭头切到 AUTO 即显示此列表，首次按确定确认模式后光标直接落在 VGear，配置期间回到 `Mode` 行仍可用左右键改选其他模式；AUTO 运行时只有 Mode 可选（左右键可立即预览并切到其他模式配置界面，Vset/Wset 为 nan 不可选）；
- 左/右键调整当前选中项的暂存值（未确定项整行含光标箭头以橙色显示，直到按中间键确定后才恢复），此过程不立即下发；AUTO 配置项中 `VGear` 在 CONST/SINE/VARY 间循环，`RGear` 在 CONST/SINE/VARY/RAND 间循环，切换挡位后下方配置项立即按新挡位类型重排；VARY/RAND 挡仅可调最大幅值（平动 0.05m/s 步进、转动 0.5rad/s 步进）与间隔时间（1.0s 步进，平动最低 4.0s、转动最低 5.0s，固定步进分别 0.1m/s、0.5rad/s）；平动/转动正弦频率范围 `0.01~1.00Hz`：`0.01~0.10Hz` 每步 `0.01Hz`，`0.10~1.00Hz` 每步 `0.1Hz`（0.10Hz 向上按 0.1Hz、向下按 0.01Hz，`1.00Hz`/`0.01Hz` 为边界不可继续越界）；离线轴对应条目仍可被光标选中（浅灰显示），但左右键调整与中间键确认被忽略；
- AUTO 配置确认后进入运行画面，光标固定在 `Mode`；MANU 参数配置或普通界面确认完 `Vset/Wset` 参数后，选择指针自动回到 `Mode` 项；
- `PRESS`（中间键）：`Mode` 行第一次按确定仅确认模式选择并进入参数配置（LOCK 无可配置参数直接生效并清零两轴目标速度/挡位；MANU/AUTO 不立即切换/启动，期间实际目标方式与目标速度维持上一次已确认值；光标分别进入首个参数 `Vset`/`VGear`）；在 MANU 参数配置中再次按一次确定统一应用所选模式与当前全部手动速度，在 AUTO 参数配置中再次按一次确定统一应用当前全部配置参数并启动 AUTO（未改则默认：平动匀速 0.3 m/s，转动正弦幅值 3.0 rad/s、频率 0.1 Hz），随后切换到 Vset/Wset=nan 的运行画面；参数配置中回到 `Mode` 行再按确定同样应用全部参数；未先单独确认模式而直接在参数行调整并按确定时，同样一次应用所选模式与全部参数；普通阶段在 MANU 的 Vset/Wset 上按确定同样一次应用全部手动速度；
- 上半区（当前值，统一 24 号字）：顶部一行左右各占半屏——左半显示 `State` + 当前控制方式四字母缩写（`LOCK` / `MANU` / `AUTO`，按状态分色：LOCK 红、MANU 蓝、AUTO 紫、UNKN 白），右半显示 `RC ON`（绿色）/ `RC OFF`（红色），无冒号、与 State 同字号；`Vnow` / `Wnow` 行显示实际平动速度与转动角速度（100ms 刷新；数值颜色按对应电机在线状态分色：在线蓝色、离线红色），与下方 `Vset`/`Wset` 命名格式保持一致；
- 下半区（目标值，同一 24 号字）：`Mode` 显示目标控制方式（同样使用四字母 `LOCK` / `MANU` / `AUTO`），MANU 下 `Vset` / `Wset` 显示目标速度（可编辑；平动 Vset 仅显示幅值无正负，自动往复），LOCK 下 `Vset` / `Wset` 固定显示 `0.00m/s` / `+0.0rad/s`（浅灰，不可选中修改）；普通为白色、选中为黄色（左侧 `>` 光标）、待确定为橙色（整行含箭头，优先于选中黄色）；AUTO 运行时 `Vset`/`Wset` 显示 `nan`（浅灰，不可修改）；
- 目标控制方式默认跟随当前控制方式显示，确定后 `target_method_valid = true`；MANU 速度设置等价于设置平动/转动匀速挡，LOCK 将两轴挡位复位为停止且 Vset/Wset 固定为 0；AUTO 运行由挡位配置驱动（VARY 变化挡在 ±最大幅值间按固定步进和设定间隔往返切换：平动步进 0.1m/s、最低间隔 4s，转动步进 0.5rad/s、最低间隔 5s）；
- 屏幕上下文以实际目标控制方式 `target_method_valid ? target_method : now_method` 为准：设定 LOCK/MANU/AUTO 或紧急 LOCK 后无需等待 1ms 控制任务刷新 `now_method`，屏幕立即切到对应界面（从 AUTO 退出时不会闪现 `nan`）；箭头在 `Mode` 行用左右键切换模式时以选中模式决定界面（MANU 显示 Vset/Wset，AUTO 显示配置列表，LOCK 显示锁定界面），循环回当前已生效模式时退出预览；LOCK 界面强制光标固定在 `Mode`，`Vset/Wset` 不响应左右键与确定键；
- 遥控器在线与离线时屏幕设置均立即生效；遥控器左拨动开关位置变化时会把共享目标控制方式更新为开关对应方式，并刷新屏幕 `State`/`Mode` 显示。

## 11. 关键参数与来源

| 参数 | 数值 | 单位 | 来源 | 状态 |
|---|---:|---|---|---|
| 控制周期 | 1 | ms | `car_runing()` `osDelay(1)` | 已实现 |
| 平动速度幅值上限 | 1.8 | m/s | 需求给定（0~1.8，不区分正负，自动往复） | 已实现 |
| 转动角速度上限 | 8.0 | rad/s | 需求给定 | 已实现 |
| AUTO 默认平动速度 | 0.3 | m/s | 默认匀速挡（LCD 默认 Vset 0.30m/s，自动往复） | 已实现 |
| AUTO 默认转动速度(正弦幅值) | 3.0 | rad/s | 默认正弦挡幅值（LCD 默认 Wamp +3.0rad/s） | 已实现 |
| LCD 平动速度调节步进 | 0.05 | m/s | MANU Vset 与 AUTO Vset/Vamp 左右键步进 | 已实现 |
| LCD 转动速度调节步进 | MANU 0.1 / AUTO 0.5 | rad/s | MANU Wset 与 AUTO Wset/Wamp 左右键步进 | 已实现 |
| MANU 默认平动速度 | 0.10 | m/s | 进入 MANU 默认 Vset（LOCK 后恢复，幅值自动往复） | 已实现 |
| MANU 默认转动速度 | 2.5 | rad/s | 进入 MANU 默认 Wset（LOCK 后恢复） | 已实现 |
| 平动同步轮半径 | 0.0425 | m | 同步轮直径 85mm | 已应用（速度/位移换算） |
| 平动电机内部减速比 | 19.20321 | — | 编码器为减速前转子侧多圈角，角速度为减速后输出轴速度 | 已应用（位移换算） |
| 平动限位总行程 | 690.16353 | rad(转子) | 实测左右极限 | 已应用（≈1.52745m） |
| 平动力矩指令限幅 | 0.8 | Nm | 需求给定（降低撞限位冲击） | 已实现 |
| 平动速度环 PI | Kp 0.35 / Ki 0.50 | Nm/(rad/s) / Nm/rad | 积分项力矩上限 0.60Nm；0.8Nm 限幅下优化跟踪 | 已调参 |
| 平动自动往复换向点 | 距两端约 0.04 | m | 由正/负端软限位、停止带和额外余量组成 | 已实现 |
| 平动位置软限位余量 / 硬限位区 | 0.02 / 0.01 | m | 每端；规划减速度 0.45m/s² 平方根限速，停止带 0.01m，限速低于 0.04m/s 置 0；限速时禁止积分向运动方向积累 | 已实现 |
| 平动撞限位检测 | 0.2 Nm / 3ms（硬区）；0.3 Nm / 20~800ms（任意位置） | Nm / ms | 推动幅值 ≥0.08m/s；运动史需连续 10ms 超 1.5rad/s 确认；仅撞击限位时校准零点 | 已实现 |
| 平动上电端点基准 | 正端限位 | — | 默认上电位置在端点，首帧编码器直接建立正端零点，不做专门校准 | 已实现 |
| 转动电机内部减速比 | 19.20321 | — | DM 电机编码器位置为减速前转子侧，角速度为减速后输出轴速度 | 已应用（仅位置理解，角度未使用） |
| 转动外置齿轮减速比 | 2.603731 | — | 电机输出轴→靶车转动自由度（`TARGT_CAR_ROTATION_OUTPUT_GEAR_RATIO`） | 已应用（反馈角速度除法、指令角速度乘法） |
| 转动转子编码器→靶车总减速比 | ≈50 | — | 19.20321×2.603731（`TARGT_CAR_ROTATION_ENCODER_TOTAL_RATIO`） | 角度换算预留 |
| 平动电机 CAN 总线 / 反馈 ID / 控制基址 | FDCAN1 / `0x11` / `0x01` | — | 按当前接线与 DM 上位机配置 | 待实车确认 |
| 转动电机 CAN 总线 / 反馈 ID / 控制基址 | FDCAN1 / `0x12` / `0x02` | — | 按当前接线与 DM 上位机配置 | 待实车确认 |
| DM3519 PMAX | 3.1415926 | rad | DM 上位机配置量程 | 需与上位机一致 |
| DM3519 VMAX | 45.0 | rad/s | 与 DM 上位机配置一致 | 需与上位机一致 |
| DM3519 TMAX | 18.0 | Nm | 与 DM 上位机配置一致（应用层平动指令限幅 0.8Nm） | 需与上位机一致 |
| 平动斜坡加减速度 | 加速 0.8 / 减速 0.4 | m/s² | 平动速度斜坡，避免冲击 | 已实现 |
| 转动斜坡加减速度 | 加速 0.8 / 减速 0.4 | rad/s² | 靶车侧；反向往返/急停平缓降速，无冲击 | 已实现 |
| 正弦挡默认频率 | 0.1 | Hz | 正弦挡默认值（LCD AUTO 默认 0.10Hz） | 可接口修改 |
| 正弦挡频率范围 | 0.01 ~ 1.0 | Hz | 参数保护限幅（AUTO 调节：0.01~0.10Hz 步进0.01，0.10~1.00Hz 步进0.1） | 已实现 |
| 反馈低通截止频率 | 50 | Hz | 参考 chassis，仅观测量平滑，不进入反馈环 | 已实现 |
| 遥控器死区 | 0.08 | 物理速度量 | 参考 chassis | 待实车调整 |
| 电机离线检测周期 | 100 | ms | `SAFE_DAEMON_PROCESS_PERIOD_MOTOR_MS` | 已实现 |
| 安全守护启动静默期 | 1000 | ms | `SAFE_DAEMON_PROCESS_STARTUP_DELAY_MS` | 已实现 |

## 12. 常见错误与排查

1. **电机不转**
   - 确认两台电机均接在 FDCAN1，CAN 终端电阻/接线正常；
   - 确认 DM 上位机 `Master_ID` 与反馈 ID（`0x11` / `0x12`）一致，`CAN_ID` 与控制基址（`0x01` / `0x02`）一致；
   - 确认上位机 VMAX 与代码中 `45 rad/s` 一致，否则反馈角速度换算错误、限幅也会偏差；
   - 确认安全守护已完成首轮检测（约上电 1.1s 后），对应电机 `translation_alive_status` / `rotation_alive_status` 为 `true`（`error_flag == false` 表示两轴均在线）。

2. **调用速度接口无反应**
   - 无遥控器时可直接控制；
   - 遥控器在线时，若左拨动开关位置发生变化，会按开关位置更新目标控制方式（可能覆盖刚设置的模式），重新在 LCD/接口设置目标控制方式即可；
   - 确认目标控制方式为 `Targt_Car_Pro_Auto_Method`（屏幕 `Mode` 行确定为 `AUTO`）且速度非零；
   - 检查对应轴的 `translation_error_latched` / `rotation_error_latched` 是否为 `true`（单轴离线不影响另一在线轴运行）；
   - 检查 `targt_car.now_method` 是否为目标控制方式（LCD 屏幕 `Now` 行可直接查看）。

3. **方向相反**
   - 在 `targt_car_update_measure()` 与 `targt_car_motor_calculate()` 对应换算处同时取反（只改一处会导致反馈与指令方向不一致）。

4. **掉线后恢复不动作**
   - 掉线轴已锁存：有遥控器时先切回锁定档，待该轴在线后自动解除该轴锁存，再切回目标模式；另一在线轴无需等待；
   - 无遥控器时在该轴在线后调用 `targt_car_clear_error_latch()`（按轴解除，仅清除在线轴锁存）。

5. **上电即锁存掉线**
   - 检查电机供电与 CAN 接线，确认安全守护首轮检测时电机已正常反馈；
   - 确认安全守护注册表未超容量（`SAFE_DAEMON_PROCESS_MAX`），注册失败可用 `safe_daemon_process_get_reject_count()` 观察。

6. **观测建议（Ozone）**
   - `targt_car.now_translation_speed` / `targt_car.now_rotation_speed`：实际速度观测
   - `targt_car.target_translation_speed` / `targt_car.target_rotation_speed`：控制目标
   - `targt_car.slope_translation_speed` / `targt_car.slope_rotation_speed`：斜坡输出
   - `targt_car.motor_target_omega[0..1]`：最终下发目标角速度
   - `targt_car.translation_torque_cmd_nm` / `translation_torque_feedback_nm`：平动力矩指令/反馈
   - `targt_car.translation_position_m` / `translation_zero_calibrated` / `translation_zero_cal_count`：平动位置、零点状态与撞限位校准次数
   - `targt_car.translation_travel_direction`：平动自动往复当前方向（+1 向正端，-1 向负端）
   - `targt_car.translation_speed_integral` / `translation_limited_speed` / `translation_speed_error_radps`：平动速度环积分、位置限幅后目标速度与误差
   - `targt_car.translation_error_latched` / `targt_car.rotation_error_latched`（及综合 `targt_car.error_latched`、立即 `targt_car.error_flag`）：分轴故障与锁存状态
   - `targt_car.now_method` / `targt_car.last_method`：当前控制方式与切换记录
   - `targt_car.translation_gear` / `targt_car.rotation_gear`：各轴挡位配置、目标速度 `output` 及内部波形发生器 `wave`