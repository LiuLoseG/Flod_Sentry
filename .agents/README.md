# 大yaw关节辨识（离线）

本目录存放底盘恒速扫掠数据的离线辨识**结果与中间文件**（分析脚本已按要求删除，见第 2 节）。

## 0. 数据组

| 组 | 文件 | 扫掠方式 | 稳态点 | 输出目录 |
| --- | --- | --- | --- | --- |
| 1 | `emberprobe-live-20261209-012546.csv` | 0→+5→0→−5→0，1 rad/s 步进，20 s/档 | 10 | [`big_yaw_ident/`](./big_yaw_ident) |
| 2 | `emberprobe-live-20261209-014309.csv` | −5→+5，0.5 rad/s 步进，15 s/档 | 19 | [`big_yaw_ident_v2/`](./big_yaw_ident_v2) |
| — | 两组交叉校核 | — | 29 | [`big_yaw_compare/`](./big_yaw_compare) |
| — | **两组统计融合（最终）** | — | 29 | [`big_yaw_estimate/`](./big_yaw_estimate) |
| 3 | `emberprobe-live-20261209-141743.csv` | 实车小陀螺扫掠 + **前馈已启用**，0.5 rad/s 步进 | — | [`big_yaw_ff_field/`](./big_yaw_ff_field) |
| 4 | `emberprobe-live-20261209-145015.csv` | **前馈只观测、不叠加**（打分用） | — | [`big_yaw_ff_observe/`](./big_yaw_ff_observe) |
| 5 | `emberprobe-live-20261209-150246.csv` | 前馈参数修正后、仍只观测 | — | [`big_yaw_ff_observe_v2/`](./big_yaw_ff_observe_v2) |

## 1. 文件说明

| 文件 | 说明 |
| --- | --- |
| [`big_yaw_estimate/report.md`](./big_yaw_estimate/report.md) | **最终结论**：最可能参数与不确定度 |
| [`big_yaw_estimate/big_yaw_ff_params_final.h`](./big_yaw_estimate/big_yaw_ff_params_final.h) | **最终推荐上线参数**（1.0× 与 0.8×） |
| [`big_yaw_compare/report.md`](./big_yaw_compare/report.md) | 两组对比（未加权，作为参考） |
| `big_yaw_ident*/report.md` | 单组辨识报告 |
| `big_yaw_ident*/big_yaw_ff_params.h` | 单组参数表 |
| `big_yaw_ident*/fit_results.json` | 全部数值结果 |
| `big_yaw_ident*/segment_summary.csv` | 每档统计（中间文件） |
| `big_yaw_ident*/steady_points.csv` | 参与拟合的工作点（中间文件） |
| `big_yaw_ident*/steady_windows.csv` | 稳态窗口抽样（中间文件） |
| `big_yaw_ident*/fig_*.png` | 力矩–速度曲线、全程时序、残差 |
| `big_yaw_compare/fig_compare.png` | 两组数据 + 各自拟合 + 联合拟合叠加 |
| `big_yaw_compare/fig_model_diff.png` | 两组模型的力矩差曲线 |
| `big_yaw_compare/comparison_points.csv` | 逐转速对比（中间文件） |

## 2. 复现说明

分析脚本（辨识 / 交叉校核 / 统计融合 / 前馈打分）已按要求删除，本目录只保留**结果产物**：
各组的 `report.md`、参数表 `.h`、`*.json`、中间 CSV 与图片。下面的数值结论都可以从这些
产物（`fit_results.json`、`fit_summary.json`、`segment_table.csv`、`plateau_table.csv` 等）直接核对。

## 3. 结论摘要（两组统计融合，最终推荐）

统计方法：每个稳态点用**自相关修正后的标准误**（SEM 6.7 / 8.0 mN·m）加权；
模型比较显示"两组共享同一组参数"的 BIC 最优（加组偏置/分组斜率的 Δχ² ≤ 0.07，p > 0.79）。

| 参数 | 估计 ± 1σ | 95% bootstrap CI | 建议 0.8× |
| --- | --- | --- | --- |
| B（粘滞阻尼） | **0.02106 ± 0.00119** N·m·s/rad | [0.0186, 0.0233] | 0.01685 |
| Fc（库仑摩擦） | **0.3233 ± 0.0039** N·m | [0.3154, 0.3315] | 0.25866 |
| b（偏置） | **−0.00431 ± 0.00142** N·m | [−0.0064, −0.0021] | −0.00345 |
| eps | 0.100 rad/s（不可辨识） | — | 0.100 |
| J | 不可辨识 | — | 0 |
| **τ @ 5 rad/s** | **0.4243 ± 0.0031 N·m** | [0.4194, 0.4280] | — |

corr(B, Fc) = **−0.930**：B 与 Fc 强负相关，单独引用任一个都没意义；
前馈真正用到的是 `τ(q̇)` 曲线，它在全体工作点上的置信度很高（±0.003 N·m）。

## 4. 关键发现

1. **运动学符号两次一致**：`q_dot ≈ 0.9963/0.9964 × omega_c`（R²>0.9995），
   电机正方向与底盘一致 → `q_dot_ref = omega_c - psi_dot_ref`。
2. **B 与 Fc 强共线（corr = −0.93）**：两组单独 WLS 得 B=0.0248 / 0.0188、Fc=0.3095 / 0.3310，
   差异正好沿退化方向；两组的 τ@5 只差 0.010 N·m，共享拟合的 τ@5 = 0.4243 ± 0.0031 N·m。
   **不要单独引用 B 或 Fc**。
3. **模型选择支持共享参数**：加组偏置 / 分组斜率后 Δχ² ≤ 0.07（p > 0.79），BIC 反而变差。
4. **静摩擦一致**：0.290 / 0.280 N·m（两次都在卡死档测得），与动态库仑同量级。
5. **eps 不可辨识**：自由拟合 eps 的标准差达 1e5，最低实测转速 0.42 rad/s 仍远大于 eps 的影响区。
6. **惯量**：两组 R² 分别 −0.01 / +0.22，只能说明 J 在 0.005~0.01 kg·m² 量级；航向保持不需要。

## 5. 上线前还要做的

1. 固件侧已经落地（见第 6 节），先按 0.8×（`big_yaw_ff_scale = 0.8`）刷车验证。
2. 每档复测 ±3 / ±5 rad/s 的稳态航向误差，并与仿真预测（0.67°）对照。
3. 用同一工况重采一次，对比补前馈前后的稳态误差与 ~0.5 Hz 摆动幅度。

## 6. 固件侧已落地的实现

| 位置 | 内容 |
| --- | --- |
| `gimbal.cpp` | `big_yaw_ff` 参数表（离线值）、`big_yaw_ff_scale` |
| `gimbal.cpp` | `gimbal_big_yaw_ff_calculate(psi_dot_ref)`：`q_dot_ref = omega_c - psi_dot_ref` → 模型求值 → scale/gain；折叠态传 `target_val.big_yaw_fold_omega`，展开态传 `target_val.big_yaw_omega` |
| `gimbal.cpp` | `gimbal_big_yaw_ff_clear_output()`：切模式 / 展开折叠 / Zero_Force 时清零结构体 |
| `gimbal.cpp` | **展开态 + 折叠态（手动 / 自动）**力矩层都叠加前馈 + 2.8 N·m 总限幅 + 动作期 1.2 N·m |
| `gimbal.cpp` | 前馈增益 50 ms 渐变；模式切换 / 展开折叠清零；Zero_Force 恒 0 且 `big_yaw_ff_out` 一并清零（`gimbal_big_yaw_ff_clear_output()`） |
| `gimbal.cpp` | `chassis_angular_filter` 5 Hz → 30 Hz，滤波结果在 `gimbal.ffd_fil_val.chassis_angular` |
| `gimbal.cpp` | 在线 RLS：`gimbal_big_yaw_identification_update()`，初值 = 离线辨识值；`Manual` 与 `Auto` 两种折叠态都会辨识，模式/折叠切换时 `segment_id` 自增以丢弃跨段窗口 |
| `can_board_communication` | 新增接收时间戳与 `is_chassis_data_fresh()` |
| `robot_def.h` | `BIG_YAW_TORQUE_LIMIT / BIG_YAW_FF_TORQUE_LIMIT / BIG_YAW_CHASSIS_VW_TIMEOUT_MS / BIG_YAW_FF_RAMP_MS` |

大yaw 上有独立的板载 IMU（`imu_frame`），测的就是大yaw 这一级的转速，与小yaw 的 `hi12` 无关，
所以**折叠态、展开态都用同一个公式** `q_dot_ref = omega_c - psi_dot_ref`，只是 `psi_dot_ref` 取各自速度环的目标。
**但展开态的机械负载与折叠态不同，同一套 B/Fc 未必最优，需上车观察；必要时给展开态单独调 scale 或另做一次辨识。**

### Ozone 观察变量

```
big_yaw_ff_scale                    // 前馈比例, 0.3 → 0.5 → 0.75 → 0.8
gimbal.big_yaw_ff_out.total_nm      // 前馈力矩
gimbal.big_yaw_ff_gain              // 渐变增益(0~1)
gimbal.ffd_fil_val.chassis_angular  // 滤波后的底盘角速度 ω_c
gimbal.big_yaw_motor.get_now_omega()// 大yaw 关节实测角速度(展开态前馈的输入)
gimbal.chassis_omega_fresh          // 底盘数据新鲜标志
gimbal.ident_big_yaw_output.model   // RLS: J / B / Fc
gimbal.ident_big_yaw_output.rls.accepted_updates   // 累计接受的窗口数(长期为 0 = 没有激励)
gimbal.ident_big_yaw_output.relative_uncertainty[0..2]
gimbal.ident_big_yaw_output.rls.innovation_rms
gimbal.ident_big_yaw_output.flags / ready / window_updated
```

## 7. 仿真结论（主机仿真代码已按要求删除，仅保留结论备查）

仿真当时复用固件的 PID / 前馈 / 滤波器 / **在线辨识 + RLS** 源码，只有对象与传感器是主机建模
（速度量化 1/1024 rad/s、IMU 噪声 0.02 rad/s、力矩噪声 0.002 N·m、CAN 500 Hz 采样保持 + 1 ms 延迟、
静摩擦 0.29 N·m 门槛）。要点：

| 项目 | 结果 |
| --- | --- |
| 无前馈 | 3.38° |
| **ff_scale = 0.8（固件默认）** | **0.66°** |
| ff_scale = 1.0 | 0.02° |
| 符号写反 | 6.22°（负向验证） |
| CAN 掉线 | 3.42°（自动退回纯 PID） |
| 对象 ±30% 失配 | 0.33° / 1.66° |
| 滤波 10~120 Hz / 渐变 10~200 ms | 稳态无差异 |
| 在线 RLS 300 s 后 | B=0.02101（真值 0.02106）、Fc=0.32339（真值 0.32333） |
| 在线 RLS 对象 +30% | B=0.02763（真值 0.02737）、Fc=0.41994（真值 0.42032） |

**回环测试发现并修复的问题**：RLS 模型无常数项，机构的 −0.0043 N·m 偏置会被吸收进 B，
使 B 低估 15%；固件已改为先扣除 `big_yaw_ff_const_nm` 再送入辨识。

据此做的固件调整：`big_yaw_ff_scale` 默认 0.8；关闭 RLS 的 `max_relative_uncertainty`
门槛（该指标不可用）；RLS 力矩输入扣除常值偏置。

### 自动模式（`Gimbal_Method_Auto`）能不能学出参数

当时用"角度环跟踪正弦"模拟自瞄来回摆（底盘静止），结论：

| 工况 | B | Fc | 接受窗数/总窗数 |
| --- | --- | --- | --- |
| 真值 | 0.02106 | 0.32333 | — |
| 静止 / 恒速 | 不动（保持初值） | 不动 | **0 / 3000** |
| 20°@1 Hz 摆 60 s | 0.01946（−7.6%） | 0.32545 | 1148 / 3000 |
| 20°@1 Hz 摆 **180 s** | **0.02104（−0.1%）** | **0.32309** | 3548 / 9000 |

**关键结论**：`rls_last` 的激励判据要求最近 `excitation_window` 个窗口的 Gram 矩阵满秩；
静止或恒速时加速度列恒为 0、秩亏，会一直 `LOW_EXCITATION`，**一个窗口都不接受**。
所以在线辨识只有在"真的在动"时才学得到东西（实车第 4/5 组数据也复现了这个现象）：


- 小陀螺扫掠里只有换档瞬态有激励 → 315 s 才接受约 192 个窗口；
- Auto 模式来回摆 → 2 s 就吃到第一个窗口，60 s 接受 1148 个，但要收敛到 1% 以内需持续摆动 2~3 分钟；
- J 放开/固定对 B 几乎无影响（0.01946 / 0.01940），不必为这条通路强行锁 J，但 J 本身不可采信；
- 折叠态与展开态负载不同，`B/Fc` 不能跨构型混用（目前两侧都填同一个 `configuration_id`）。

## 8. 实车前馈效果（第 3 组数据）

对 `emberprobe-live-20261209-141743.csv`（小陀螺扫掠，**前馈已启用**）的分析：

| 项目 | 结果 |
| --- | --- |
| 前馈是否叠加到电机 | 是：叠加量 = 0.73×`ff_out` − 0.006 N·m（≈ `scale=0.8` + `const`），符号正确 |
| 日志里实际生效的前馈表 | b=0.0210、fc=0.146、eps≈0.15（R²=0.9999） |
| 现场摩擦负载（独立复测） | b=0.016、**fc=0.344**、c=−0.013（R²=0.97）→ 与离线 0.323 一致 |
| 车上在线 RLS 同段收敛值 | B=0.034、**Fc=0.291**（与前馈表 0.146 不符，与离线同量级） |
| 前馈覆盖率 | **44%**（\|ω_c\| ≥ 3 rad/s） |
| 稳态航向误差 | 前馈开启 **1.72°**；无前馈解析 **3.19°**（仿真 3.38°） |
| 换成源码表（0.03076/0.30511，0.8×） | 覆盖率 **83%**，预期 **0.57°** |

**结论**：前馈机制本身没问题，符号与缩放都对；这组日志欠补偿是因为刷进车的 `fc` 只有 0.146，
不到真实库仑摩擦（0.323~0.344）的一半。日志里还有多段 ψ̇ 顶到 ±2.9 rad/s、误差 ±23° 的大幅甩动，
那是目标跳变引起的，前馈不负责。

细节见 [`big_yaw_ff_field/report.md`](./big_yaw_ff_field/report.md)。

## 9. 前馈正确性打分（第 4 组数据：只观测、不叠加）

前馈只算不叠加时 `control_torque` 就是纯 PID 出力＝真实摩擦负载，
可以直接给前馈打分。

| 项目 | 结果 |
| --- | --- |
| 前馈确实没进指令 | `\|tau + speed.out\|` 中位 **0.026 N·m**（≈0），而带上 ff 则为 0.405 |
| 稳态负载 vs 前馈 | 负载 −0.415 N·m，前馈 −0.401 N·m，**覆盖率 95%**，残差 −0.019 N·m |
| 未叠加时的航向误差 | **−3.20°**（仿真 baseline 3.38°）|
| 叠加预测（日志表 + scale） | 0.8 → 78%（0.69°）；0.9 → 88%；**1.0 → 98%（0.07°）** |
| 叠加预测（源码表 + scale） | **0.8 → 88%（0.38°）**；0.9 → 99%；1.0 → 110%（过补） |
| 低速/堵转区 | 关节堵转时前馈 0.322 vs 实际 0.198 N·m（**1.6×**）→ `eps` 0.1 偏尖锐，建议 0.3~0.5 |

> 已修：`Zero_Force` 分支不调用前馈计算，`big_yaw_ff_out` 会一直挂着上一次的值（Ozone 观看到陈旧数据）。
> 现在 `gimbal_big_yaw_ff_clear_output()` 在零力矩模式、模式切换、展开/折叠切换时都会清零。

**结论**：前馈结构、符号、量级都正确，可放心叠加；瓶颈在 `scale` 与低速 `eps`。
细节见 [`big_yaw_ff_observe/report.md`](./big_yaw_ff_observe/report.md)。

### 修正后的参数复核（第 5 组）

前馈表改成 `b=0.040 / fc=0.257`（仍然只观测）后：

| 项目 | 第 4 组 (0.020/0.307) | 第 5 组 (0.040/0.257) |
| --- | --- | --- |
| 高速覆盖率 (≈5 rad/s) | 95% | **112%（过补）** |
| 1.0× 叠加后稳态误差 | −0.14° | **+0.37°（反号）** |
| 堵转/低速过补倍数 | 1.6× | **1.1×（已修好）** |

→ 本次修正**修好了低速、但高速补过头**：`b` 抬 2 倍、`fc` 降 17%，等于把曲线斜率拉陡。
覆盖率–转速曲线显示，只有 `b≈0.021 / fc≈0.323` 这一组能在 1~5 rad/s 全程守在 95~102%；
低速"一脚踹"应该靠 **`eps` 0.4~0.5** 解决，而不是靠降 `fc`。
细节见 [`big_yaw_ff_observe_v2/report.md`](./big_yaw_ff_observe_v2/report.md)。


