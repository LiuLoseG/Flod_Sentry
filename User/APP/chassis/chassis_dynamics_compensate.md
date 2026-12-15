# 底盘动力学补偿参数

CAN1 电机动力学系数


CAN2 电机动力学系数

轮向电机的摩擦前馈参数（输出轴坐标，`now_omega` / `now_torque` 同域）。

- 模型：`tau = j*acc + b*rate + fc*tanh(rate/eps)`
- 底盘控制使用轮速目标作为 `rate`，取 `j=0` 仅补偿 `b*rate + fc*tanh(rate/eps)`，并叠加到轮向电机目标转矩。
- 来源：`Ozone_DataSampling_261214.csv`，最新一轮 155 s 地面行驶测试（17~20 个稳态平台段，|acc|<2 rad/s²、持续 >0.5 s，等权拟合），轮子落地滚动
- 参数代表地面滚动时的速度相关总阻力（传动链摩擦 + 地面滚阻/载荷）；20 rad/s 处为 0.464 / 0.589 / 0.457 / 0.327 N·m，相对架空自由轮增加约 +0.17 / +0.08 / +0.03 / -0.01 N·m
- 校核：上一轮地面参数表在本轮存在系统性偏差（准稳态均值偏差 wheel0 -50、wheel1 -13、wheel2 +13、wheel3 +27 mNm），本轮已重新优化，平台拟合 RMS 降至 27.8 / 33.0 / 25.7 / 21.2 mNm
- 完整分析见 [ground_test.md](../Drive/sys_identificate/wheel_friction_identification/ground_test.md)，架空基础辨识见 [README.md](../Drive/sys_identificate/wheel_friction_identification/README.md)
- 注意：该表针对地面接触；轮子架空复测时会比架空摩擦高 0.02~0.13 N·m，若需兼顾架空/地面工况建议分模式切换参数

| 电机 | CAN2 ID | j [kg·m²] | b [N·m·s/rad] | fc [N·m] | eps [rad/s] | 备注 |
| ---- | ------- | --------- | ------------- | -------- | ----------- | ---- |
| wheel0 左前 | 0x201 | 0.0 | 0.014664 | 0.1710 | 4.4894 | 地面 20 rad/s 摩擦 0.464 N·m |
| wheel1 左后 | 0x202 | 0.0 | 0.013996 | 0.3101 | 5.9893 | 四轮中最高（20 rad/s 0.589 N·m），机械异常未消除，待拆检/对调测试 |
| wheel2 右后 | 0x203 | 0.0 | 0.011047 | 0.2368 | 5.4180 | |
| wheel3 右前 | 0x204 | 0.0 | 0.008895 | 0.1492 | 3.1714 | |

```c
static const feedforward_param_t wheel_friction_ff[4] = {
    {0.0f, 0.014663880f, 0.171022771f, 4.489442f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel0 左前 0x201
    {0.0f, 0.013996371f, 0.310089462f, 5.989345f, 0.0f, 0.0f, 0.980f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel1 左后 0x202
    {0.0f, 0.011047233f, 0.236847658f, 5.417985f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel2 右后 0x203
    {0.0f, 0.008895044f, 0.149238943f, 3.171405f, 0.0f, 0.0f, 0.80f, FEEDFORWARD_DEFAULT_EPS_MIN_RAD_S}, // wheel3 右前 0x204
};
```

`dynamic_max` 保持 0.80/0.98/0.80/0.80：本轮模型在 40 rad/s 处最大摩擦 0.758/0.870/0.679/0.505 N·m（余量 5%~37%）；实际测试最大 33 rad/s 处最大 0.772 N·m（wheel1，余量 21%），工作区（≤20 rad/s）最大 0.589 N·m（余量 >40%），避免在高速段把摩擦项一起削掉。

注意：`j` 保持 0，只补偿速度相关摩擦；加速度力矩应由底盘力控/速度环承担（地面数据急加速存在滑移，无法可靠辨识整车等效惯量，不能直接用于加速度前馈）。


CAN3 电机动力学系数


CAN4 电机动力学系数
