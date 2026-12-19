# 电控导航通讯协议

| 帧头   | 数据长度 | cmd_id | crc8     | data   | crc16校验 |
| ------ | -------- | ------ | -------- | ------ | --------- |
| 0x5A   | 0~255    | 命令ID | 帧头校验 | 数据段 | 整包校验  |
| 1-byte | 1-byte   | 2-byte | 1-byte   | n-byte | 2-byte    |

//  近似假设底盘满足四心合一，底盘与云台旋转中心轴线，整车旋转中心，整车物理重心，底盘几何中心

## mc02 --> pc

cmd_id 0x02

数据段

 float chassis_vx；// 底盘轮速里程计vx数据(大yaw坐标系)，单位m/s,x方向速度，前为正

 float chassis_vy;   // 底盘轮速里程计vy数据(大yaw坐标系)，单位m/s,y方向速度，左为正

 float chassis_vw;   // 底盘轮速里程计vw数据(大yaw坐标系)，单位m/s,旋转角速度

 uint8_t car_state;  // 底盘状态(高4位) 0x00:失能状态(不受控) 0x10:遥控器控制(受遥控器控制) 0x20(受导航控制)--(按位或|)--云台折叠状态(低4位) 0x00云台折叠状态，0x01云台折叠过程，0x02云台展开状态

 uint8_t error_code; // 哨兵问题状态码，用于向上位机发送，哨兵的当前状况和问题情况(保留)

## pc->mc02

cmd_id 0x12

数据段

右手坐标系

 float control_vx；// 底盘控制vx数据(大yaw坐标系)，单位m/s,x方向速度，前为正

 float control_vy;   // 底盘控制vy数据(大yaw坐标系)，单位m/s,y方向速度，左为正

 float control_vw;   // 底盘控制vw数据(大yaw坐标系)，单位m/s,旋转角速度

 float control_big_yaw; // 雷达系下的大yaw控制角度(逆时针为正)，只有折叠状态下，大yaw角度控制才交给导航

 uint8_t mode_statue ; // 高4位为超电控制开关(0x00(超级电容关),0x20(超级电容开))--(按位或|)--云台控制权限0x10(导航控制)，0x00(自瞄控制，导航不参与控制)--(按位或|)--低4位为云台折叠状态(0x00:折叠，0x01：展开),

 uint8_t chassis_control_metch；// 底盘控制方式(0x00:无力模式，0x01:底盘跟随，0x02:底盘小陀螺，0x03:底盘自由)

## crc8协议说明

crc8多项式公式为

//crc8 generator polynomial:G(x)=x8+x5+x4+1

初始值为

0xff

校验：

帧头  数据长度  cmd_id (4字节数据)

## CRC16协议说明

crc16多项式公式为

// crc16 generator polynomial: x16+x12+x5+1

初始值为

0xffff

校验：

帧头  数据长度  cmd_id  crc8  data (整包数据)
