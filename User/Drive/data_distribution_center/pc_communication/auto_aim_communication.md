
| 帧头        | 数据长度 | cmd_id | crc8     | data   | crc16校验 |
| ----------- | -------- | ------ | -------- | ------ | --------- |
| （0x5A） | 0~255    | 命令ID | 帧头校验 | 数据段 | 整包校验  |
| 1-byte      | 1-byte   | 2-byte | 1-byte   | n-byte | 2-byte    |



mc02 --> pc
id 0x01
数据段

  uint8_t color;		// 敌方装甲板颜色 0：未获取  1：红色   2：蓝色

  float q[4];                    // IMU 四元数，wxyz 顺序
  float yaw;                     // 当前云台水平角 (rad)
  float yaw_vel;                 // 当前水平角速度 (rad/s)
  float pitch;                   // 当前云台俯仰角 (rad)
  float pitch_vel;               // 当前俯仰角速度 (rad/s)
  float bullet_speed;            // 子弹速度 (m/s)
  uint16_t bullet_count;         // 累计发射次数



pc->mc02
id 0x11
数据段

  uint8_t mode;                  // 0:不控制 1:控云台不开火 2:控云台且开火
  float yaw;                     // 目标水平角 (rad)
  float yaw_vel;                 // 水平角速度前馈 (rad/s)
  float yaw_acc;                 // 水平角加速度前馈 (rad/s^2)
  float pitch;                   // 目标俯仰角 (rad)
  float pitch_vel;               // 俯仰角速度前馈 (rad/s)
  float pitch_acc;               // 俯仰角加速度前馈 (rad/s^2)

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
