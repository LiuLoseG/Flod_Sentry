
# 底盘云台通讯协议

| 帧头   | 数据长度 | cmd_id | crc8     | data   | crc16校验 |
| ------ | -------- | ------ | -------- | ------ | --------- |
| 0x5A   | 0~255    | 命令ID | 帧头校验 | 数据段 | 整包校验  |
| 1-byte | 1-byte   | 2-byte | 1-byte   | n-byte | 2-byte    |

## mc02 --> pc

cmd_id 0x02

数据段

  uint8_t car_state;	// 底盘状态 0:失能状态(不受控) 1:使能状态(受PC数据控制)

## pc->mc02

cmd_id 0x12

数据段

右手坐标系

 float v_x；单位m/s,x方向速度，前为正

 float v_y;   单位m/s,y方向速度，左为正

 float v_w;   单位m/s,旋转角速度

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
