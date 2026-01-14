# 哨兵串口通信协议

## 协议概述

- 帧头: `SP` (0x53 0x50)
- 帧尾: `BB 66` (0xBB 0x66)
- 波特率: 115200
- 无CRC校验，使用固定帧尾

## 数据包结构

### 哨兵 → 视觉 (SentryToVisionPacket, 46 bytes)

| 偏移 | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0x00 | head[0] | uint8 | 'S' (0x53) |
| 0x01 | head[1] | uint8 | 'P' (0x50) |
| 0x02 | mode | uint8 | 0:空闲, 1:自瞄, 2:小符, 3:大符 |
| 0x03 | q[0] | float | 四元数 w |
| 0x07 | q[1] | float | 四元数 x |
| 0x0B | q[2] | float | 四元数 y |
| 0x0F | q[3] | float | 四元数 z |
| 0x13 | yaw | float | 云台yaw角 (rad) |
| 0x17 | yaw_vel | float | yaw角速度 (rad/s) |
| 0x1B | pitch | float | 云台pitch角 (rad) |
| 0x1F | pitch_vel | float | pitch角速度 (rad/s) |
| 0x23 | bullet_speed | float | 弹速 (m/s) |
| 0x27 | bullet_count | uint16 | 子弹计数 |
| 0x29 | health | uint16 | 机器人血量 (HP) |
| 0x2B | game_state | uint8 | 0:比赛结束, 1:比赛开始 |
| 0x2C | tail[0] | uint8 | 0xBB |
| 0x2D | tail[1] | uint8 | 0x66 |

### 视觉 → 哨兵 (VisionToSentryPacket, 45 bytes)

| 偏移 | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0x00 | head[0] | uint8 | 'S' (0x53) |
| 0x01 | head[1] | uint8 | 'P' (0x50) |
| 0x02 | mode | uint8 | 0:不控制, 1:控制不开火, 2:控制且开火 |
| 0x03 | yaw | float | 目标yaw角 (rad) |
| 0x07 | yaw_vel | float | yaw角速度 (rad/s) |
| 0x0B | yaw_acc | float | yaw角加速度 (rad/s²) |
| 0x0F | pitch | float | 目标pitch角 (rad) |
| 0x13 | pitch_vel | float | pitch角速度 (rad/s) |
| 0x17 | pitch_acc | float | pitch角加速度 (rad/s²) |
| 0x1B | nav_x | float | 导航目标x (m) |
| 0x1F | nav_y | float | 导航目标y (m) |
| 0x23 | nav_w | float | 导航目标yaw (rad) |
| 0x27 | tail[0] | uint8 | 0xBB |
| 0x28 | tail[1] | uint8 | 0x66 |

**注意**: 发送包也使用固定帧尾 `BB 66`，不使用 CRC 校验。

## 使用方法

### 配置文件 (config.yaml)

```yaml
# 启用串口通信
enable_serial: true

# 串口设备 (Windows: COM3, Linux: /dev/ttyUSB0)
serial_port: COM3
```

### 运行命令

```bash
# Demo模式 + 哨兵串口
./infantry -v=assets/demo/demo.avi --sentry runtime_config.yaml

# 相机模式 + 哨兵串口
./infantry --sentry runtime_config.yaml

# 相机模式 + 普通云台串口 (CRC16)
./infantry runtime_config.yaml
```

### 查看可用串口

```bash
python tools/list_ports.py
```

## 下位机代码示例

```c
#pragma pack(push, 1)

typedef struct {
    uint8_t head[2];      // "SP"
    uint8_t mode;
    float q[4];           // wxyz
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t health;      // robot HP
    uint8_t tail[2];      // 0xBB 0x66
} SentryToVisionPacket_t;

typedef struct {
    uint8_t head[2];      // "SP"
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    float nav_x;
    float nav_y;
    float nav_w;
    uint8_t tail[2];      // 0xBB 0x66
} VisionToSentryPacket_t;

#pragma pack(pop)

void send_to_vision(UART_HandleTypeDef* huart, SentryToVisionPacket_t* pkt)
{
    pkt->head[0] = 'S';
    pkt->head[1] = 'P';
    pkt->tail[0] = 0xBB;
    pkt->tail[1] = 0x66;
    HAL_UART_Transmit(huart, (uint8_t*)pkt, sizeof(*pkt), 100);
}
```
