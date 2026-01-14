# 哨兵串口通信数据包示例

## 发送数据包示例 (VisionToSentryPacket, 41 bytes)

### 示例场景
- 控制云台且开火 (mode = 2)
- yaw = 0.5 rad, yaw_vel = 0.1 rad/s, yaw_acc = 0.0 rad/s²
- pitch = 0.2 rad, pitch_vel = 0.05 rad/s, pitch_acc = 0.0 rad/s²
- 导航目标: x = 3.5 , y = 2.0 , w = 1.57 rad (约90°)

### 字节内容 (十六进制)

```
偏移  字段         值              十六进制字节 (小端序)
────────────────────────────────────────────────────────────
0x00  head[0]      'S' (0x53)      53
0x01  head[1]      'P' (0x50)      50
0x02  mode         2               02
0x03  yaw          0.5f            00 00 00 3F
0x07  yaw_vel      0.1f            CD CC CC 3D
0x0B  yaw_acc      0.0f            00 00 00 00
0x0F  pitch        0.2f            CD CC 4C 3E
0x13  pitch_vel    0.05f           CD CC 4C 3D
0x17  pitch_acc    0.0f            00 00 00 00
0x1B  nav_x        3.5f            00 00 60 40
0x1F  nav_y        2.0f            00 00 00 40
0x23  nav_w        1.57f           52 B8 C8 3F
0x27  crc16        (计算值)        XX XX
────────────────────────────────────────────────────────────
总计: 41 bytes
```

### 完整字节流 (示例)
```
53 50 02 00 00 00 3F CD CC CC 3D 00 00 00 00 CD CC 4C 3E CD CC 4C 3D 00 00 00 00 00 00 60 40 00 00 00 40 52 B8 C8 3F [CRC16]
```

---

## 接收数据包示例 (SentryToVisionPacket, 43 bytes)

### 示例场景
- 自瞄模式 (mode = 1)
- IMU四元数: w=0.707, x=0.0, y=0.707, z=0.0 (绕Y轴旋转90°)
- yaw = 1.57 rad, yaw_vel = 0.5 rad/s
- pitch = 0.1 rad, pitch_vel = 0.02 rad/s
- 弹速 = 25.5 m/s
- 子弹计数 = 150

### 字节内容 (十六进制)

```
偏移  字段           值              十六进制字节 (小端序)
────────────────────────────────────────────────────────────
0x00  head[0]        'S' (0x53)      53
0x01  head[1]        'P' (0x50)      50
0x02  mode           1               01
0x03  q[0] (w)       0.707f          04 35 35 3F
0x07  q[1] (x)       0.0f            00 00 00 00
0x0B  q[2] (y)       0.707f          04 35 35 3F
0x0F  q[3] (z)       0.0f            00 00 00 00
0x13  yaw            1.57f           52 B8 C8 3F
0x17  yaw_vel        0.5f            00 00 00 3F
0x1B  pitch          0.1f            CD CC CC 3D
0x1F  pitch_vel      0.02f           0A D7 A3 3C
0x23  bullet_speed   25.5f           00 00 CC 41
0x27  bullet_count   150             96 00
0x29  crc16          (计算值)        XX XX
────────────────────────────────────────────────────────────
总计: 43 bytes
```

### 完整字节流 (示例)
```
53 50 01 04 35 35 3F 00 00 00 00 04 35 35 3F 00 00 00 00 52 B8 C8 3F 00 00 00 3F CD CC CC 3D 0A D7 A3 3C 00 00 CC 41 96 00 [CRC16]
```

---

## C++ 代码示例

### 构造发送数据包

```cpp
#include "io/sentry_serial/sentry_serial.hpp"
#include "tools/crc.hpp"
#include <cstdio>

void print_send_packet_example()
{
    io::VisionToSentryPacket packet;
    
    // 填充数据
    packet.mode = 2;           // 控制云台且开火
    packet.yaw = 0.5f;         // rad
    packet.yaw_vel = 0.1f;     // rad/s
    packet.yaw_acc = 0.0f;     // rad/s²
    packet.pitch = 0.2f;       // rad
    packet.pitch_vel = 0.05f;  // rad/s
    packet.pitch_acc = 0.0f;   // rad/s²
    packet.nav_x = 3.5f;       // m
    packet.nav_y = 2.0f;       // m
    packet.nav_w = 1.57f;      // rad
    
    // 计算CRC16
    packet.crc16 = tools::get_crc16(
        reinterpret_cast<uint8_t*>(&packet), 
        sizeof(packet) - sizeof(packet.crc16));
    
    // 打印字节流
    uint8_t* bytes = reinterpret_cast<uint8_t*>(&packet);
    printf("发送数据包 (%zu bytes):\n", sizeof(packet));
    for (size_t i = 0; i < sizeof(packet); i++) {
        printf("%02X ", bytes[i]);
        if ((i + 1) % 16 == 0) printf("\n");
    }
    printf("\n");
}
```

### 解析接收数据包

```cpp
void parse_receive_packet_example()
{
    // 模拟接收到的字节流
    uint8_t raw_data[] = {
        0x53, 0x50,                         // head: "SP"
        0x01,                               // mode: 自瞄
        0x04, 0x35, 0x35, 0x3F,             // q[0]: 0.707
        0x00, 0x00, 0x00, 0x00,             // q[1]: 0.0
        0x04, 0x35, 0x35, 0x3F,             // q[2]: 0.707
        0x00, 0x00, 0x00, 0x00,             // q[3]: 0.0
        0x52, 0xB8, 0xC8, 0x3F,             // yaw: 1.57
        0x00, 0x00, 0x00, 0x3F,             // yaw_vel: 0.5
        0xCD, 0xCC, 0xCC, 0x3D,             // pitch: 0.1
        0x0A, 0xD7, 0xA3, 0x3C,             // pitch_vel: 0.02
        0x00, 0x00, 0xCC, 0x41,             // bullet_speed: 25.5
        0x96, 0x00,                         // bullet_count: 150
        0x00, 0x00                          // crc16 (需要计算)
    };
    
    // 计算正确的CRC16
    uint16_t crc = tools::get_crc16(raw_data, sizeof(raw_data) - 2);
    raw_data[sizeof(raw_data) - 2] = crc & 0xFF;
    raw_data[sizeof(raw_data) - 1] = (crc >> 8) & 0xFF;
    
    // 解析数据包
    io::SentryToVisionPacket* packet = 
        reinterpret_cast<io::SentryToVisionPacket*>(raw_data);
    
    // 验证CRC
    if (tools::check_crc16(raw_data, sizeof(raw_data))) {
        printf("CRC校验通过\n");
        printf("模式: %d\n", packet->mode);
        printf("四元数: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n",
               packet->q[0], packet->q[1], packet->q[2], packet->q[3]);
        printf("云台: yaw=%.3f rad, pitch=%.3f rad\n", 
               packet->yaw, packet->pitch);
        printf("弹速: %.1f m/s\n", packet->bullet_speed);
        printf("子弹计数: %d\n", packet->bullet_count);
    }
}
```

---

## 下位机参考代码 (C语言)

### 数据包结构定义

```c
#pragma pack(push, 1)

// 接收来自视觉的数据包
typedef struct {
    uint8_t head[2];      // "SP"
    uint8_t mode;         // 0:不控制, 1:控制不开火, 2:控制且开火
    float yaw;            // rad
    float yaw_vel;        // rad/s
    float yaw_acc;        // rad/s²
    float pitch;          // rad
    float pitch_vel;      // rad/s
    float pitch_acc;      // rad/s²
    float nav_x;          // m
    float nav_y;          // m
    float nav_w;          // rad
    uint16_t crc16;
} VisionToSentryPacket_t;  // 41 bytes

// 发送给视觉的数据包
typedef struct {
    uint8_t head[2];      // "SP"
    uint8_t mode;         // 0:空闲, 1:自瞄, 2:小符, 3:大符
    float q[4];           // 四元数 wxyz
    float yaw;            // rad
    float yaw_vel;        // rad/s
    float pitch;          // rad
    float pitch_vel;      // rad/s
    float bullet_speed;   // m/s
    uint16_t bullet_count;
    uint16_t crc16;
} SentryToVisionPacket_t;  // 43 bytes

#pragma pack(pop)
```

### 发送数据示例

```c
void send_to_vision(UART_HandleTypeDef* huart, 
                    float q[4], float yaw, float yaw_vel,
                    float pitch, float pitch_vel,
                    float bullet_speed, uint16_t bullet_count,
                    uint8_t mode)
{
    SentryToVisionPacket_t packet = {
        .head = {'S', 'P'},
        .mode = mode,
        .q = {q[0], q[1], q[2], q[3]},
        .yaw = yaw,
        .yaw_vel = yaw_vel,
        .pitch = pitch,
        .pitch_vel = pitch_vel,
        .bullet_speed = bullet_speed,
        .bullet_count = bullet_count
    };
    
    // 计算CRC16
    packet.crc16 = get_crc16((uint8_t*)&packet, sizeof(packet) - 2);
    
    // 发送
    HAL_UART_Transmit(huart, (uint8_t*)&packet, sizeof(packet), 100);
}
```

### 接收数据示例

```c
void receive_from_vision(uint8_t* buffer, size_t len)
{
    if (len != sizeof(VisionToSentryPacket_t)) return;
    
    VisionToSentryPacket_t* packet = (VisionToSentryPacket_t*)buffer;
    
    // 验证帧头
    if (packet->head[0] != 'S' || packet->head[1] != 'P') return;
    
    // 验证CRC
    if (!check_crc16(buffer, len)) return;
    
    // 使用数据
    uint8_t control_mode = packet->mode;
    float target_yaw = packet->yaw;
    float target_pitch = packet->pitch;
    float nav_x = packet->nav_x;
    float nav_y = packet->nav_y;
    float nav_w = packet->nav_w;
    
    // ... 处理数据
}
```
