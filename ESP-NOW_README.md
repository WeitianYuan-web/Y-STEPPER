# ESP32 步进电机ESP-NOW控制功能说明

## 功能概述

本系统增加了ESP-NOW无线通信功能，支持远程控制步进电机并接收实时反馈数据。

## ESP-NOW配置

- **控制端MAC地址**: `48:27:e2:e3:9a:bc`
- **WiFi信道**: 1
- **反馈频率**: 20Hz
- **无需WiFi连接**: 使用ESP-NOW点对点通信

## 数据结构

### 控制指令结构 (`espnow_control_cmd_t`)

```c
typedef struct {
    uint8_t mode;                    // 控制模式
    float continuous_speed_rads;     // 连续转动速度 (rad/s)
    float target_angle_rad;          // 目标角度 (弧度，多圈)
    float max_speed_rads;            // 最大速度 (rad/s)
    bool hold_position;              // 位置锁定标志 (true=锁定，false=正常)
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_control_cmd_t;
```

**控制模式**:
- `0`: 开环控制模式 (`CONTROL_MODE_OPEN_LOOP`)
- `1`: 闭环位置控制模式 (`CONTROL_MODE_CLOSED_LOOP`)
- `2`: 连续转动模式 (`CONTROL_MODE_CONTINUOUS`)

**位置锁定**:
- `true`: 到达目标位置后保持驱动器启用，实现位置锁定
- `false`: 到达目标位置后关闭驱动器，正常模式
- 仅在开环和闭环模式下有效，连续模式忽略此字段

### 反馈数据结构 (`espnow_feedback_t`)

```c
typedef struct {
    float theoretical_position_rad;  // 理论位置 (弧度)
    float theoretical_speed_rads;    // 理论速度 (rad/s)
    float encoder_position_rad;      // 编码器位置 (弧度)
    float encoder_speed_rads;        // 编码器速度 (rad/s，滤波后)
    uint8_t current_mode;            // 当前模式
    bool position_reached;           // 位置到达标志
    bool position_hold_active;       // 位置锁定状态
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_feedback_t;
```

## 使用方法

### 1. 开环控制

发送控制指令:
```c
// 普通开环移动
espnow_control_cmd_t cmd = {
    .mode = 0,                          // 开环模式
    .continuous_speed_rads = 0,         // 不使用
    .target_angle_rad = 1.57,           // 相对移动π/2弧度 (90度)
    .max_speed_rads = 8.0,              // 运动速度: 8 rad/s
    .hold_position = false,             // 运动完成后关闭驱动器
    .timestamp = millis()               // 当前时间戳
};
esp_now_send(target_mac, (uint8_t*)&cmd, sizeof(cmd));

// 开环移动带位置锁定
espnow_control_cmd_t cmd_hold = {
    .mode = 0,                          // 开环模式
    .continuous_speed_rads = 0,         // 不使用
    .target_angle_rad = 3.14,           // 相对移动π弧度 (180度)
    .max_speed_rads = 6.0,              // 运动速度: 6 rad/s
    .hold_position = true,              // 运动完成后保持位置锁定
    .timestamp = millis()               // 当前时间戳
};
esp_now_send(target_mac, (uint8_t*)&cmd_hold, sizeof(cmd_hold));
```

### 2. 闭环位置控制

发送控制指令:
```c
// 普通闭环定位
espnow_control_cmd_t cmd = {
    .mode = 1,                          // 闭环模式
    .continuous_speed_rads = 0,         // 不使用
    .target_angle_rad = 3.14159,        // 目标: π弧度 (180度)
    .max_speed_rads = 5.0,              // 最大速度: 5 rad/s
    .hold_position = false,             // 到达后关闭驱动器
    .timestamp = millis()               // 当前时间戳
};
esp_now_send(target_mac, (uint8_t*)&cmd, sizeof(cmd));

// 闭环定位带位置锁定
espnow_control_cmd_t cmd_hold = {
    .mode = 1,                          // 闭环模式
    .continuous_speed_rads = 0,         // 不使用
    .target_angle_rad = 6.28,           // 目标: 2π弧度 (360度)
    .max_speed_rads = 8.0,              // 最大速度: 8 rad/s
    .hold_position = true,              // 到达后保持位置锁定
    .timestamp = millis()               // 当前时间戳
};
esp_now_send(target_mac, (uint8_t*)&cmd_hold, sizeof(cmd_hold));
```

### 3. 连续转动控制

发送控制指令:
```c
espnow_control_cmd_t cmd = {
    .mode = 2,                          // 连续模式
    .continuous_speed_rads = 10.0,      // 正转10 rad/s (负数为反转)
    .target_angle_rad = 0,              // 不使用
    .max_speed_rads = 0,                // 不使用
    .hold_position = false,             // 连续模式下此字段无效
    .timestamp = millis()               // 当前时间戳
};
esp_now_send(target_mac, (uint8_t*)&cmd, sizeof(cmd));
```

### 4. 接收反馈数据

```c
void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    if (len == sizeof(espnow_feedback_t)) {
        espnow_feedback_t *feedback = (espnow_feedback_t*)data;
        
        printf("理论位置: %.3f rad\n", feedback->theoretical_position_rad);
        printf("编码器位置: %.3f rad\n", feedback->encoder_position_rad);
        printf("编码器速度: %.3f rad/s\n", feedback->encoder_speed_rads);
        printf("位置到达: %s\n", feedback->position_reached ? "是" : "否");
        printf("位置锁定: %s\n", feedback->position_hold_active ? "启用" : "关闭");
    }
}
```

## 控制示例

### Arduino控制端示例

```cpp
#include "esp_now.h"
#include "WiFi.h"

uint8_t stepper_mac[] = {0x24, 0x6f, 0x28, 0x00, 0x00, 0x00}; // 步进电机控制器MAC

// 开环模式：相对移动90度
void open_loop_move_90_degrees() {
    espnow_control_cmd_t cmd = {
        .mode = 0,                          // 开环模式
        .continuous_speed_rads = 0,         // 不使用
        .target_angle_rad = M_PI / 2,       // 相对移动90度 = π/2弧度
        .max_speed_rads = 6.0,              // 运动速度6 rad/s
        .hold_position = false,             // 运动完成后关闭驱动器
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}

// 开环模式：反向移动180度，带位置锁定
void open_loop_move_reverse_180_hold() {
    espnow_control_cmd_t cmd = {
        .mode = 0,                          // 开环模式
        .continuous_speed_rads = 0,         // 不使用
        .target_angle_rad = -M_PI,          // 反向移动180度 = -π弧度
        .max_speed_rads = 4.0,              // 运动速度4 rad/s
        .hold_position = true,              // 运动完成后保持位置锁定
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}

// 控制到180度位置，带位置锁定
void move_to_180_degrees_hold() {
    espnow_control_cmd_t cmd = {
        .mode = 1,                          // 闭环模式
        .continuous_speed_rads = 0,
        .target_angle_rad = M_PI,           // 180度 = π弧度
        .max_speed_rads = 5.0,              // 最大5 rad/s
        .hold_position = true,              // 到达后保持位置锁定
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}

// 释放位置锁定 (发送一个不锁定的命令到当前位置)
void release_position_hold() {
    espnow_control_cmd_t cmd = {
        .mode = 1,                          // 闭环模式
        .continuous_speed_rads = 0,
        .target_angle_rad = 0,              // 目标设为当前位置(或使用已知位置)
        .max_speed_rads = 1.0,              // 最小速度
        .hold_position = false,             // 关闭位置锁定
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}

// 连续正转
void continuous_rotate_cw() {
    espnow_control_cmd_t cmd = {
        .mode = 2,                          // 连续模式
        .continuous_speed_rads = 8.0,       // 正转8 rad/s
        .target_angle_rad = 0,
        .max_speed_rads = 0,
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}

// 停止
void stop_motor() {
    espnow_control_cmd_t cmd = {
        .mode = 2,                          // 连续模式
        .continuous_speed_rads = 0,         // 速度为0停止
        .target_angle_rad = 0,
        .max_speed_rads = 0,
        .timestamp = millis()
    };
    esp_now_send(stepper_mac, (uint8_t*)&cmd, sizeof(cmd));
}
```

## 注意事项

1. **数据结构对齐**: 使用 `__attribute__((packed))` 确保结构体字节对齐
2. **时间戳**: 建议发送时间戳以进行数据新鲜度检查
3. **编码器速度**: 已应用低通滤波，滤波系数为0.3
4. **反馈频率**: 固定20Hz，可根据需要调整 `FEEDBACK_RATE_HZ`
5. **错误处理**: 监控ESP-NOW发送状态和接收数据长度
6. **MAC地址**: 确保控制端MAC地址配置正确
7. **开环模式**: target_angle_rad为相对移动角度，支持正负值控制方向
8. **速度限制**: 各模式都有相应的速度和角度限制，超限会自动调整
9. **位置锁定**: 启用后电机到达目标位置时驱动器保持启用状态，实现位置保持
10. **锁定释放**: 可通过发送hold_position=false的命令或SET_HOLD_POS OFF来释放锁定
11. **功耗考虑**: 位置锁定模式下驱动器持续供电，会增加功耗和发热

## 调试命令

通过USB串口可以查看ESP-NOW状态:
```
GET_ESPNOW_STATUS
```

该命令会显示:
- ESP-NOW初始化状态
- 控制端MAC地址
- 反馈频率和滤波参数
- 当前编码器速度
- 数据结构大小信息

## 性能参数

- **通信延迟**: 通常 < 5ms
- **有效距离**: 室内约100米，室外约200米
- **数据包大小**: 
  - 控制指令: 21字节
  - 反馈数据: 29字节
- **反馈精度**: 编码器分辨率 0.0219° (16384步/圈)
- **控制模式**:
  - 开环: 相对移动，单次最大50圈 (320000步)
  - 闭环: 绝对位置，支持多圈累加 (±3600°)
  - 连续: 无限转动，支持动态调速和换向 