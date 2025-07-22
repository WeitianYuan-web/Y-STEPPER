#ifndef ESPNOW_PROTOCOL_H
#define ESPNOW_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// 控制模式定义（与main.c中的控制模式保持一致）
#define ESPNOW_CONTROL_MODE_OPEN_LOOP     0
#define ESPNOW_CONTROL_MODE_CLOSED_LOOP   1
#define ESPNOW_CONTROL_MODE_CONTINUOUS    2

// ESP-NOW控制指令数据结构
typedef struct __attribute__((packed)) {
    uint8_t mode;                    // 控制模式 (0=开环, 1=闭环, 2=连续)
    float continuous_speed_rads;     // 连续转动模式下的速度 (rad/s，正数正转，负数反转)
    float target_angle_rad;          // 目标角度 (弧度)
                                     // - 开环模式: 相对移动角度，正数正转，负数反转
                                     // - 闭环模式: 绝对目标位置，多圈累加
                                     // - 连续模式: 不使用
    float max_speed_rads;            // 最大速度 (rad/s)
                                     // - 开环模式: 匀速运动频率
                                     // - 闭环模式: 位置控制最大速度限制
                                     // - 连续模式: 不使用
    bool hold_position;              // 位置锁定标志
                                     // - true: 到达目标位置后保持驱动器启用(位置锁定)
                                     // - false: 到达目标位置后关闭驱动器(正常模式)
                                     // - 连续模式下此字段无效
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_control_cmd_t;

// ESP-NOW反馈数据结构
typedef struct __attribute__((packed)) {
    float theoretical_position_rad;  // 理论位置 (弧度，从脉冲数换算)
    float theoretical_speed_rads;    // 理论速度 (rad/s，从脉冲频率换算，带方向)
    float encoder_position_rad;      // 编码器位置 (弧度，多圈累加)
    float encoder_speed_rads;        // 编码器速度 (rad/s，低通滤波后，带方向)
    uint8_t current_mode;            // 当前控制模式
    bool position_reached;           // 位置是否到达 (仅在闭环模式有效)
    bool position_hold_active;       // 位置锁定状态 (true=驱动器保持启用，false=正常模式)
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_feedback_t;

// 数据结构大小验证
#define ESPNOW_CONTROL_CMD_SIZE   sizeof(espnow_control_cmd_t)
#define ESPNOW_FEEDBACK_SIZE      sizeof(espnow_feedback_t)

#ifdef __cplusplus
}
#endif

#endif // ESPNOW_PROTOCOL_H 