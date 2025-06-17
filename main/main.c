/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "stepper_motor_encoder.h"
#include "mt6701.h"

///////////////////////////////Change the following configurations according to your board//////////////////////////////
#define STEP_MOTOR_GPIO_EN       10
#define STEP_MOTOR_GPIO_DIR      5
#define STEP_MOTOR_GPIO_STEP     4
#define STEP_MOTOR_ENABLE_LEVEL  0 // DRV8825 is enabled on low level
#define STEP_MOTOR_SPIN_DIR_CLOCKWISE 0
#define STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE !STEP_MOTOR_SPIN_DIR_CLOCKWISE

#define STEP_MOTOR_RESOLUTION_HZ 1000000 // 1MHz resolution

// USB通信相关定义
#define BUFFER_SIZE 1024
#define CMD_QUEUE_SIZE 10

// I2C总线配置
#define I2C_MASTER_SCL_IO    9      // SCL引脚
#define I2C_MASTER_SDA_IO    8      // SDA引脚
#define I2C_MASTER_FREQ_HZ   800000 // I2C频率

// 位置控制相关定义
#define STEPS_PER_REVOLUTION 6400   // 每圈步数（根据细分设置）
#define POSITION_TOLERANCE   10     // 位置容差（步数）
#define MAX_POSITION_ERROR   640000   // 最大位置误差（步数）
#define MAX_SINGLE_MOVE      800    // 单次最大移动步数
#define MAX_FREQUENCY        8000   // 最大频率

// 闭环控制模式
typedef enum {
    CONTROL_MODE_OPEN_LOOP = 0,     // 开环控制模式
    CONTROL_MODE_CLOSED_LOOP        // 闭环控制模式
} control_mode_t;

static const char *TAG = "stepper_motor_usb";

// 步进电机基础控制结构（开环模式）
typedef struct {
    uint32_t accel_steps;      // 加速步数
    uint32_t uniform_steps;    // 匀速步数
    uint32_t decel_steps;      // 减速步数
    uint32_t uniform_speed_hz; // 匀速频率
    uint32_t start_freq_hz;    // 起始频率
    uint32_t end_freq_hz;      // 结束频率
    uint8_t direction;         // 方向
    bool is_running;           // 运行状态
    uint32_t total_steps_done; // 已完成总步数
    control_mode_t mode;       // 控制模式
} stepper_motor_config_t;

// 闭环控制专用结构
typedef struct {
    bool enabled;              // 闭环控制使能
    int32_t target_position;   // 目标位置（步数，累计）
    int32_t current_position;  // 当前位置（步数，累计）
    int32_t position_error;    // 位置误差
    bool position_reached;     // 位置到达标志
    uint32_t output_frequency; // PID输出频率
    uint8_t direction;         // 运动方向
    bool is_running;           // 正在运行标志
} closed_loop_control_t;

// 位置控制结构
typedef struct {
    bool position_mode;        // 位置控制模式
    int32_t target_position;   // 目标位置（步数，累计位置）
    int32_t current_position;  // 当前位置（步数，累计位置）
    float current_angle;       // 当前角度（度，单圈0-360）
    float target_angle;        // 目标角度（度，可以超过360度累计）
    float cumulative_angle;    // 累计角度（度，可以多圈）
    int32_t position_error;    // 位置误差（步数）
    bool position_reached;     // 是否到达目标位置
    float kp;                  // PID控制器比例增益
    float ki;                  // PID控制器积分增益
    float kd;                  // PID控制器微分增益
    float last_error;          // 上次误差值
    float last_last_error;     // 上上次误差值
    uint16_t last_raw_angle;   // 上次原始角度值
    int32_t full_rotations;    // 完整圈数
    bool first_read;           // 首次读取标志
} position_control_t;

// 命令结构
typedef struct {
    char cmd[32];
    char params[64];
} motor_cmd_t;

// 全局变量
static TaskHandle_t usb_rx_task_handle = NULL;
static TaskHandle_t usb_tx_task_handle = NULL;
static TaskHandle_t motor_control_task_handle = NULL;
static TaskHandle_t position_task_handle = NULL;
static QueueHandle_t cmd_queue = NULL;

static char rx_buffer[BUFFER_SIZE];
static char tx_buffer[BUFFER_SIZE];

static rmt_channel_handle_t motor_chan = NULL;
static rmt_encoder_handle_t accel_motor_encoder = NULL;
static rmt_encoder_handle_t uniform_motor_encoder = NULL;
static rmt_encoder_handle_t decel_motor_encoder = NULL;

// I2C和位置传感器
static i2c_master_bus_handle_t i2c_bus_handle = NULL;
static mt6701_t angle_sensor;

static stepper_motor_config_t motor_config = {
    .accel_steps = 500,
    .uniform_steps = 5000,
    .decel_steps = 500,
    .uniform_speed_hz = 2000,
    .start_freq_hz = 500,
    .end_freq_hz = 1500,
    .direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE,
    .is_running = false,
    .total_steps_done = 0,
    .mode = CONTROL_MODE_OPEN_LOOP
};

static closed_loop_control_t closed_loop = {
    .enabled = false,
    .target_position = 0,
    .current_position = 0,
    .position_error = 0,
    .position_reached = true,
    .output_frequency = 0,
    .direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE,
    .is_running = false
};

static position_control_t position_control = {
    .position_mode = false,
    .target_position = 0,
    .current_position = 0,
    .current_angle = 0.0f,
    .target_angle = 0.0f,
    .cumulative_angle = 0.0f,
    .position_error = 0,
    .position_reached = true,
    .kp = 20.0f,
    .ki = 5.0f,
    .kd = 0.0f,
    .last_error = 0.0f,
    .last_last_error = 0.0f,
    .last_raw_angle = 0,
    .full_rotations = 0,
    .first_read = true
};

/**
 * @brief 发送USB反馈消息
 */
static void send_usb_feedback(const char* message)
{
    int len = strlen(message);
    usb_serial_jtag_write_bytes(message, len, 100 / portTICK_PERIOD_MS);
}

/**
 * @brief 处理步进电机指令
 */
static void process_motor_command(const char* cmd, const char* params)
{
    if (strcmp(cmd, "START") == 0) {
        if (motor_config.mode == CONTROL_MODE_OPEN_LOOP) {
            if (!motor_config.is_running) {
                motor_config.is_running = true;
                // 启用驱动器
                gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                send_usb_feedback("开环模式：步进电机开始运行，驱动器已启用\n");
                ESP_LOGI(TAG, "开环模式：步进电机开始运行，驱动器已启用");
            } else {
                send_usb_feedback("开环模式：步进电机已在运行中\n");
            }
        } else {
            send_usb_feedback("当前为闭环模式，请使用 MOVE_TO 命令进行位置控制\n");
        }
    }
    else if (strcmp(cmd, "STOP") == 0) {
        if (motor_config.is_running) {
            motor_config.is_running = false;
            // 关闭驱动器（设置为高电平禁用）
            gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
            send_usb_feedback("步进电机停止运行，驱动器已关闭\n");
            ESP_LOGI(TAG, "步进电机停止运行，驱动器已关闭");
        } else {
            send_usb_feedback("步进电机已经停止\n");
        }
    }
    else if (strcmp(cmd, "SET_SPEED") == 0) {
        uint32_t speed = atoi(params);
        if (speed >= 100 && speed <= 10000) {
            motor_config.uniform_speed_hz = speed;
            snprintf(tx_buffer, BUFFER_SIZE, "设置速度为: %lu Hz\n", speed);
            send_usb_feedback(tx_buffer);
            ESP_LOGI(TAG, "设置速度为: %lu Hz", speed);
        } else {
            send_usb_feedback("速度设置无效，范围: 100-10000 Hz\n");
        }
    }
    else if (strcmp(cmd, "SET_STEPS") == 0) {
        uint32_t steps = atoi(params);
        if (steps > 0 && steps <= 640000) {
            motor_config.uniform_steps = steps;
            snprintf(tx_buffer, BUFFER_SIZE, "设置匀速步数为: %lu\n", steps);
            send_usb_feedback(tx_buffer);
            ESP_LOGI(TAG, "设置匀速步数为: %lu", steps);
        } else {
            send_usb_feedback("步数设置无效，范围: 1-640000\n");
        }
    }
    else if (strcmp(cmd, "SET_DIR") == 0) {
        if (strcmp(params, "CW") == 0) {
            motor_config.direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
            send_usb_feedback("设置方向为: 顺时针\n");
            ESP_LOGI(TAG, "设置方向为顺时针");
        } else if (strcmp(params, "CCW") == 0) {
            motor_config.direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
            send_usb_feedback("设置方向为: 逆时针\n");
            ESP_LOGI(TAG, "设置方向为逆时针");
        } else {
            send_usb_feedback("方向参数无效，使用: CW 或 CCW\n");
        }
    }
    else if (strcmp(cmd, "GET_STATUS") == 0) {
        // 获取当前驱动器状态
        int driver_enabled = gpio_get_level(STEP_MOTOR_GPIO_EN) == STEP_MOTOR_ENABLE_LEVEL;
        
        snprintf(tx_buffer, BUFFER_SIZE, 
                "=== 步进电机状态 ===\n"
                "运行状态: %s\n"
                "驱动器状态: %s\n"
                "方向: %s\n"
                "匀速频率: %lu Hz\n"
                "加速步数: %lu\n"
                "匀速步数: %lu\n"
                "减速步数: %lu\n"
                "总完成步数: %lu\n"
                "系统运行时间: %lld ms\n"
                "===================\n",
                motor_config.is_running ? "运行中" : "停止",
                driver_enabled ? "启用" : "关闭",
                motor_config.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "顺时针" : "逆时针",
                motor_config.uniform_speed_hz,
                motor_config.accel_steps,
                motor_config.uniform_steps,
                motor_config.decel_steps,
                motor_config.total_steps_done,
                esp_timer_get_time() / 1000);
        send_usb_feedback(tx_buffer);
    }
    else if (strcmp(cmd, "RESET") == 0) {
        motor_config.total_steps_done = 0;
        position_control.current_position = 0;
        position_control.target_position = 0;
        position_control.cumulative_angle = 0.0f;
        position_control.full_rotations = 0;
        position_control.last_error = 0.0f;
        position_control.last_last_error = 0.0f;
        position_control.first_read = true;
        send_usb_feedback("步数计数器和位置已重置\n");
        ESP_LOGI(TAG, "步数计数器和位置已重置");
    }
    // 控制模式切换
    else if (strcmp(cmd, "SET_MODE") == 0) {
        if (strcmp(params, "OPEN") == 0) {
            motor_config.mode = CONTROL_MODE_OPEN_LOOP;
            closed_loop.enabled = false;
            position_control.position_mode = false;
            send_usb_feedback("切换到开环控制模式\n");
            ESP_LOGI(TAG, "切换到开环控制模式");
        } else if (strcmp(params, "CLOSED") == 0) {
            motor_config.mode = CONTROL_MODE_CLOSED_LOOP;
            closed_loop.enabled = true;
            position_control.position_mode = true;
            // 初始化当前位置为目标位置，避免大误差
            closed_loop.target_position = closed_loop.current_position;
            position_control.target_position = position_control.current_position;
            send_usb_feedback("切换到闭环控制模式\n");
            ESP_LOGI(TAG, "切换到闭环控制模式");
        } else {
            send_usb_feedback("控制模式参数无效，使用: OPEN 或 CLOSED\n");
        }
    }
    else if (strcmp(cmd, "MOVE_TO") == 0) {
        if (motor_config.mode == CONTROL_MODE_CLOSED_LOOP) {
            float target_angle = atof(params);
            if (target_angle >= -3600.0f && target_angle <= 3600.0f) { // 允许±10圈
                position_control.target_angle = target_angle;
                int32_t target_pos = (int32_t)(target_angle * STEPS_PER_REVOLUTION / 360.0f);
                
                position_control.target_position = target_pos;
                closed_loop.target_position = target_pos;
                closed_loop.position_reached = false;
                position_control.position_reached = false;
                position_control.last_error = 0.0f;
                position_control.last_last_error = 0.0f;
                
                snprintf(tx_buffer, BUFFER_SIZE, "闭环模式: 设置目标位置为: %.2f° (%ld 步)\n", 
                         target_angle, target_pos);
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "闭环模式: 设置目标位置为: %.2f°", target_angle);
            } else {
                send_usb_feedback("目标角度无效，范围: -3600.0 到 3600.0°\n");
            }
        } else {
            send_usb_feedback("请先切换到闭环控制模式 (SET_MODE CLOSED)\n");
        }
    }
    else if (strcmp(cmd, "SET_CURRENT_POS") == 0) {
        float current_angle = atof(params);
        if (current_angle >= -3600.0f && current_angle <= 3600.0f) {
            position_control.cumulative_angle = current_angle;
            position_control.current_position = (int32_t)(current_angle * STEPS_PER_REVOLUTION / 360.0f);
            closed_loop.current_position = position_control.current_position;
            position_control.full_rotations = (int32_t)(current_angle / 360.0f);
            snprintf(tx_buffer, BUFFER_SIZE, "设置当前位置为: %.2f° (%ld 步)\n", 
                     current_angle, position_control.current_position);
            send_usb_feedback(tx_buffer);
            ESP_LOGI(TAG, "设置当前位置为: %.2f°", current_angle);
        } else {
            send_usb_feedback("当前角度无效，范围: -3600.0 到 3600.0°\n");
        }
    }
    else if (strcmp(cmd, "ZERO_POS") == 0) {
        // 将当前传感器位置设为零位（快速校准）
        position_control.cumulative_angle = 0.0f;
        position_control.current_position = 0;
        closed_loop.current_position = 0;
        position_control.full_rotations = 0;
        position_control.first_read = true; // 重新初始化位置跟踪
        send_usb_feedback("当前位置已设为零位 (0°)\n");
        ESP_LOGI(TAG, "执行零位校准");
    }
    else if (strcmp(cmd, "SET_PID") == 0) {
        float kp, ki, kd;
        if (sscanf(params, "%f %f %f", &kp, &ki, &kd) == 3) {
            position_control.kp = kp;
            position_control.ki = ki;
            position_control.kd = kd;
            snprintf(tx_buffer, BUFFER_SIZE, "PID参数设置为: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
            send_usb_feedback(tx_buffer);
            ESP_LOGI(TAG, "PID参数设置为: Kp=%.2f, Ki=%.2f, Kd=%.2f", kp, ki, kd);
        } else {
            send_usb_feedback("PID参数格式错误，使用: SET_PID <Kp> <Ki> <Kd>\n");
        }
    }
    else if (strcmp(cmd, "READ_POS") == 0) {
        uint16_t raw_angle;
        esp_err_t ret = mt6701_read_angle(&angle_sensor, &raw_angle);
        if (ret == ESP_OK) {
            float current_angle = mt6701_angle_to_degrees(raw_angle);
            snprintf(tx_buffer, BUFFER_SIZE, 
                     "当前位置: %.2f° (单圈)\n"
                     "累计位置: %.2f°\n"
                     "原始值: %d, 圈数: %ld, 步数: %ld\n", 
                     current_angle, position_control.cumulative_angle,
                     raw_angle, position_control.full_rotations, position_control.current_position);
            send_usb_feedback(tx_buffer);
        } else {
            send_usb_feedback("读取位置传感器失败\n");
        }
    }
    else if (strcmp(cmd, "GET_POS_STATUS") == 0) {
        snprintf(tx_buffer, BUFFER_SIZE, 
                "=== 位置控制状态 ===\n"
                "位置控制模式: %s\n"
                "当前角度: %.2f° (单圈)\n"
                "累计角度: %.2f°\n"
                "目标角度: %.2f°\n"
                "完整圈数: %ld\n"
                "当前位置: %ld 步\n"
                "目标位置: %ld 步\n"
                "位置误差: %ld 步\n"
                "位置到达: %s\n"
                "增量式PID参数: Kp=%.2f, Ki=%.2f, Kd=%.2f\n"
                "====================\n",
                position_control.position_mode ? "启用" : "禁用",
                position_control.current_angle,
                position_control.cumulative_angle,
                position_control.target_angle,
                position_control.full_rotations,
                position_control.current_position,
                position_control.target_position,
                position_control.position_error,
                position_control.position_reached ? "是" : "否",
                position_control.kp, position_control.ki, position_control.kd);
        send_usb_feedback(tx_buffer);
    }
    else {
        snprintf(tx_buffer, BUFFER_SIZE, "未知命令: %s\n", cmd);
        send_usb_feedback(tx_buffer);
    }
}

/**
 * @brief USB接收任务
 */
static void usb_rx_task(void *arg)
{
    ESP_LOGI(TAG, "USB接收任务启动");
    motor_cmd_t cmd;
    
    while (1) {
        int len = usb_serial_jtag_read_bytes(rx_buffer, BUFFER_SIZE - 1, 100 / portTICK_PERIOD_MS);
        
        if (len > 0) {
            rx_buffer[len] = '\0';
            
            // 移除换行符
            char *newline = strchr(rx_buffer, '\n');
            if (newline) *newline = '\0';
            newline = strchr(rx_buffer, '\r');
            if (newline) *newline = '\0';
            
            ESP_LOGI(TAG, "接收到指令: %s", rx_buffer);
            
            // 解析命令和参数
            char *space = strchr(rx_buffer, ' ');
            if (space) {
                *space = '\0';
                strncpy(cmd.cmd, rx_buffer, sizeof(cmd.cmd) - 1);
                strncpy(cmd.params, space + 1, sizeof(cmd.params) - 1);
            } else {
                strncpy(cmd.cmd, rx_buffer, sizeof(cmd.cmd) - 1);
                cmd.params[0] = '\0';
            }
            
            cmd.cmd[sizeof(cmd.cmd) - 1] = '\0';
            cmd.params[sizeof(cmd.params) - 1] = '\0';
            
            // 发送到命令队列
            if (xQueueSend(cmd_queue, &cmd, pdMS_TO_TICKS(100)) != pdPASS) {
                send_usb_feedback("命令队列满，请稍后重试\n");
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief USB发送任务
 */
static void usb_tx_task(void *arg)
{
    ESP_LOGI(TAG, "USB发送任务启动");
    uint32_t counter = 0;
    
    while (1) {
        // 每10秒发送一次状态更新
        if (motor_config.is_running) {
            snprintf(tx_buffer, BUFFER_SIZE, 
                    "[状态更新 #%lu] 步进电机运行中，已完成 %lu 步\n", 
                    counter++, motor_config.total_steps_done);
        } else {
            snprintf(tx_buffer, BUFFER_SIZE, 
                    "[心跳 #%lu] 系统正常，步进电机待机\n", counter++);
        }
        
        send_usb_feedback(tx_buffer);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

/**
 * @brief 开环步进电机控制任务
 */
static void open_loop_motor_task(void *arg)
{
    ESP_LOGI(TAG, "开环步进电机控制任务启动");
    motor_cmd_t cmd;
    
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);

    while (1) {
        // 处理命令队列
        if (xQueueReceive(cmd_queue, &cmd, pdMS_TO_TICKS(10)) == pdPASS) {
            process_motor_command(cmd.cmd, cmd.params);
        }
        
        // 开环模式：传统的步数控制
        if (motor_config.mode == CONTROL_MODE_OPEN_LOOP && motor_config.is_running) {
            ESP_LOGI(TAG, "开环执行: %lu 步, 速度: %lu Hz, 方向: %s", 
                     motor_config.uniform_steps, motor_config.uniform_speed_hz,
                     motor_config.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
            
            // 设置方向
            gpio_set_level(STEP_MOTOR_GPIO_DIR, motor_config.direction);
            
            // 加速阶段
            tx_config.loop_count = 0;
            ESP_ERROR_CHECK(rmt_transmit(motor_chan, accel_motor_encoder, 
                           &motor_config.accel_steps, sizeof(motor_config.accel_steps), &tx_config));
            
            // 匀速阶段
            tx_config.loop_count = motor_config.uniform_steps;
            ESP_ERROR_CHECK(rmt_transmit(motor_chan, uniform_motor_encoder, 
                           &motor_config.uniform_speed_hz, sizeof(motor_config.uniform_speed_hz), &tx_config));
            
            // 减速阶段
            tx_config.loop_count = 0;
            ESP_ERROR_CHECK(rmt_transmit(motor_chan, decel_motor_encoder, 
                           &motor_config.decel_steps, sizeof(motor_config.decel_steps), &tx_config));
            
            // 等待运动完成
            ESP_ERROR_CHECK(rmt_tx_wait_all_done(motor_chan, -1));
            
            // 更新完成步数
            motor_config.total_steps_done += motor_config.accel_steps + motor_config.uniform_steps + motor_config.decel_steps;
            
            // 发送完成反馈
            snprintf(tx_buffer, BUFFER_SIZE, "开环运动完成，总步数: %lu\n", motor_config.total_steps_done);
            send_usb_feedback(tx_buffer);
            
            // 单次运动完成后自动停止
            motor_config.is_running = false;
            // 关闭驱动器
            gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
            send_usb_feedback("开环运动完成，电机停止，驱动器已关闭\n");
        }
        
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/**
 * @brief 初始化USB串口
 */
static void init_usb_serial(void)
{
    ESP_LOGI(TAG, "初始化USB串口...");
    
    usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
        .rx_buffer_size = BUFFER_SIZE,
        .tx_buffer_size = BUFFER_SIZE,
    };
    
    esp_err_t ret = usb_serial_jtag_driver_install(&usb_serial_jtag_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "USB串口驱动安装失败: %s", esp_err_to_name(ret));
        return;
    }
    
    ESP_LOGI(TAG, "USB串口初始化完成");
    
    const char *init_msg = "\n=== ESP32 简化闭环步进电机控制系统 ===\n"
                          "简化特点: 直接PID频率控制，无复杂移动规划\n"
                          "模式控制:\n"
                          "  SET_MODE <OPEN/CLOSED> - 切换开环/闭环模式\n"
                          "开环控制命令:\n"
                          "  START                - 开始运行步进电机\n"
                          "  STOP                 - 停止步进电机\n"
                          "  SET_SPEED <频率>     - 设置匀速频率 (100-10000 Hz)\n"
                          "  SET_STEPS <步数>     - 设置匀速步数 (1-50000)\n"
                          "  SET_DIR <方向>       - 设置方向 (CW/CCW)\n"
                          "简化闭环控制命令:\n"
                          "  MOVE_TO <角度>       - 直接PID控制到目标角度 (-3600 到 3600°)\n"
                          "  ZERO_POS             - 将当前位置设为零位 (快速校准)\n"
                          "  SET_CURRENT_POS <角度> - 设置当前位置校准\n"
                          "  SET_PID <Kp> <Ki> <Kd> - 设置PID参数 (Kp影响响应速度)\n"
                          "通用命令:\n"
                          "  READ_POS             - 读取当前位置\n"
                          "  GET_STATUS           - 获取系统状态\n"
                          "  GET_POS_STATUS       - 获取位置控制状态\n"
                          "  RESET                - 重置计数器和位置\n"
                          "工作原理: 位置误差 -> PID计算 -> 输出频率 -> 连续脉冲\n"
                          "示例: SET_MODE CLOSED -> ZERO_POS -> MOVE_TO 180\n"
                          "建议PID: Kp=2~10, Ki=0, Kd=0 (纯P控制)\n"
                          "=====================================\n\n";
    
    send_usb_feedback(init_msg);
}

/**
 * @brief 初始化I2C总线和位置传感器
 */
static void init_i2c_and_sensor(void)
{
    ESP_LOGI(TAG, "初始化I2C总线和MT6701传感器...");
    
    // 初始化I2C主机总线
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle));
    
    // 初始化MT6701角度传感器
    esp_err_t ret = mt6701_init(&angle_sensor, i2c_bus_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "MT6701传感器初始化成功");
    } else {
        ESP_LOGE(TAG, "MT6701传感器初始化失败: %s", esp_err_to_name(ret));
    }
}

/**
 * @brief 简化的闭环控制任务 - 直接频率控制
 */
static void closed_loop_control_task(void *arg)
{
    ESP_LOGI(TAG, "简化闭环控制任务启动");
    
    rmt_transmit_config_t tx_config = {
        .loop_count = -1, // 连续发送
    };
    
    bool last_running_state = false;
    uint32_t last_frequency = 0;
    uint8_t last_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
    
    while (1) {
        if (closed_loop.enabled) {
            if (closed_loop.is_running && !closed_loop.position_reached && closed_loop.output_frequency > 0) {
                // 检查是否需要启动或更新
                bool need_restart = false;
                
                if (!last_running_state) {
                    // 首次启动
                    ESP_LOGI(TAG, "启动闭环控制: 频率=%lu Hz, 方向=%s", 
                             closed_loop.output_frequency,
                             closed_loop.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                    
                    // 启用驱动器
                    gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                    need_restart = true;
                } else if (last_frequency != closed_loop.output_frequency || last_direction != closed_loop.direction) {
                    // 频率或方向改变，需要重新启动RMT
                    ESP_LOGI(TAG, "更新闭环控制: 频率=%lu Hz (原%lu), 方向=%s", 
                             closed_loop.output_frequency, last_frequency,
                             closed_loop.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                    
                    // 先停止当前传输
                    rmt_disable(motor_chan);
                    rmt_enable(motor_chan);
                    need_restart = true;
                }
                
                if (need_restart) {
                    // 设置方向
                    gpio_set_level(STEP_MOTOR_GPIO_DIR, closed_loop.direction);
                    
                    // 开始新的连续脉冲输出
                    ESP_ERROR_CHECK(rmt_transmit(motor_chan, uniform_motor_encoder, 
                                   &closed_loop.output_frequency, sizeof(closed_loop.output_frequency), &tx_config));
                    
                    // 更新状态记录
                    last_frequency = closed_loop.output_frequency;
                    last_direction = closed_loop.direction;
                }
                
                last_running_state = true;
            } else {
                // 停止运行
                if (last_running_state) {
                    ESP_LOGI(TAG, "停止闭环控制");
                    // 停止RMT传输
                    rmt_disable(motor_chan);
                    rmt_enable(motor_chan);
                    
                    // 关闭驱动器
                    gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                    
                    // 重置状态
                    last_frequency = 0;
                }
                last_running_state = false;
            }
        } else {
            // 闭环未启用，确保停止
            if (last_running_state) {
                rmt_disable(motor_chan);
                rmt_enable(motor_chan);
                gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                last_running_state = false;
                last_frequency = 0;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(10)); // 提高响应速度
    }
}

/**
 * @brief 简化的位置控制任务 - 直接PID频率控制
 * 
 * 简化控制原理：
 * 1. 读取编码器位置，计算位置误差 = 目标位置 - 当前位置
 * 2. 增量式PID计算：Δu(k) = Kp[e(k)-e(k-1)] + Ki*e(k) + Kd[e(k)-2e(k-1)+e(k-2)]
 * 3. PID输出直接作为脉冲频率（Hz）
 * 4. 根据误差正负确定运动方向
 * 5. 连续输出脉冲直到达到目标位置
 * 
 * 优点：
 * - 控制简单直观，无复杂运动规划
 * - 响应速度快，实时性好
 * - 易于调试和参数调整
 * - 代码精简，运行高效
 */
static void position_control_task(void *arg)
{
    ESP_LOGI(TAG, "简化位置控制任务启动 - 直接PID频率控制");
    uint16_t raw_angle;
    
    while (1) {
        // 读取当前角度
        esp_err_t ret = mt6701_read_angle(&angle_sensor, &raw_angle);
        if (ret == ESP_OK) {
            position_control.current_angle = mt6701_angle_to_degrees(raw_angle);
            
            // 累计位置计算（处理多圈旋转）
            if (!position_control.first_read) {
                int16_t angle_diff = (int16_t)raw_angle - (int16_t)position_control.last_raw_angle;
                
                // 检测跨零点（一圈的边界）
                if (angle_diff > 8192) { // 半圈以上的正向跳跃，说明是反向跨零
                    position_control.full_rotations--;
                } else if (angle_diff < -8192) { // 半圈以上的负向跳跃，说明是正向跨零
                    position_control.full_rotations++;
                }
                
                // 更新累计角度
                position_control.cumulative_angle = position_control.full_rotations * 360.0f + position_control.current_angle;
                position_control.current_position = (int32_t)(position_control.cumulative_angle * STEPS_PER_REVOLUTION / 360.0f);
                
                // 同步到闭环控制结构
                closed_loop.current_position = position_control.current_position;
            } else {
                // 首次读取，初始化累计位置
                position_control.cumulative_angle = position_control.current_angle;
                position_control.current_position = (int32_t)(position_control.cumulative_angle * STEPS_PER_REVOLUTION / 360.0f);
                closed_loop.current_position = position_control.current_position;
                position_control.first_read = false;
            }
            
            position_control.last_raw_angle = raw_angle;
            
            // 简化的闭环控制逻辑
            if (closed_loop.enabled) {
                // 计算位置误差
                float current_error = (float)(closed_loop.target_position - closed_loop.current_position);
                closed_loop.position_error = (int32_t)current_error;
                
                // 检查是否到达目标位置
                if (abs(closed_loop.position_error) <= POSITION_TOLERANCE) {
                    if (!closed_loop.position_reached) {
                        closed_loop.position_reached = true;
                        closed_loop.is_running = false;
                        closed_loop.output_frequency = 0;
                        
                        snprintf(tx_buffer, BUFFER_SIZE, "简化闭环位置到达: %.2f° (累计: %.2f°, %ld 步)\n", 
                                 position_control.current_angle, position_control.cumulative_angle, closed_loop.current_position);
                        send_usb_feedback(tx_buffer);
                        ESP_LOGI(TAG, "简化闭环位置到达: 累计%.2f°", position_control.cumulative_angle);
                    }
                } else if (abs(closed_loop.position_error) <= MAX_POSITION_ERROR) {
                    closed_loop.position_reached = false;
                    
                    // 确定运动方向（修正反向）
                    closed_loop.direction = (current_error > 0) ? 
                        STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE : STEP_MOTOR_SPIN_DIR_CLOCKWISE;
                    
                    // 改进的PID控制计算频率
                    float delta_output;
                    
                    // 对于大误差，直接使用比例控制确保响应
                    if (abs(current_error) > 1000) {
                        delta_output = position_control.kp * current_error; // 直接比例控制
                    } else {
                        // 小误差使用增量式PID
                        delta_output = position_control.kp * (current_error - position_control.last_error) +
                                     position_control.ki * current_error +
                                     position_control.kd * (current_error - 2.0f * position_control.last_error + position_control.last_last_error);
                    }
                    
                    // 更新误差历史
                    position_control.last_last_error = position_control.last_error;
                    position_control.last_error = current_error;
                    
                    // PID输出转换为频率（取绝对值）
                    float frequency = fabs(delta_output);
                    
                    // 限制频率范围
                    if (frequency > MAX_FREQUENCY) frequency = MAX_FREQUENCY;
                    //if (frequency > 0 && frequency < 800) frequency = 800; // 避免堵转，提高最小频率
                    
                    closed_loop.output_frequency = (uint32_t)frequency;
                    
                    // 启动运行
                    if (closed_loop.output_frequency > 0) {
                        closed_loop.is_running = true;
                        
                        ESP_LOGI(TAG, "简化PID控制: 误差=%ld步, 频率=%lu Hz, 方向=%s", 
                                closed_loop.position_error,
                                closed_loop.output_frequency,
                                closed_loop.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                    }
                } else {
                    // 位置误差过大
                    ESP_LOGW(TAG, "位置误差过大: %ld 步，请检查目标位置或执行重新校准", closed_loop.position_error);
                    if (abs(closed_loop.position_error) > 10000) {
                        ESP_LOGE(TAG, "误差过大，自动禁用闭环控制");
                        closed_loop.enabled = false;
                        closed_loop.is_running = false;
                        closed_loop.output_frequency = 0;
                        send_usb_feedback("误差过大，自动禁用闭环控制，请重新校准位置\n");
                    }
                }
            }
        } else {
            ESP_LOGW(TAG, "读取位置传感器失败");
        }
        
        vTaskDelay(pdMS_TO_TICKS(20)); // 50Hz更新频率
    }
}

/**
 * @brief 初始化步进电机硬件
 */
static void init_stepper_motor(void)
{
    ESP_LOGI(TAG, "Initialize EN + DIR GPIO");
    gpio_config_t en_dir_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = 1ULL << STEP_MOTOR_GPIO_DIR | 1ULL << STEP_MOTOR_GPIO_EN,
    };
    ESP_ERROR_CHECK(gpio_config(&en_dir_gpio_config));

    ESP_LOGI(TAG, "Create RMT TX channel");
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = STEP_MOTOR_GPIO_STEP,
        .mem_block_symbols = 64,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &motor_chan));

    ESP_LOGI(TAG, "Set spin direction");
    gpio_set_level(STEP_MOTOR_GPIO_DIR, motor_config.direction);
    ESP_LOGI(TAG, "Enable step motor");
    gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);

    ESP_LOGI(TAG, "Create motor encoders");
    stepper_motor_curve_encoder_config_t accel_encoder_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
        .sample_points = motor_config.accel_steps,
        .start_freq_hz = motor_config.start_freq_hz,
        .end_freq_hz = motor_config.end_freq_hz,
    };
    ESP_ERROR_CHECK(rmt_new_stepper_motor_curve_encoder(&accel_encoder_config, &accel_motor_encoder));

    stepper_motor_uniform_encoder_config_t uniform_encoder_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(rmt_new_stepper_motor_uniform_encoder(&uniform_encoder_config, &uniform_motor_encoder));

    stepper_motor_curve_encoder_config_t decel_encoder_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
        .sample_points = motor_config.decel_steps,
        .start_freq_hz = motor_config.end_freq_hz,
        .end_freq_hz = motor_config.start_freq_hz,
    };
    ESP_ERROR_CHECK(rmt_new_stepper_motor_curve_encoder(&decel_encoder_config, &decel_motor_encoder));

    ESP_LOGI(TAG, "Enable RMT channel");
    ESP_ERROR_CHECK(rmt_enable(motor_chan));
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32 简化闭环步进电机控制系统启动");
    
    // 创建命令队列
    cmd_queue = xQueueCreate(CMD_QUEUE_SIZE, sizeof(motor_cmd_t));
    if (cmd_queue == NULL) {
        ESP_LOGE(TAG, "创建命令队列失败");
        return;
    }
    
    // 初始化USB串口
    init_usb_serial();
    
    // 初始化I2C和位置传感器
    init_i2c_and_sensor();
    
    // 初始化步进电机硬件
    init_stepper_motor();
    
    // 创建任务
    xTaskCreate(usb_rx_task, "usb_rx_task", 4096, NULL, 6, &usb_rx_task_handle);
    xTaskCreate(usb_tx_task, "usb_tx_task", 4096, NULL, 4, &usb_tx_task_handle);
    xTaskCreate(open_loop_motor_task, "open_loop_motor_task", 4096, NULL, 5, &motor_control_task_handle);
    xTaskCreate(closed_loop_control_task, "closed_loop_control_task", 4096, NULL, 7, NULL);
    xTaskCreate(position_control_task, "position_control_task", 4096, NULL, 8, &position_task_handle);
    
    ESP_LOGI(TAG, "所有任务创建完成，简化闭环控制系统开始运行");
    
    // 主循环监控
    while (1) {
        if (usb_rx_task_handle == NULL || usb_tx_task_handle == NULL || 
            motor_control_task_handle == NULL || position_task_handle == NULL) {
            ESP_LOGE(TAG, "任务异常终止，重启系统");
            esp_restart();
        }
        
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}