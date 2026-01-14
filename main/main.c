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
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "stepper_motor_encoder.h"
#include "mt6701.h"
#include "espnow_protocol.h"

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

// ESP-NOW通信配置
#define ESPNOW_WIFI_MODE     WIFI_MODE_STA
#define ESPNOW_WIFI_IF       ESP_IF_WIFI_STA
#define ESPNOW_CHANNEL       1
#define FEEDBACK_RATE_HZ     20     // 反馈频率 20Hz
#define ESPNOW_CONTROL_QUEUE_SIZE 20  // 增加队列大小以提高实时性
#define ESPNOW_CMD_TIMEOUT_MS 10    // 命令处理超时时间(ms) - 增加到10ms确保兼容性

// 控制端MAC地址
static uint8_t controller_mac[6] = {0xf8, 0xb3, 0xb7, 0x56, 0x96, 0x34};  // 控制端MAC地址(f8:b3:b7:56:96:34)

// ESP-NOW命令统计结构
typedef struct {
    uint32_t total_received;     // 总接收命令数
    uint32_t total_processed;    // 总处理命令数
    uint32_t queue_full_drops;   // 队列满丢弃数
    uint32_t processing_errors;  // 处理错误数
    uint32_t last_cmd_timestamp; // 最后命令时间戳
    uint8_t queue_usage_peak;    // 队列使用峰值
} espnow_cmd_stats_t;

// 位置控制相关定义
#define STEPS_PER_REVOLUTION 6400   // 每圈步数（根据细分设置）
#define POSITION_TOLERANCE   10     // 位置容差（步数）
#define MAX_POSITION_ERROR   6400000   // 最大位置误差（步数）
#define MAX_SINGLE_MOVE      800    // 单次最大移动步数
#define MAX_FREQUENCY        32000   // 最大频率
#define MAX_POSITION_FREQUENCY 6000   // 最大位置闭环频率

// 闭环控制模式
typedef enum {
    CONTROL_MODE_OPEN_LOOP = 0,     // 开环控制模式
    CONTROL_MODE_CLOSED_LOOP,       // 闭环控制模式
    CONTROL_MODE_CONTINUOUS         // 连续匀速转动模式
} control_mode_t;

// 连续转动控制结构
typedef struct {
    bool is_running;           // 运行状态
    float target_speed_rads;   // 目标速度 (rad/s)
    float current_speed_rads;  // 当前速度 (rad/s)
    uint32_t target_freq_hz;   // 目标频率 (Hz)
    uint32_t current_freq_hz;  // 当前频率 (Hz)
    uint8_t target_direction;  // 目标方向
    uint8_t current_direction; // 当前方向
    bool speed_changed;        // 速度改变标志
    bool direction_changed;    // 方向改变标志
    uint32_t accel_step_hz;    // 加速步长 (Hz/100ms)
    uint32_t decel_step_hz;    // 减速步长 (Hz/100ms)
} continuous_control_t;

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
    bool continuous_mode;      // 连续转动模式标志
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
    uint32_t max_frequency;    // 最大频率(位置闭环的速度上限)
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
static TaskHandle_t espnow_feedback_task_handle = NULL;
static QueueHandle_t cmd_queue = NULL;

static char rx_buffer[BUFFER_SIZE];
static char tx_buffer[BUFFER_SIZE];

// ESP-NOW相关变量
static bool espnow_initialized = false;
static QueueHandle_t espnow_control_queue = NULL;
static TaskHandle_t espnow_cmd_task_handle = NULL;
static espnow_cmd_stats_t espnow_stats = {0};

// 编码器速度计算相关变量
static float encoder_speed_filtered = 0.0f;     // 滤波后的编码器速度
static float last_encoder_position_rad = 0.0f;  // 上次编码器位置 (弧度)
static int64_t last_speed_calc_time = 0;        // 上次速度计算时间
static float speed_filter_alpha = 0.3f;         // 低通滤波系数 (0-1, 越小越平滑)

// 位置锁定控制变量
static bool position_hold_enabled = false;      // 当前位置锁定状态
static bool last_position_hold_request = false; // 上次位置锁定请求

static rmt_channel_handle_t motor_chan = NULL;
static rmt_encoder_handle_t accel_motor_encoder = NULL;
static rmt_encoder_handle_t uniform_motor_encoder = NULL;
static rmt_encoder_handle_t decel_motor_encoder = NULL;

// I2C和位置传感器
static i2c_master_bus_handle_t i2c_bus_handle = NULL;
static mt6701_t angle_sensor;

static stepper_motor_config_t motor_config = {
    .accel_steps = 500,
    .uniform_steps = 11000,
    .decel_steps = 500,
    .uniform_speed_hz = 2000,
    .start_freq_hz = 1000,
    .end_freq_hz = 1500,
    .direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE,
    .is_running = false,
    .total_steps_done = 0,
    .mode = CONTROL_MODE_OPEN_LOOP,
    .continuous_mode = false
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
    .max_frequency = MAX_POSITION_FREQUENCY,
    .first_read = true
};

static continuous_control_t continuous_control = {
    .is_running = false,
    .target_speed_rads = 0.0f,
    .current_speed_rads = 0.0f,
    .target_freq_hz = 0,
    .current_freq_hz = 0,
    .target_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE,
    .current_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE,
    .speed_changed = false,
    .direction_changed = false,
    .accel_step_hz = 1500,      // 每100ms增加1500Hz
    .decel_step_hz = 2500       // 每100ms减少2500Hz (减速更快)
};

/**
 * @brief Hz转换为rad/s
 */
static float hz_to_rads(uint32_t freq_hz)
{
    return (float)freq_hz * 2.0f * M_PI / (float)STEPS_PER_REVOLUTION;
}

/**
 * @brief rad/s转换为Hz
 */
static uint32_t rads_to_hz(float speed_rads)
{
    return (uint32_t)(speed_rads * (float)STEPS_PER_REVOLUTION / (2.0f * M_PI));
}

/**
 * @brief 步数转换为弧度
 */
static float steps_to_rads(int32_t steps)
{
    return (float)steps * 2.0f * M_PI / (float)STEPS_PER_REVOLUTION;
}

/**
 * @brief 弧度转换为步数
 */
static int32_t rads_to_steps(float rads)
{
    return (int32_t)(rads * (float)STEPS_PER_REVOLUTION / (2.0f * M_PI));
}

/**
 * @brief ESP-NOW接收回调函数 - 优化版本，提高实时性
 */
static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    // 更新统计计数
    espnow_stats.total_received++;
    espnow_stats.last_cmd_timestamp = (uint32_t)(esp_timer_get_time() / 1000);
    
    if (len == sizeof(espnow_control_cmd_t)) {
        espnow_control_cmd_t cmd;
        memcpy(&cmd, data, sizeof(cmd));
        
        // 发送到控制命令队列 - 使用非阻塞方式以保证回调快速返回
        if (espnow_control_queue != NULL) {
            BaseType_t result = xQueueSendFromISR(espnow_control_queue, &cmd, NULL);
            if (result == pdPASS) {
                // 更新队列使用峰值统计
                UBaseType_t queue_count = uxQueueMessagesWaitingFromISR(espnow_control_queue);
                if (queue_count > espnow_stats.queue_usage_peak) {
                    espnow_stats.queue_usage_peak = (uint8_t)queue_count;
                }
            } else {
                // 队列满，记录丢弃
                espnow_stats.queue_full_drops++;
            }
        }
    } else {
        // 数据长度错误也算作处理错误
        espnow_stats.processing_errors++;
    }
}

/**
 * @brief ESP-NOW发送回调函数
 */
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    if (status != ESP_NOW_SEND_SUCCESS) {
        ESP_LOGW(TAG, "ESP-NOW发送失败");
    }
}

/**
 * @brief 初始化ESP-NOW
 */
static esp_err_t init_espnow(void)
{
    ESP_LOGI(TAG, "初始化ESP-NOW...");
    
    // 初始化NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // 初始化网络接口
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    // 初始化WiFi
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(ESPNOW_WIFI_MODE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    
    // 初始化ESP-NOW
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    
    // 添加控制端MAC地址
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(esp_now_peer_info_t));
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = ESPNOW_WIFI_IF;
    peer.encrypt = false;
    memcpy(peer.peer_addr, controller_mac, 6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    
    // 创建控制命令队列 - 增加队列大小以提高实时性
    espnow_control_queue = xQueueCreate(ESPNOW_CONTROL_QUEUE_SIZE, sizeof(espnow_control_cmd_t));
    if (espnow_control_queue == NULL) {
        ESP_LOGE(TAG, "创建ESP-NOW控制队列失败");
        return ESP_FAIL;
    }
    
    // 初始化统计数据
    memset(&espnow_stats, 0, sizeof(espnow_stats));
    
    espnow_initialized = true;
    ESP_LOGI(TAG, "ESP-NOW初始化完成，队列大小: %d", ESPNOW_CONTROL_QUEUE_SIZE);
    return ESP_OK;
}

/**
 * @brief 发送ESP-NOW反馈数据
 */
static esp_err_t send_espnow_feedback(const espnow_feedback_t *feedback)
{
    if (!espnow_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    esp_err_t ret = esp_now_send(controller_mac, (uint8_t*)feedback, sizeof(espnow_feedback_t));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ESP-NOW发送反馈失败: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief 计算编码器速度（带低通滤波）
 */
static void calculate_encoder_speed(float current_position_rad)
{
    int64_t current_time = esp_timer_get_time();
    
    if (last_speed_calc_time > 0) {
        float dt = (current_time - last_speed_calc_time) / 1000000.0f; // 转换为秒
        
        if (dt > 0.001f) { // 避免除零，最小时间间隔1ms
            float raw_speed = (current_position_rad - last_encoder_position_rad) / dt;
            
            // 低通滤波: filtered = α * raw + (1-α) * filtered_prev
            encoder_speed_filtered = speed_filter_alpha * raw_speed + 
                                   (1.0f - speed_filter_alpha) * encoder_speed_filtered;
        }
    }
    
    last_encoder_position_rad = current_position_rad;
    last_speed_calc_time = current_time;
}

/**
 * @brief 处理ESP-NOW控制命令
 */
static void process_espnow_command(const espnow_control_cmd_t *cmd)
{
    ESP_LOGI(TAG, "处理ESP-NOW命令: 模式=%d", cmd->mode);
    
    switch (cmd->mode) {
        case CONTROL_MODE_OPEN_LOOP:
            // 切换到开环模式
            motor_config.mode = CONTROL_MODE_OPEN_LOOP;
            closed_loop.enabled = false;
            position_control.position_mode = false;
            motor_config.continuous_mode = false;
            
            // 计算相对移动步数
            if (fabs(cmd->target_angle_rad) > 0.001f) { // 最小移动角度限制
                uint32_t move_steps = (uint32_t)fabs(rads_to_steps(cmd->target_angle_rad));
                
                // 限制单次移动步数
                if (move_steps > 320000) { // 50圈限制
                    move_steps = 320000;
                    ESP_LOGW(TAG, "ESP-NOW开环移动步数超限，限制为320000步");
                }
                
                // 设置运动参数
                motor_config.uniform_steps = move_steps;
                
                // 设置位置锁定状态
                position_hold_enabled = cmd->hold_position;
                last_position_hold_request = cmd->hold_position;
                
                // 设置速度
                if (cmd->max_speed_rads > 0.1f) {
                    uint32_t speed_hz = rads_to_hz(cmd->max_speed_rads);
                    if (speed_hz < 100) speed_hz = 100;
                    if (speed_hz > MAX_FREQUENCY) speed_hz = MAX_FREQUENCY;
                    motor_config.uniform_speed_hz = speed_hz;
                } else {
                    motor_config.uniform_speed_hz = 2000; // 默认速度
                }
                
                // 根据目标角度正负确定方向
                if (cmd->target_angle_rad > 0) {
                    motor_config.direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
                } else {
                    motor_config.direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
                }
                
                // 启动开环运动
                if (!motor_config.is_running) {
                    motor_config.is_running = true;
                    // 启用驱动器
                    gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                    
                    ESP_LOGI(TAG, "ESP-NOW开环模式启动: 移动%.2f° (%lu步), 速度%.2f rad/s (%lu Hz), 方向%s", 
                             cmd->target_angle_rad * 180.0f / M_PI, move_steps,
                             cmd->max_speed_rads, motor_config.uniform_speed_hz,
                             motor_config.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                } else {
                    ESP_LOGW(TAG, "ESP-NOW开环模式: 电机正在运行，忽略新命令");
                }
            } else {
                ESP_LOGW(TAG, "ESP-NOW开环模式: 移动角度过小，忽略命令");
            }
            break;
            
        case CONTROL_MODE_CLOSED_LOOP:
            // 切换到闭环模式
            motor_config.mode = CONTROL_MODE_CLOSED_LOOP;
            closed_loop.enabled = true;
            position_control.position_mode = true;
            motor_config.continuous_mode = false;
            
            // 设置目标位置 (弧度转角度)
            position_control.target_angle = cmd->target_angle_rad * 180.0f / M_PI;
            int32_t target_pos = rads_to_steps(cmd->target_angle_rad);
            position_control.target_position = target_pos;
            closed_loop.target_position = target_pos;
            
            // 设置最大速度
            if (cmd->max_speed_rads > 0.1f) {
                uint32_t max_freq = rads_to_hz(cmd->max_speed_rads);
                if (max_freq > MAX_POSITION_FREQUENCY) {
                    max_freq = MAX_POSITION_FREQUENCY;
                }
                position_control.max_frequency = max_freq;
            }
            
            // 设置位置锁定状态
            position_hold_enabled = cmd->hold_position;
            last_position_hold_request = cmd->hold_position;
            
            // 重置控制状态
            closed_loop.position_reached = false;
            position_control.position_reached = false;
            position_control.last_error = 0.0f;
            position_control.last_last_error = 0.0f;
            
            ESP_LOGI(TAG, "ESP-NOW闭环模式: 目标=%.2f° (%.4f rad), 最大速度=%.2f rad/s", 
                     position_control.target_angle, cmd->target_angle_rad, cmd->max_speed_rads);
            break;
            
        case CONTROL_MODE_CONTINUOUS:
            // 切换到连续转动模式
            motor_config.mode = CONTROL_MODE_CONTINUOUS;
            closed_loop.enabled = false;
            position_control.position_mode = false;
            motor_config.continuous_mode = true;
            
            // 设置连续转动速度
            float max_speed_rads = hz_to_rads(MAX_FREQUENCY);
            if (fabs(cmd->continuous_speed_rads) <= max_speed_rads) {
                continuous_control.target_speed_rads = cmd->continuous_speed_rads;
                continuous_control.target_freq_hz = rads_to_hz(fabs(cmd->continuous_speed_rads));
                
                // 根据速度正负确定方向
                if (cmd->continuous_speed_rads >= 0) {
                    continuous_control.target_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
                } else {
                    continuous_control.target_direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
                }
                
                // 检查是否需要切换方向
                bool direction_will_change = (continuous_control.current_direction != continuous_control.target_direction && 
                                            continuous_control.current_freq_hz > 0);
                
                continuous_control.speed_changed = true;
                if (direction_will_change) {
                    continuous_control.direction_changed = true;
                }
                
                // 处理启动和停止逻辑
                if (fabs(cmd->continuous_speed_rads) > 0.01f) {
                    // 启动或更新连续转动
                    if (!motor_config.is_running) {
                        // 首次启动
                        motor_config.is_running = true;
                        continuous_control.is_running = true;
                        continuous_control.current_freq_hz = 0; // 从0开始加速
                        continuous_control.current_speed_rads = 0.0f;
                        continuous_control.current_direction = continuous_control.target_direction;
                        
                        // 启用驱动器
                        gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                        ESP_LOGI(TAG, "ESP-NOW连续模式启动: 速度=%.2f rad/s, 方向=%s", 
                                 cmd->continuous_speed_rads,
                                 continuous_control.target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                    } else {
                        // 运行中更新速度
                        continuous_control.is_running = true;
                        ESP_LOGI(TAG, "ESP-NOW连续模式更新: 速度=%.2f rad/s, 方向=%s", 
                                 cmd->continuous_speed_rads,
                                 continuous_control.target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                    }
                } else {
                    // 停止连续转动 (速度为0或接近0)
                    continuous_control.is_running = false;
                    continuous_control.target_freq_hz = 0;
                    continuous_control.target_speed_rads = 0.0f;
                    continuous_control.speed_changed = true; // 触发减速停止
                    ESP_LOGI(TAG, "ESP-NOW连续模式停止指令");
                }
            } else {
                ESP_LOGW(TAG, "ESP-NOW连续模式速度超限: %.2f rad/s, 最大: ±%.2f rad/s", 
                         cmd->continuous_speed_rads, max_speed_rads);
            }
            break;
            
        default:
            ESP_LOGW(TAG, "ESP-NOW未知控制模式: %d", cmd->mode);
            break;
    }
}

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
        float speed_input = atof(params);
        
                if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            // 连续转动模式：输入为rad/s，支持正负值（正数正转，负数反转）
            float max_speed_rads = hz_to_rads(MAX_FREQUENCY);
            if (fabs(speed_input) >= 0.1f && fabs(speed_input) <= max_speed_rads) { // 限制在±0.1到±max_speed rad/s
                uint32_t target_freq_hz = rads_to_hz(fabs(speed_input)); // 频率取绝对值
                uint8_t target_direction;
                
                // 根据速度正负确定方向
                if (speed_input >= 0) {
                    target_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
                } else {
                    target_direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
                }
                
                // 检查是否需要切换方向
                bool direction_will_change = (continuous_control.current_direction != target_direction && 
                                            continuous_control.current_freq_hz > 0);
                
                continuous_control.target_speed_rads = speed_input; // 保持原始的正负值
                continuous_control.target_freq_hz = target_freq_hz;
                continuous_control.target_direction = target_direction;
                continuous_control.speed_changed = true;
                
                if (direction_will_change) {
                    continuous_control.direction_changed = true;
                }
                
                snprintf(tx_buffer, BUFFER_SIZE, 
                         "连续模式设置目标速度: %.2f rad/s (%lu Hz, %s)%s\n", 
                         speed_input, target_freq_hz,
                         target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "正转" : "反转",
                         direction_will_change ? " [需要换向]" : "");
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "连续模式设置目标速度: %.2f rad/s (%lu Hz, %s)", 
                         speed_input, target_freq_hz,
                         target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
            } else {
                snprintf(tx_buffer, BUFFER_SIZE, 
                         "连续模式速度无效，范围: ±0.1 到 ±%.1f rad/s\n"
                         "正数为正转(CW)，负数为反转(CCW)\n", max_speed_rads);
                send_usb_feedback(tx_buffer);
            }
        } else {
            // 开环/闭环模式：输入为Hz
            uint32_t speed = (uint32_t)speed_input;
            if (speed >= 100 && speed <= 32000) {
                motor_config.uniform_speed_hz = speed;
                float speed_rads = hz_to_rads(speed);
                snprintf(tx_buffer, BUFFER_SIZE, "设置速度为: %lu Hz (%.2f rad/s)\n", speed, speed_rads);
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "设置速度为: %lu Hz (%.2f rad/s)", speed, speed_rads);
            } else {
                send_usb_feedback("速度设置无效，范围: 100-32000 Hz\n");
            }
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
        uint8_t new_direction;
        if (strcmp(params, "CW") == 0) {
            new_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
        } else if (strcmp(params, "CCW") == 0) {
            new_direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
        } else {
            send_usb_feedback("方向参数无效，使用: CW 或 CCW\n");
            return;
        }
        
        if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            // 连续转动模式：建议使用速度正负值控制方向
            send_usb_feedback("连续转动模式建议使用速度正负值控制方向:\n"
                             "  SET_SPEED 5.0   (正转5.0 rad/s)\n"
                             "  SET_SPEED -5.0  (反转5.0 rad/s)\n"
                             "这样更直观且避免方向切换延迟\n");
        } else {
            // 开环/闭环模式：直接设置
            motor_config.direction = new_direction;
            snprintf(tx_buffer, BUFFER_SIZE, "设置方向为: %s\n", 
                     new_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "顺时针" : "逆时针");
            send_usb_feedback(tx_buffer);
            ESP_LOGI(TAG, "设置方向为%s", 
                     new_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "顺时针" : "逆时针");
        }
    }
    else if (strcmp(cmd, "GET_STATUS") == 0) {
        // 获取当前驱动器状态
        int driver_enabled = gpio_get_level(STEP_MOTOR_GPIO_EN) == STEP_MOTOR_ENABLE_LEVEL;
        
        // 获取当前控制模式字符串
        const char* mode_str;
        switch (motor_config.mode) {
            case CONTROL_MODE_OPEN_LOOP:
                mode_str = "开环控制";
                break;
            case CONTROL_MODE_CLOSED_LOOP:
                mode_str = "闭环控制";
                break;
            case CONTROL_MODE_CONTINUOUS:
                mode_str = "连续转动";
                break;
            default:
                mode_str = "未知";
                break;
        }
        
        snprintf(tx_buffer, BUFFER_SIZE, 
                "=== 步进电机状态 ===\n"
                "控制模式: %s\n"
                "运行状态: %s\n"
                "驱动器状态: %s\n"
                "位置锁定: %s\n"
                "方向: %s\n"
                "匀速频率: %lu Hz\n"
                "加速步数: %lu\n"
                "匀速步数: %lu\n"
                "减速步数: %lu\n"
                "总完成步数: %lu\n"
                "系统运行时间: %lld ms\n"
                "===================\n",
                mode_str,
                motor_config.is_running ? "运行中" : "停止",
                driver_enabled ? "启用" : "关闭",
                position_hold_enabled ? "启用" : "关闭",
                motor_config.direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "顺时针" : "逆时针",
                motor_config.uniform_speed_hz,
                motor_config.accel_steps,
                motor_config.uniform_steps,
                motor_config.decel_steps,
                motor_config.total_steps_done,
                esp_timer_get_time() / 1000);
        
        // 连续转动模式的额外信息
        if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            // 计算带符号的当前速度显示
            float signed_current_speed = continuous_control.current_speed_rads;
            if (continuous_control.current_direction == STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE) {
                signed_current_speed = -signed_current_speed;
            }
            
            snprintf(tx_buffer + strlen(tx_buffer), BUFFER_SIZE - strlen(tx_buffer),
                    "\n=== 连续转动状态 ===\n"
                    "当前速度: %.2f rad/s (%lu Hz, %s)\n"
                    "目标速度: %.2f rad/s (%lu Hz, %s)\n"
                    "加速度: %lu Hz/100ms\n"
                    "减速度: %lu Hz/100ms\n"
                    "速度调整中: %s\n"
                    "方向切换中: %s\n"
                    "说明: 正数=正转(CW)，负数=反转(CCW)\n"
                    "====================\n",
                    signed_current_speed, continuous_control.current_freq_hz,
                    continuous_control.current_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "正转" : "反转",
                    continuous_control.target_speed_rads, continuous_control.target_freq_hz,
                    continuous_control.target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "正转" : "反转",
                    continuous_control.accel_step_hz,
                    continuous_control.decel_step_hz,
                    continuous_control.speed_changed ? "是" : "否",
                    continuous_control.direction_changed ? "是" : "否");
        }
        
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
            motor_config.continuous_mode = false;
            send_usb_feedback("切换到开环控制模式\n");
            ESP_LOGI(TAG, "切换到开环控制模式");
        } else if (strcmp(params, "CLOSED") == 0) {
            motor_config.mode = CONTROL_MODE_CLOSED_LOOP;
            closed_loop.enabled = true;
            position_control.position_mode = true;
            motor_config.continuous_mode = false;
            // 初始化当前位置为目标位置，避免大误差
            closed_loop.target_position = closed_loop.current_position;
            position_control.target_position = position_control.current_position;
            send_usb_feedback("切换到闭环控制模式\n");
            ESP_LOGI(TAG, "切换到闭环控制模式");
        } else if (strcmp(params, "CONTINUOUS") == 0) {
            motor_config.mode = CONTROL_MODE_CONTINUOUS;
            closed_loop.enabled = false;
            position_control.position_mode = false;
            motor_config.continuous_mode = true;
            send_usb_feedback("切换到连续匀速转动模式\n");
            ESP_LOGI(TAG, "切换到连续匀速转动模式");
        } else {
            send_usb_feedback("控制模式参数无效，使用: OPEN 或 CLOSED 或 CONTINUOUS\n");
        }
    }
    else if (strcmp(cmd, "MOVE_TO") == 0) {
        if (motor_config.mode == CONTROL_MODE_CLOSED_LOOP) {
            float target_angle = atof(params);
            if (target_angle >= -36000.0f && target_angle <= 36000.0f) { // 允许±100圈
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
    else if (strcmp(cmd, "GET_LIMITS") == 0) {
        float max_continuous_speed = hz_to_rads(MAX_FREQUENCY);
        snprintf(tx_buffer, BUFFER_SIZE, 
                "=== 系统限制参数 ===\n"
                "最大频率: %d Hz\n"
                "连续模式最大速度: %.2f rad/s\n"
                "每圈步数: %d 步\n"
                "位置容差: %d 步\n"
                "最大位置误差: %d 步\n"
                "速度转换公式:\n"
                "  rad/s = Hz × 2π / %d\n"
                "  Hz = rad/s × %d / 2π\n"
                "==================\n",
                MAX_FREQUENCY,
                max_continuous_speed,
                STEPS_PER_REVOLUTION,
                POSITION_TOLERANCE,
                MAX_POSITION_ERROR,
                STEPS_PER_REVOLUTION,
                STEPS_PER_REVOLUTION);
        send_usb_feedback(tx_buffer);
    }
    else if (strcmp(cmd, "START_CONTINUOUS") == 0) {
        if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            if (!motor_config.is_running) {
                motor_config.is_running = true;
                continuous_control.is_running = true;
                
                // 初始化连续转动参数
                if (continuous_control.target_speed_rads == 0.0f) {
                    float default_speed = hz_to_rads(motor_config.uniform_speed_hz);
                    // 检查默认速度是否超过限制
                    if (motor_config.uniform_speed_hz > MAX_FREQUENCY) {
                        default_speed = hz_to_rads(MAX_FREQUENCY);
                        motor_config.uniform_speed_hz = MAX_FREQUENCY;
                    }
                    continuous_control.target_speed_rads = default_speed;
                }
                continuous_control.target_freq_hz = rads_to_hz(fabs(continuous_control.target_speed_rads));
                continuous_control.current_freq_hz = 0; // 从0开始加速
                continuous_control.current_speed_rads = 0.0f;
                
                // 根据目标速度正负确定初始方向
                if (continuous_control.target_speed_rads >= 0) {
                    continuous_control.target_direction = STEP_MOTOR_SPIN_DIR_CLOCKWISE;
                } else {
                    continuous_control.target_direction = STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE;
                }
                continuous_control.current_direction = continuous_control.target_direction;
                
                continuous_control.speed_changed = true; // 触发初始加速
                continuous_control.direction_changed = false;
                
    
                
                // 启用驱动器
                gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                
                snprintf(tx_buffer, BUFFER_SIZE, "连续转动模式启动: 目标速度 %.2f rad/s (%lu Hz, %s)\n", 
                         continuous_control.target_speed_rads, continuous_control.target_freq_hz,
                         continuous_control.target_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "正转" : "反转");
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "连续转动模式启动，加速参数: %lu Hz/100ms", continuous_control.accel_step_hz);
            } else {
                send_usb_feedback("连续转动模式已在运行中\n");
                // 不要重新设置speed_changed，避免重复触发加速
            }
        } else {
            send_usb_feedback("请先切换到连续转动模式 (SET_MODE CONTINUOUS)\n");
        }
    }
    else if (strcmp(cmd, "STOP_CONTINUOUS") == 0) {
        if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            if (motor_config.is_running) {
                motor_config.is_running = false;
                continuous_control.is_running = false;
                continuous_control.target_freq_hz = 0;
                continuous_control.target_speed_rads = 0.0f;
                continuous_control.speed_changed = true; // 触发减速停止
                
                snprintf(tx_buffer, BUFFER_SIZE, "连续转动模式停止指令已发送，正在减速停止...\n");
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "连续转动模式停止指令");
            } else {
                send_usb_feedback("连续转动模式已经停止\n");
            }
        } else {
            send_usb_feedback("当前不在连续转动模式\n");
        }
    }
    else if (strcmp(cmd, "SET_ACCEL") == 0) {
        if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
            float accel_input = atof(params);
            if (accel_input >= 0.1f && accel_input <= 20.0f) { // 0.1-20 rad/s²
                uint32_t accel_hz = rads_to_hz(accel_input) / 10; // 转换为Hz/100ms
                if (accel_hz < 50) accel_hz = 50; // 最小50Hz/100ms
                
                continuous_control.accel_step_hz = accel_hz;
                continuous_control.decel_step_hz = accel_hz * 2; // 减速是加速的2倍
                
                // 计算加速时间估算
                uint32_t target_freq = continuous_control.target_freq_hz;
                float accel_time = target_freq > 0 ? (float)target_freq / (float)accel_hz * 0.1f : 0;
                
                snprintf(tx_buffer, BUFFER_SIZE, 
                         "连续模式设置加速度: %.2f rad/s² (%lu Hz/100ms)\n"
                         "预计加速时间: %.1f秒 (到达%.2f rad/s)\n", 
                         accel_input, accel_hz, accel_time, continuous_control.target_speed_rads);
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "连续模式设置加速度: %.2f rad/s² (%lu Hz/100ms)", accel_input, accel_hz);
            } else {
                send_usb_feedback("加速度无效，范围: 0.1-20.0 rad/s²\n");
            }
        } else {
            send_usb_feedback("请先切换到连续转动模式 (SET_MODE CONTINUOUS)\n");
        }
    }
    else if (strcmp(cmd, "GET_ESPNOW_STATUS") == 0) {
        // 实时计算队列使用情况
        UBaseType_t current_queue_count = 0;
        if (espnow_control_queue != NULL) {
            current_queue_count = uxQueueMessagesWaiting(espnow_control_queue);
        }
        
        snprintf(tx_buffer, BUFFER_SIZE, 
                "=== ESP-NOW通信状态 (优化版) ===\n"
                "ESP-NOW初始化状态: %s\n"
                "控制端MAC地址: %02X:%02X:%02X:%02X:%02X:%02X\n"
                "反馈频率: %d Hz\n"
                "编码器速度滤波系数: %.2f\n"
                "当前编码器速度: %.3f rad/s (滤波后)\n"
                "位置锁定状态: %s\n"
                "上次速度计算时间: %lld μs\n"
                "\n=== 实时性优化统计 ===\n"
                "控制命令队列大小: %d\n"
                "当前队列使用: %u / %d\n"
                "队列使用峰值: %d\n"
                "总接收命令数: %lu\n"
                "总处理命令数: %lu\n"
                "队列满丢弃数: %lu\n"
                "处理错误数: %lu\n"
                "最后命令时间: %lu ms\n"
                "命令处理延迟: %s\n"
                "专用任务优先级: 10 (高优先级)\n"
                "命令处理周期: %d ms\n"
                "\n=== ESP-NOW数据结构 ===\n"
                "控制命令大小: %d 字节\n"
                "反馈数据大小: %d 字节\n"
                "===========================\n",
                espnow_initialized ? "已初始化" : "未初始化",
                controller_mac[0], controller_mac[1], controller_mac[2],
                controller_mac[3], controller_mac[4], controller_mac[5],
                FEEDBACK_RATE_HZ,
                speed_filter_alpha,
                encoder_speed_filtered,
                position_hold_enabled ? "启用" : "关闭",
                last_speed_calc_time,
                ESPNOW_CONTROL_QUEUE_SIZE,
                current_queue_count, ESPNOW_CONTROL_QUEUE_SIZE,
                espnow_stats.queue_usage_peak,
                espnow_stats.total_received,
                espnow_stats.total_processed,
                espnow_stats.queue_full_drops,
                espnow_stats.processing_errors,
                espnow_stats.last_cmd_timestamp,
                (espnow_stats.total_received > espnow_stats.total_processed) ? "存在延迟" : "实时处理",
                ESPNOW_CMD_TIMEOUT_MS,
                sizeof(espnow_control_cmd_t),
                sizeof(espnow_feedback_t));
        send_usb_feedback(tx_buffer);
    }
    else if (strcmp(cmd, "SET_HOLD_POS") == 0) {
        if (strcmp(params, "ON") == 0 || strcmp(params, "1") == 0) {
            position_hold_enabled = true;
            last_position_hold_request = true;
            // 如果当前不在运行状态，启用驱动器进行位置锁定
            if (!motor_config.is_running && !closed_loop.is_running) {
                gpio_set_level(STEP_MOTOR_GPIO_EN, STEP_MOTOR_ENABLE_LEVEL);
                send_usb_feedback("位置锁定已启用，驱动器已启用进行位置保持\n");
                ESP_LOGI(TAG, "位置锁定已启用，驱动器已启用");
            } else {
                send_usb_feedback("位置锁定已启用，将在运动完成后生效\n");
                ESP_LOGI(TAG, "位置锁定已启用");
            }
        } else if (strcmp(params, "OFF") == 0 || strcmp(params, "0") == 0) {
            position_hold_enabled = false;
            last_position_hold_request = false;
            // 如果当前不在运行状态，关闭驱动器
            if (!motor_config.is_running && !closed_loop.is_running) {
                gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                send_usb_feedback("位置锁定已关闭，驱动器已关闭\n");
                ESP_LOGI(TAG, "位置锁定已关闭，驱动器已关闭");
            } else {
                send_usb_feedback("位置锁定已关闭，将在运动完成后生效\n");
                ESP_LOGI(TAG, "位置锁定已关闭");
            }
        } else {
            send_usb_feedback("位置锁定参数无效，使用: ON/OFF 或 1/0\n");
        }
    }
    else if (strcmp(cmd, "RESET_ESPNOW_STATS") == 0) {
        // 重置ESP-NOW统计数据
        memset(&espnow_stats, 0, sizeof(espnow_stats));
        send_usb_feedback("ESP-NOW统计数据已重置\n");
        ESP_LOGI(TAG, "ESP-NOW统计数据已重置");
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
    
    gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);

    while (1) {
        // 处理命令队列
        if (xQueueReceive(cmd_queue, &cmd, pdMS_TO_TICKS(10)) == pdPASS) {
            process_motor_command(cmd.cmd, cmd.params);
        }
        
        // 注意：ESP-NOW控制命令现在由专门的高优先级任务处理，无需在此处理
        
        // 开环模式：传统的步数控制
        if (motor_config.mode == CONTROL_MODE_OPEN_LOOP && motor_config.is_running) {
            rmt_transmit_config_t tx_config = {
                .loop_count = 0,
            };
            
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
            
            // 根据位置锁定状态决定是否关闭驱动器
            if (position_hold_enabled) {
                snprintf(tx_buffer, BUFFER_SIZE, "开环运动完成，位置锁定模式：驱动器保持启用\n");
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "开环运动完成，位置锁定模式：驱动器保持启用");
            } else {
                // 关闭驱动器
                gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                snprintf(tx_buffer, BUFFER_SIZE, "开环运动完成，正常模式：驱动器已关闭\n");
                send_usb_feedback(tx_buffer);
                ESP_LOGI(TAG, "开环运动完成，正常模式：驱动器已关闭");
            }
        }
        // 连续转动模式：不限步数的匀速转动，支持平滑加减速
        else if (motor_config.mode == CONTROL_MODE_CONTINUOUS && 
                 (continuous_control.is_running || continuous_control.current_freq_hz > 0)) {
            
            // 连续转动模式下的持续控制循环
            while (motor_config.mode == CONTROL_MODE_CONTINUOUS && 
                   (continuous_control.is_running || continuous_control.current_freq_hz > 0)) {
                
                // 检查命令队列，但不要因为命令而中断加减速过程
                if (xQueueReceive(cmd_queue, &cmd, pdMS_TO_TICKS(10)) == pdPASS) {
                    process_motor_command(cmd.cmd, cmd.params);
                    // 不要break，继续在循环中处理加减速
                }
                
                // 注意：ESP-NOW控制命令现在由专门的高优先级任务处理
                // 如果模式被ESP-NOW命令切换，会在process_espnow_command中改变motor_config.mode
                if (motor_config.mode != CONTROL_MODE_CONTINUOUS) {
                    ESP_LOGI(TAG, "连续转动模式被切换，退出循环");
                    break;
                }
                
                                 // 持续处理加减速逻辑
                 if (continuous_control.speed_changed || continuous_control.direction_changed) {
                     bool need_speed_update = false;
                     bool is_direction_switching = false; // 标记是否正在方向切换
                     
                     // 处理方向切换：先减速到0，然后切换方向，再加速
                     if (continuous_control.direction_changed && continuous_control.current_freq_hz > 0) {
                         is_direction_switching = true; // 正在方向切换过程中
                         // 减速到0以切换方向
                         if (continuous_control.current_freq_hz > continuous_control.decel_step_hz) {
                             continuous_control.current_freq_hz -= continuous_control.decel_step_hz;
                         } else {
                             continuous_control.current_freq_hz = 0;
                             // 切换方向
                             continuous_control.current_direction = continuous_control.target_direction;
                             continuous_control.direction_changed = false;
                             continuous_control.speed_changed = true; // 切换完成后需要加速到目标速度
                             ESP_LOGI(TAG, "方向切换完成: %s，准备加速到目标速度", 
                                      continuous_control.current_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                         }
                         need_speed_update = true;
                     } else {
                         // 普通速度调整
                         uint32_t target_freq = continuous_control.is_running ? continuous_control.target_freq_hz : 0;
                         
                         if (continuous_control.current_freq_hz < target_freq) {
                             // 加速
                             uint32_t speed_diff = target_freq - continuous_control.current_freq_hz;
                             if (speed_diff > continuous_control.accel_step_hz) {
                                 continuous_control.current_freq_hz += continuous_control.accel_step_hz;
                             } else {
                                 continuous_control.current_freq_hz = target_freq;
                                 continuous_control.speed_changed = false;
                                 ESP_LOGI(TAG, "加速完成，到达目标速度: %.2f rad/s (%lu Hz)", 
                                          continuous_control.target_speed_rads, continuous_control.current_freq_hz);
                             }
                             need_speed_update = true;
                         } else if (continuous_control.current_freq_hz > target_freq) {
                             // 减速
                             uint32_t speed_diff = continuous_control.current_freq_hz - target_freq;
                             if (speed_diff > continuous_control.decel_step_hz) {
                                 continuous_control.current_freq_hz -= continuous_control.decel_step_hz;
                             } else {
                                 continuous_control.current_freq_hz = target_freq;
                                 continuous_control.speed_changed = false;
                                 if (target_freq == 0) {
                                     ESP_LOGI(TAG, "减速完成，电机停止");
                                 } else {
                                     ESP_LOGI(TAG, "减速完成，到达目标速度: %.2f rad/s (%lu Hz)", 
                                              continuous_control.target_speed_rads, continuous_control.current_freq_hz);
                                 }
                             }
                             need_speed_update = true;
                         }
                     }
                     
                     // 更新当前速度并重启RMT
                     if (need_speed_update) {
                         continuous_control.current_speed_rads = hz_to_rads(continuous_control.current_freq_hz);
                         
                         // 停止当前传输并重新启动
                         rmt_disable(motor_chan);
                         rmt_enable(motor_chan);
                         
                         if (continuous_control.current_freq_hz > 0) {
                             // 设置方向
                             gpio_set_level(STEP_MOTOR_GPIO_DIR, continuous_control.current_direction);
                             
                             // 启动新的频率输出
                             rmt_transmit_config_t tx_config = { .loop_count = -1 };
                             ESP_ERROR_CHECK(rmt_transmit(motor_chan, uniform_motor_encoder, 
                                            &continuous_control.current_freq_hz, sizeof(continuous_control.current_freq_hz), &tx_config));
                             
                             ESP_LOGI(TAG, "连续转动更新: %.2f rad/s (%lu Hz), %s", 
                                      continuous_control.current_speed_rads, continuous_control.current_freq_hz,
                                      continuous_control.current_direction == STEP_MOTOR_SPIN_DIR_CLOCKWISE ? "CW" : "CCW");
                         } else {
                             // 仅在真正停止时关闭驱动器，方向切换时不关闭
                             if (!is_direction_switching && !continuous_control.is_running) {
                                 gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                                 send_usb_feedback("连续转动已停止，驱动器已关闭\n");
                                 ESP_LOGI(TAG, "连续转动完全停止");
                                 
                                 // 完全停止后重置motor_config.is_running状态
                                 motor_config.is_running = false;
                             } else if (is_direction_switching) {
                                 ESP_LOGI(TAG, "方向切换中，暂时停止脉冲输出，驱动器保持启用");
                             }
                         }
                     }
                 }
                
                // 更新步数统计（估算值）
                if (continuous_control.current_freq_hz > 0) {
                    motor_config.total_steps_done += continuous_control.current_freq_hz / 10; // 每100ms增加频率/10的步数
                }
                
                vTaskDelay(pdMS_TO_TICKS(100)); // 100ms调整周期
            }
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
                          "支持ESP-NOW无线控制和反馈 (20Hz反馈频率)\n"
                          "ESP-NOW实时性优化: 高优先级专用任务，大容量队列，统计监控\n"
                          "控制端MAC: 48:27:e2:e3:9a:bc\n"
                          "模式控制:\n"
                          "  SET_MODE <OPEN/CLOSED/CONTINUOUS> - 切换开环/闭环/连续转动模式\n"
                          "开环控制命令:\n"
                          "  START                - 开始运行步进电机\n"
                          "  STOP                 - 停止步进电机\n"
                          "  SET_SPEED <频率>     - 设置匀速频率 (100-32000 Hz)\n"
                          "  SET_STEPS <步数>     - 设置匀速步数 (1-640000)\n"
                          "  SET_DIR <方向>       - 设置方向 (CW/CCW)\n"
                          "连续转动控制命令 (不使用编码器，支持动态调整):\n"
                          "  START_CONTINUOUS     - 开始连续匀速转动\n"
                          "  STOP_CONTINUOUS      - 停止连续转动 (平滑减速)\n"
                          "  SET_SPEED <速度>     - 设置转动速度 (±0.1到±50.0 rad/s，正数正转，负数反转)\n"
                          "  SET_DIR <方向>       - 设置转动方向 (建议用速度正负值代替)\n"
                          "  SET_ACCEL <加速度>   - 设置加减速参数 (0.1-20.0 rad/s²)\n"
                          "简化闭环控制命令:\n"
                          "  MOVE_TO <角度>       - 直接PID控制到目标角度 \n"
                          "  ZERO_POS             - 将当前位置设为零位 (快速校准)\n"
                          "  SET_CURRENT_POS <角度> - 设置当前位置校准\n"
                          "  SET_PID <Kp> <Ki> <Kd> - 设置PID参数 (Kp影响响应速度)\n"
                          "通用命令:\n"
                          "  READ_POS             - 读取当前位置\n"
                          "  GET_STATUS           - 获取系统状态\n"
                          "  GET_POS_STATUS       - 获取位置控制状态\n"
                          "  GET_LIMITS           - 查看系统限制参数\n"
                          "  GET_ESPNOW_STATUS    - 查看ESP-NOW通信状态和实时性统计\n"
                          "  SET_HOLD_POS <ON/OFF> - 设置位置锁定模式 (ON=启用，OFF=关闭)\n"
                          "  RESET                - 重置计数器和位置\n"
                          "  RESET_ESPNOW_STATS   - 重置ESP-NOW统计数据\n"
                          "ESP-NOW功能 (实时性优化版):\n"
                          "  自动接收控制指令 (模式、速度、目标位置)\n"
                          "  自动发送反馈数据 (理论位置/速度、编码器位置/速度)\n"
                          "  反馈频率: 20Hz，编码器速度已低通滤波\n"
                          "  实时性优化特性:\n"
                          "    - 高优先级专用命令处理任务 (优先级10)\n"
                          "    - 大容量命令队列 (20个命令)\n"
                          "    - ISR中非阻塞队列操作\n"
                          "    - 5ms高频响应周期\n"
                          "    - 完整的统计监控系统\n"
                          "  支持三种控制模式:\n"
                          "    - 开环模式 (0): 相对移动，target_angle_rad=移动角度，max_speed_rads=速度\n"
                          "    - 闭环模式 (1): 绝对位置，target_angle_rad=目标位置，max_speed_rads=最大速度\n"
                          "    - 连续模式 (2): 连续转动，continuous_speed_rads=转动速度 (正负控制方向)\n"
                          "工作原理: 位置误差 -> PID计算 -> 输出频率 -> 连续脉冲\n"
                          "使用示例:\n"
                          "  开环模式: SET_MODE OPEN -> SET_SPEED 2000 -> SET_DIR CW -> START\n"
                          "  连续模式: SET_MODE CONTINUOUS -> SET_SPEED 5.0 -> START_CONTINUOUS\n"
                          "  方向控制: SET_SPEED 5.0 (正转) 或 SET_SPEED -5.0 (反转)\n"
                          "  动态调整: (运行中) SET_SPEED 10.0 或 SET_SPEED -8.0\n"
                          "  闭环模式: SET_MODE CLOSED -> ZERO_POS -> MOVE_TO 180\n"
                          "  查看实时性: GET_ESPNOW_STATUS (查看命令处理统计)\n"
                          "建议PID: Kp=2~10, Ki=0, Kd=0 (纯P控制)\n"
                          "速度单位说明: 连续模式使用 rad/s，其他模式使用 Hz\n"
                          "实时性说明: ESP-NOW命令响应延迟通常 < 10ms\n"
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
                    
                    // 根据位置锁定状态决定是否关闭驱动器
                    if (position_hold_enabled && closed_loop.position_reached) {
                        // 位置到达且启用了位置锁定，保持驱动器启用
                        ESP_LOGI(TAG, "位置锁定模式：驱动器保持启用");
                    } else {
                        // 关闭驱动器
                        gpio_set_level(STEP_MOTOR_GPIO_EN, !STEP_MOTOR_ENABLE_LEVEL);
                        ESP_LOGI(TAG, "正常模式：驱动器已关闭");
                    }
                    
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
                
                // 计算编码器速度（带低通滤波）
                float current_encoder_position_rad = position_control.cumulative_angle * M_PI / 180.0f;
                calculate_encoder_speed(current_encoder_position_rad);
            } else {
                // 首次读取，初始化累计位置
                position_control.cumulative_angle = position_control.current_angle;
                position_control.current_position = (int32_t)(position_control.cumulative_angle * STEPS_PER_REVOLUTION / 360.0f);
                closed_loop.current_position = position_control.current_position;
                position_control.first_read = false;
                
                // 初始化编码器速度计算变量
                last_encoder_position_rad = position_control.cumulative_angle * M_PI / 180.0f;
                last_speed_calc_time = esp_timer_get_time();
                encoder_speed_filtered = 0.0f;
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
                    if (frequency > position_control.max_frequency) frequency = position_control.max_frequency;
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

/**
 * @brief ESP-NOW反馈任务
 */
static void espnow_feedback_task(void *arg)
{
    ESP_LOGI(TAG, "ESP-NOW反馈任务启动");
    
    espnow_feedback_t feedback;
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t feedback_period = pdMS_TO_TICKS(1000 / FEEDBACK_RATE_HZ); // 20Hz = 50ms
    const TickType_t safe_feedback_period = (feedback_period > 0) ? feedback_period : 1;
    
    while (1) {
        if (espnow_initialized) {
            // 准备反馈数据
            memset(&feedback, 0, sizeof(feedback));
            
            // 理论位置 (从脉冲数换算弧度)
            feedback.theoretical_position_rad = steps_to_rads(position_control.current_position);
            
            // 理论速度 (从脉冲频率换算)
            if (motor_config.mode == CONTROL_MODE_CONTINUOUS) {
                // 连续模式：当前频率换算速度，考虑方向
                feedback.theoretical_speed_rads = hz_to_rads(continuous_control.current_freq_hz);
                if (continuous_control.current_direction == STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE) {
                    feedback.theoretical_speed_rads = -feedback.theoretical_speed_rads;
                }
            } else if (motor_config.mode == CONTROL_MODE_CLOSED_LOOP) {
                // 闭环模式：PID输出频率换算速度，考虑方向
                feedback.theoretical_speed_rads = hz_to_rads(closed_loop.output_frequency);
                if (closed_loop.direction == STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE) {
                    feedback.theoretical_speed_rads = -feedback.theoretical_speed_rads;
                }
            } else if (motor_config.mode == CONTROL_MODE_OPEN_LOOP) {
                // 开环模式：匀速频率换算速度，考虑方向
                if (motor_config.is_running) {
                    feedback.theoretical_speed_rads = hz_to_rads(motor_config.uniform_speed_hz);
                    if (motor_config.direction == STEP_MOTOR_SPIN_DIR_COUNTERCLOCKWISE) {
                        feedback.theoretical_speed_rads = -feedback.theoretical_speed_rads;
                    }
                } else {
                    feedback.theoretical_speed_rads = 0.0f;
                }
            } else {
                feedback.theoretical_speed_rads = 0.0f;
            }
            
            // 编码器位置 (多圈累加弧度)
            feedback.encoder_position_rad = position_control.cumulative_angle * M_PI / 180.0f;
            
            // 编码器速度 (低通滤波后)
            feedback.encoder_speed_rads = encoder_speed_filtered;
            
            // 当前控制模式
            feedback.current_mode = motor_config.mode;
            
            // 位置到达状态
            feedback.position_reached = (motor_config.mode == CONTROL_MODE_CLOSED_LOOP) ? 
                                       closed_loop.position_reached : false;
            
            // 位置锁定状态
            feedback.position_hold_active = position_hold_enabled;
            
            // 时间戳
            feedback.timestamp = (uint32_t)(esp_timer_get_time() / 1000); // 毫秒
            
            // 发送反馈
            esp_err_t ret = send_espnow_feedback(&feedback);
            if (ret == ESP_OK) {
                ESP_LOGD(TAG, "ESP-NOW反馈发送: 理论位置=%.3f, 理论速度=%.3f, 编码器位置=%.3f, 编码器速度=%.3f", 
                         feedback.theoretical_position_rad, feedback.theoretical_speed_rads,
                         feedback.encoder_position_rad, feedback.encoder_speed_rads);
            }
        }
        
        // 精确定时，保持20Hz频率
        vTaskDelayUntil(&last_wake_time, safe_feedback_period);
    }
}

/**
 * @brief 专门的ESP-NOW命令处理任务 - 高优先级，确保实时性
 */
static void espnow_command_task(void *arg)
{
    ESP_LOGI(TAG, "ESP-NOW高优先级命令处理任务启动");
    
    espnow_control_cmd_t cmd;
    TickType_t last_wake_time = xTaskGetTickCount();
    
    // 确保延迟时间至少为1个tick，避免 xTaskDelayUntil 断言失败
    const TickType_t cmd_check_period = pdMS_TO_TICKS(ESPNOW_CMD_TIMEOUT_MS);
    const TickType_t min_delay = (cmd_check_period > 0) ? cmd_check_period : 1;
    
    ESP_LOGI(TAG, "ESP-NOW命令处理周期: %lu ticks (%d ms)", min_delay, ESPNOW_CMD_TIMEOUT_MS);
    
    while (1) {
        // 高频率检查命令队列，确保实时响应
        while (espnow_control_queue != NULL && 
               xQueueReceive(espnow_control_queue, &cmd, 0) == pdPASS) {
            
            // 更新处理统计
            espnow_stats.total_processed++;
            
            // 记录接收到的命令信息（仅在调试模式下）
            ESP_LOGD(TAG, "处理ESP-NOW控制命令: 模式=%d, 连续速度=%.2f, 目标角度=%.2f, 最大速度=%.2f", 
                     cmd.mode, cmd.continuous_speed_rads, cmd.target_angle_rad, cmd.max_speed_rads);
            
            // 处理命令
            process_espnow_command(&cmd);
            
            // 让出CPU，允许其他任务运行
            taskYIELD();
        }
        
        // 精确定时检查，保持高响应性 - 使用安全的延迟时间
        vTaskDelayUntil(&last_wake_time, min_delay);
    }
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
    
    // 初始化ESP-NOW
    esp_err_t espnow_ret = init_espnow();
    if (espnow_ret != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW初始化失败: %s", esp_err_to_name(espnow_ret));
    }
    
    // 创建任务
    xTaskCreate(usb_rx_task, "usb_rx_task", 4096, NULL, 6, &usb_rx_task_handle);
    xTaskCreate(usb_tx_task, "usb_tx_task", 4096, NULL, 4, &usb_tx_task_handle);
    xTaskCreate(open_loop_motor_task, "open_loop_motor_task", 4096, NULL, 5, &motor_control_task_handle);
    xTaskCreate(closed_loop_control_task, "closed_loop_control_task", 4096, NULL, 7, NULL);
    xTaskCreate(position_control_task, "position_control_task", 4096, NULL, 8, &position_task_handle);
    xTaskCreate(espnow_feedback_task, "espnow_feedback_task", 4096, NULL, 9, &espnow_feedback_task_handle);
    
    // 创建ESP-NOW高优先级命令处理任务 - 优先级10，确保实时性
    if (espnow_initialized) {
        xTaskCreate(espnow_command_task, "espnow_command_task", 4096, NULL, 10, &espnow_cmd_task_handle);
        ESP_LOGI(TAG, "ESP-NOW高优先级命令处理任务已创建 (优先级:10)");
    }
    
    ESP_LOGI(TAG, "所有任务创建完成，简化闭环控制系统开始运行");
    
    // 主循环监控
    while (1) {
        if (usb_rx_task_handle == NULL || usb_tx_task_handle == NULL || 
            motor_control_task_handle == NULL || position_task_handle == NULL ||
            espnow_feedback_task_handle == NULL || 
            (espnow_initialized && espnow_cmd_task_handle == NULL)) {
            ESP_LOGE(TAG, "任务异常终止，重启系统");
            esp_restart();
        }
        
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}