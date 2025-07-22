/*
 * ESP32 步进电机ESP-NOW控制端示例
 * 
 * 功能：通过ESP-NOW无线控制步进电机，支持三种控制模式
 * 
 * 硬件要求：
 * - ESP32开发板
 * - 可选：按钮用于触发不同的控制命令
 * 
 * 使用方法：
 * 1. 修改stepper_motor_mac为实际的步进电机控制器MAC地址
 * 2. 上传代码到ESP32
 * 3. 打开串口监视器查看反馈数据
 * 4. 发送串口命令或使用按钮触发控制
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// 步进电机控制器MAC地址 - 请替换为实际地址
uint8_t stepper_motor_mac[] = {0x24, 0x6f, 0x28, 0x00, 0x00, 0x00};

// ESP-NOW数据结构定义
typedef struct __attribute__((packed)) {
    uint8_t mode;                    // 控制模式 (0=开环, 1=闭环, 2=连续)
    float continuous_speed_rads;     // 连续转动速度 (rad/s)
    float target_angle_rad;          // 目标角度 (弧度)
    float max_speed_rads;            // 最大速度 (rad/s)
    bool hold_position;              // 位置锁定标志
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_control_cmd_t;

typedef struct __attribute__((packed)) {
    float theoretical_position_rad;  // 理论位置 (弧度)
    float theoretical_speed_rads;    // 理论速度 (rad/s)
    float encoder_position_rad;      // 编码器位置 (弧度)
    float encoder_speed_rads;        // 编码器速度 (rad/s)
    uint8_t current_mode;            // 当前控制模式
    bool position_reached;           // 位置到达标志
    bool position_hold_active;       // 位置锁定状态
    uint32_t timestamp;              // 时间戳 (毫秒)
} espnow_feedback_t;

// 控制变量
bool esp_now_initialized = false;
unsigned long last_command_time = 0;
int demo_step = 0;

// ESP-NOW发送回调
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        Serial.println("✓ 命令发送成功");
    } else {
        Serial.println("✗ 命令发送失败");
    }
}

// ESP-NOW接收回调 - 接收步进电机反馈
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
    if (len == sizeof(espnow_feedback_t)) {
        espnow_feedback_t feedback;
        memcpy(&feedback, incomingData, sizeof(feedback));
        
        // 打印反馈数据
        Serial.printf("[反馈] 模式:%d 理论位置:%.2f° 编码器位置:%.2f° 编码器速度:%.2f rad/s 到达:%s 锁定:%s\n",
                     feedback.current_mode,
                     feedback.theoretical_position_rad * 180.0 / PI,
                     feedback.encoder_position_rad * 180.0 / PI,
                     feedback.encoder_speed_rads,
                     feedback.position_reached ? "是" : "否",
                     feedback.position_hold_active ? "是" : "否");
    }
}

// 发送ESP-NOW控制命令
bool sendCommand(uint8_t mode, float continuous_speed, float target_angle, float max_speed, bool hold_position = false) {
    if (!esp_now_initialized) {
        Serial.println("✗ ESP-NOW未初始化");
        return false;
    }
    
    espnow_control_cmd_t cmd = {
        .mode = mode,
        .continuous_speed_rads = continuous_speed,
        .target_angle_rad = target_angle,
        .max_speed_rads = max_speed,
        .hold_position = hold_position,
        .timestamp = millis()
    };
    
    esp_err_t result = esp_now_send(stepper_motor_mac, (uint8_t*)&cmd, sizeof(cmd));
    return (result == ESP_OK);
}

// 开环模式：相对移动
void openLoopMove(float angle_degrees, float speed_rads = 5.0, bool hold = false) {
    float angle_rad = angle_degrees * PI / 180.0;
    Serial.printf("开环移动: %.1f度 (%.3f弧度), 速度: %.1f rad/s, 锁定: %s\n", 
                  angle_degrees, angle_rad, speed_rads, hold ? "是" : "否");
    sendCommand(0, 0, angle_rad, speed_rads, hold);
}

// 闭环模式：绝对位置
void closedLoopMoveTo(float position_degrees, float max_speed_rads = 8.0, bool hold = false) {
    float position_rad = position_degrees * PI / 180.0;
    Serial.printf("闭环定位: %.1f度 (%.3f弧度), 最大速度: %.1f rad/s, 锁定: %s\n", 
                  position_degrees, position_rad, max_speed_rads, hold ? "是" : "否");
    sendCommand(1, 0, position_rad, max_speed_rads, hold);
}

// 连续模式：连续转动
void continuousRotate(float speed_rads) {
    Serial.printf("连续转动: %.1f rad/s %s\n", 
                  abs(speed_rads), speed_rads >= 0 ? "(正转)" : "(反转)");
    sendCommand(2, speed_rads, 0, 0, false);  // 连续模式不使用位置锁定
}

// 停止电机
void stopMotor() {
    Serial.println("停止电机");
    sendCommand(2, 0, 0, 0, false);  // 连续模式速度为0
}

// 释放位置锁定
void releaseHold() {
    Serial.println("释放位置锁定");
    sendCommand(1, 0, 0, 1.0, false);  // 发送闭环命令，不锁定位置
}

void setup() {
    Serial.begin(115200);
    Serial.println("\n=== ESP32 步进电机ESP-NOW控制器 ===");
    
    // 初始化WiFi为STA模式
    WiFi.mode(WIFI_STA);
    Serial.print("控制器MAC地址: ");
    Serial.println(WiFi.macAddress());
    
    // 初始化ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println("✗ ESP-NOW初始化失败");
        return;
    }
    
    // 注册回调函数
    esp_now_register_send_cb(OnDataSent);
    esp_now_register_recv_cb(OnDataRecv);
    
    // 添加步进电机控制器为对等设备
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, stepper_motor_mac, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;
    
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("✗ 添加对等设备失败");
        return;
    }
    
    esp_now_initialized = true;
    Serial.println("✓ ESP-NOW初始化完成");
    
    // 显示控制命令帮助
    printHelp();
}

void loop() {
    // 检查串口命令
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        command.trim();
        processSerialCommand(command);
    }
    
    // 自动演示模式 - 每10秒执行一个命令
    if (millis() - last_command_time > 10000) {
        runDemo();
        last_command_time = millis();
    }
    
    delay(100);
}

void processSerialCommand(String cmd) {
    cmd.toUpperCase();
    
    if (cmd == "HELP") {
        printHelp();
    }
    else if (cmd == "DEMO") {
        runDemo();
    }
    else if (cmd == "STOP") {
        stopMotor();
    }
    else if (cmd.startsWith("OPEN ")) {
        // 格式: OPEN <角度> [速度] [H]
        int spaceIndex1 = cmd.indexOf(' ', 5);
        int spaceIndex2 = cmd.indexOf(' ', spaceIndex1 + 1);
        
        float angle = cmd.substring(5, spaceIndex1 > 0 ? spaceIndex1 : cmd.length()).toFloat();
        float speed = 5.0;
        bool hold = false;
        
        if (spaceIndex1 > 0) {
            String param2 = cmd.substring(spaceIndex1 + 1, spaceIndex2 > 0 ? spaceIndex2 : cmd.length());
            if (param2 == "H") {
                hold = true;
            } else {
                speed = param2.toFloat();
                if (spaceIndex2 > 0 && cmd.substring(spaceIndex2 + 1) == "H") {
                    hold = true;
                }
            }
        }
        
        openLoopMove(angle, speed, hold);
    }
    else if (cmd.startsWith("GOTO ")) {
        // 格式: GOTO <位置> [最大速度] [H]
        int spaceIndex1 = cmd.indexOf(' ', 5);
        int spaceIndex2 = cmd.indexOf(' ', spaceIndex1 + 1);
        
        float position = cmd.substring(5, spaceIndex1 > 0 ? spaceIndex1 : cmd.length()).toFloat();
        float maxSpeed = 8.0;
        bool hold = false;
        
        if (spaceIndex1 > 0) {
            String param2 = cmd.substring(spaceIndex1 + 1, spaceIndex2 > 0 ? spaceIndex2 : cmd.length());
            if (param2 == "H") {
                hold = true;
            } else {
                maxSpeed = param2.toFloat();
                if (spaceIndex2 > 0 && cmd.substring(spaceIndex2 + 1) == "H") {
                    hold = true;
                }
            }
        }
        
        closedLoopMoveTo(position, maxSpeed, hold);
    }
    else if (cmd.startsWith("SPIN ")) {
        // 格式: SPIN <速度>
        float speed = cmd.substring(5).toFloat();
        continuousRotate(speed);
    }
    else if (cmd == "RELEASE") {
        releaseHold();
    }
    else {
        Serial.println("未知命令，输入 HELP 查看帮助");
    }
}

void runDemo() {
    Serial.printf("\n--- 自动演示 步骤%d ---\n", demo_step + 1);
    
    switch (demo_step) {
        case 0:
            openLoopMove(90, 6.0);  // 开环：正转90度
            break;
        case 1:
            openLoopMove(-180, 4.0, true); // 开环：反转180度，带位置锁定
            break;
        case 2:
            closedLoopMoveTo(0, 10.0); // 闭环：回到0度位置
            break;
        case 3:
            closedLoopMoveTo(360, 8.0, true); // 闭环：转到360度，带位置锁定
            break;
        case 4:
            continuousRotate(5.0); // 连续：正转5 rad/s
            break;
        case 5:
            continuousRotate(-3.0); // 连续：反转3 rad/s
            break;
        case 6:
            stopMotor(); // 停止
            break;
        case 7:
            releaseHold(); // 释放位置锁定
            break;
        default:
            demo_step = -1; // 重置演示
            Serial.println("演示完成，重新开始...");
            break;
    }
    
    demo_step++;
}

void printHelp() {
    Serial.println("\n=== 控制命令帮助 ===");
    Serial.println("HELP          - 显示此帮助");
    Serial.println("DEMO          - 运行演示序列");
    Serial.println("STOP          - 停止电机");
    Serial.println("OPEN <角度> [速度] [H]   - 开环相对移动 (例: OPEN 90 5.0 或 OPEN 90 5.0 H)");
    Serial.println("GOTO <位置> [最大速度] [H] - 闭环绝对定位 (例: GOTO 180 8.0 或 GOTO 180 8.0 H)");
    Serial.println("SPIN <速度>   - 连续转动 (例: SPIN 5.0 或 SPIN -3.0)");
    Serial.println("RELEASE       - 释放位置锁定");
    Serial.println("\n角度单位：度 (°)");
    Serial.println("速度单位：rad/s");
    Serial.println("正数=正转，负数=反转");
    Serial.println("H 参数 = 启用位置锁定 (到达目标位置后保持驱动器启用)");
    Serial.println("位置锁定功能：防止外力干扰，保持精确位置");
    Serial.println("===================\n");
} 