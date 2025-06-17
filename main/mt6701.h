#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// MT6701 I2C地址
#define MT6701_ADDR 0x06

// MT6701寄存器定义
#define MT6701_REG_ANGLE_HIGH 0x03
#define MT6701_REG_ANGLE_LOW  0x04

// MT6701设备结构
typedef struct {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
} mt6701_t;

/**
 * @brief 初始化MT6701设备
 * 
 * @param dev MT6701设备句柄
 * @param bus_handle I2C总线句柄
 * @return esp_err_t 错误码
 */
esp_err_t mt6701_init(mt6701_t *dev, i2c_master_bus_handle_t bus_handle);

/**
 * @brief 读取角度值
 * 
 * @param dev MT6701设备句柄
 * @param angle 角度值指针 (0-16383, 对应0-360度)
 * @return esp_err_t 错误码
 */
esp_err_t mt6701_read_angle(mt6701_t *dev, uint16_t *angle);

/**
 * @brief 将角度值转换为度数
 * 
 * @param angle 角度原始值 (0-16383)
 * @return float 角度值（度）
 */
static inline float mt6701_angle_to_degrees(uint16_t angle)
{
    return (float)angle * 360.0f / 16384.0f;
}

/**
 * @brief 将度数转换为角度值
 * 
 * @param degrees 角度值（度）
 * @return uint16_t 角度原始值 (0-16383)
 */
static inline uint16_t mt6701_degrees_to_angle(float degrees)
{
    return (uint16_t)(degrees * 16384.0f / 360.0f);
}

#ifdef __cplusplus
}
#endif 