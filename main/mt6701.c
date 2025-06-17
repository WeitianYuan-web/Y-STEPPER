#include "mt6701.h"
#include "esp_log.h"

static const char *TAG = "MT6701";

esp_err_t mt6701_init(mt6701_t *dev, i2c_master_bus_handle_t bus_handle)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MT6701_ADDR,
        .scl_speed_hz = 800000,
    };

    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev->dev_handle));
    dev->bus_handle = bus_handle;
    return ESP_OK;
}

esp_err_t mt6701_read_angle(mt6701_t *dev, uint16_t *angle)
{
    uint8_t reg_high = MT6701_REG_ANGLE_HIGH;
    uint8_t reg_low = MT6701_REG_ANGLE_LOW;
    uint8_t high_byte, low_byte;
    esp_err_t ret;

    // 读取高8位
    ret = i2c_master_transmit_receive(dev->dev_handle, &reg_high, 1, &high_byte, 1, -1);
    if (ret != ESP_OK) {
        return ret;
    }

    // 读取低6位
    ret = i2c_master_transmit_receive(dev->dev_handle, &reg_low, 1, &low_byte, 1, -1);
    if (ret == ESP_OK) {
        *angle = ((high_byte << 6) | (low_byte & 0x3F));
    }
    return ret;
} 