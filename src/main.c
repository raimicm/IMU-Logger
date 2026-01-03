#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

typedef struct {
    float x;
    float y;
    float z;
} vec3f;

const int SCL_PIN = 32;
const int SDA_PIN = 33;

const int I2C_FREQUENCY = 100000; // 100 KHz

const int MPU6050_I2C_ADDR = 0x68; // I2C address of the MPU-6050
const int MPU6050_PWR_MGMT_1 = 0x6B; // address of power management 1 register
const int MPU6050_PWR_MGMT_2 = 0x6C; // address of power management 2 register
const int MPU6050_ACCEL_CONFIG = 0x1C; // address of acceleration config register
const int MPU6050_ACCEL_OUT = 0x3B; // address of acceleration out registers

const int ACCEL_SENSITIVITY_FACTOR = 16384;

void init_MPU6050(i2c_master_dev_handle_t mpu6050_dev) {
    uint8_t write_buf[2] = {MPU6050_PWR_MGMT_1, 0};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));

    write_buf[0] = MPU6050_PWR_MGMT_2;
    write_buf[1] = 0b00000111;
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));

    write_buf[0] = MPU6050_ACCEL_CONFIG;
    write_buf[1] = 0;
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));
}

int read_MPU6050(i2c_master_dev_handle_t mpu6050_dev, vec3f *acceleration) {
    const size_t read_sz = 6;
    uint8_t write_buf = MPU6050_ACCEL_OUT;
    uint8_t read_buf[read_sz];

    esp_err_t err = i2c_master_transmit_receive(mpu6050_dev, &write_buf, 1, read_buf, read_sz, -1);
    if (err != ESP_OK) {
        printf("Error: Failed to read acceleration\r\n");
        return -1;
    }

    int16_t raw_x = (int16_t) ((read_buf[0] << 8) | read_buf[1]);
    int16_t raw_y = (int16_t) ((read_buf[2] << 8) | read_buf[3]);
    int16_t raw_z = (int16_t) ((read_buf[4] << 8) | read_buf[5]);

    acceleration->x = (float) raw_x / ACCEL_SENSITIVITY_FACTOR;
    acceleration->y = (float) raw_y / ACCEL_SENSITIVITY_FACTOR;
    acceleration->z = (float) raw_z / ACCEL_SENSITIVITY_FACTOR;

    return 0;
}

void app_main(void) {
    esp_err_t err;
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t mpu6050_dev;

    // Set I2C bus configuration
    i2c_master_bus_config_t bus_config = {
        .i2c_port = 0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };

    // Initialize I2C bus
    err = i2c_new_master_bus(&bus_config, &i2c_bus);
    ESP_ERROR_CHECK(err != ESP_OK);

    // Set I2C device configuration
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = I2C_FREQUENCY
    };

    // Initialize MPU6050 on bus
    err = i2c_master_bus_add_device(i2c_bus, &dev_config, &mpu6050_dev);
    ESP_ERROR_CHECK(err != ESP_OK);

    // setup MPU6050 config registers
    init_MPU6050(mpu6050_dev);

    for (;;) {
        vTaskDelay(500 / portTICK_PERIOD_MS);

        vec3f acc;
        int ret = read_MPU6050(mpu6050_dev, &acc);
        if (ret) {
            continue; // read failed
        }

        printf("Accelerometer: (%.3f, %.3f, %.3f)\r\n", acc.x, acc.y, acc.z);
    }
}

