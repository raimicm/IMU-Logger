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

const uint8_t MPU6050_I2C_ADDR = 0x68; // I2C address of the MPU-6050
const uint8_t MPU6050_PWR_MGMT_1 = 0x6B; // address of power management 1 register
const uint8_t MPU6050_PWR_MGMT_2 = 0x6C; // address of power management 2 register

const uint8_t MPU6050_ACCEL_CONFIG = 0x1C; // address of acceleration config register
const uint8_t MPU6050_ACCEL_OUT = 0x3B; // address of acceleration out registers

const uint8_t MPU6050_GYRO_CONFIG = 0x1B; // address of gyroscope config register
const uint8_t MPU6050_GYRO_OUT = 0x43; // address of gyroscope out registers

const float ACCEL_SENSITIVITY_FACTOR = 16384.0; // LSB/g
const float GYRO_SENSITIVITY_FACTOR = 131.0;  // LSB/(degrees/s)

void init_MPU6050(i2c_master_dev_handle_t mpu6050_dev) {
    uint8_t write_buf[2] = {MPU6050_PWR_MGMT_1, 0};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));

    write_buf[0] = MPU6050_PWR_MGMT_2;
    write_buf[1] = 0;
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));

    write_buf[0] = MPU6050_ACCEL_CONFIG;
    write_buf[1] = 0;
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));

    write_buf[0] = MPU6050_GYRO_CONFIG;
    write_buf[1] = 0;
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_dev, write_buf, 2, -1));
}

int read_MPU6050(i2c_master_dev_handle_t mpu6050_dev, vec3f *acceleration, vec3f *angular_velocity) {
    const size_t read_sz = 6;

    // Read accelerometer
    uint8_t write_buf = MPU6050_ACCEL_OUT;
    uint8_t read_buf[read_sz];

    esp_err_t err = i2c_master_transmit_receive(mpu6050_dev, &write_buf, 1, read_buf, read_sz, -1);
    if (err != ESP_OK) {
        printf("Error: Failed to read accelerometer\n");
        return -1;
    }

    // Return acceleration
    int16_t raw_x = (int16_t) ((read_buf[0] << 8) | read_buf[1]);
    int16_t raw_y = (int16_t) ((read_buf[2] << 8) | read_buf[3]);
    int16_t raw_z = (int16_t) ((read_buf[4] << 8) | read_buf[5]);

    acceleration->x = raw_x / ACCEL_SENSITIVITY_FACTOR;
    acceleration->y = raw_y / ACCEL_SENSITIVITY_FACTOR;
    acceleration->z = raw_z / ACCEL_SENSITIVITY_FACTOR;

    // Read gyroscope
    write_buf = MPU6050_GYRO_OUT;

    err = i2c_master_transmit_receive(mpu6050_dev, &write_buf, 1, read_buf, read_sz, -1);
    if (err != ESP_OK) {
        printf("Error: Failed to read gyroscope\n");
        return -1;
    }

    // Return angular velocity
    raw_x = (int16_t) ((read_buf[0] << 8) | read_buf[1]);
    raw_y = (int16_t) ((read_buf[2] << 8) | read_buf[3]);
    raw_z = (int16_t) ((read_buf[4] << 8) | read_buf[5]);

    angular_velocity->x = raw_x / GYRO_SENSITIVITY_FACTOR;
    angular_velocity->y = raw_y / GYRO_SENSITIVITY_FACTOR;
    angular_velocity->z = raw_z / GYRO_SENSITIVITY_FACTOR;

    return 0;
}

void IMU_task(void *args) {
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
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus));

    // Set I2C device configuration
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = I2C_FREQUENCY
    };

    // Initialize MPU6050 on bus
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &dev_config, &mpu6050_dev));

    // setup MPU6050 config registers
    init_MPU6050(mpu6050_dev);

    for (;;) {
        vTaskDelay(500 / portTICK_PERIOD_MS);

        vec3f acc, ang_vel;
        int ret = read_MPU6050(mpu6050_dev, &acc, &ang_vel);
        if (ret) {
            continue; // read failed
        }

        printf("Accelerometer: (%.3f, %.3f, %.3f)\n", acc.x, acc.y, acc.z);
        printf("Gyroscope: (%.3f, %.3f, %.3f)\n", ang_vel.x, ang_vel.y, ang_vel.z);
    }
}

void app_main(void) {
    TaskHandle_t imu_task_handle;
    xTaskCreate(IMU_task, "IMU task", 8192, NULL, 3, &imu_task_handle);
}

