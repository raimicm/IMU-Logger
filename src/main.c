#include <stdio.h>
#include <math.h>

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

typedef struct {
    vec3f acc;     // acceleration
    vec3f ang_vel; // angular velocity
} IMU_msg;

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

QueueHandle_t IMU_msg_queue;
const uint16_t dt = 50 / portTICK_PERIOD_MS; // ticks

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

int read_MPU6050(i2c_master_dev_handle_t mpu6050_dev, IMU_msg *reading) {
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

    reading->acc.x = raw_x / ACCEL_SENSITIVITY_FACTOR;
    reading->acc.y = raw_y / ACCEL_SENSITIVITY_FACTOR;
    reading->acc.z = raw_z / ACCEL_SENSITIVITY_FACTOR;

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

    reading->ang_vel.x = raw_x / GYRO_SENSITIVITY_FACTOR;
    reading->ang_vel.y = raw_y / GYRO_SENSITIVITY_FACTOR;
    reading->ang_vel.z = raw_z / GYRO_SENSITIVITY_FACTOR;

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
        vTaskDelay(dt);

        IMU_msg msg;
        int ret = read_MPU6050(mpu6050_dev, &msg);
        if (ret) {
            continue; // read failed
        }

        if (xQueueSend(IMU_msg_queue, &msg, 0) != pdTRUE) {
            printf("full\n");
        }
    }
}

void filter_task(void *args) {
    double pitch = 0.0;
    double roll = 0.0;
    float alpha = 0.98;

    for (;;) {
        IMU_msg msg;
        if (xQueueReceive(IMU_msg_queue, &msg, 0) == pdTRUE) {
            vec3f acc = msg.acc;
            vec3f ang_vel = msg.ang_vel;

            // use complementary filter to approximate tilt angle around y-axis

            // accelerometer part
            double pitch_acc = atan2(acc.y, sqrt(acc.x*acc.x + acc.z*acc.z)) * 180 / 3.1459;
            double roll_acc = -atan2(acc.x, sqrt(acc.y*acc.y + acc.z*acc.z)) * 180 / 3.1459;

            // gyroscope part
            double pitch_gyro = ang_vel.x * dt + pitch;
            double roll_gyro = ang_vel.y * dt + roll;

            // fuse accelerometer and gyroscope readings
            pitch = (alpha * pitch_acc) + ((1 - alpha) * pitch_gyro);
            roll = (alpha * roll_acc) + ((1 - alpha) * roll_gyro);

            printf("Pitch: %f, Roll: %f\n", pitch, roll);
        }
        
        vTaskDelay(dt);
    }
}

void app_main(void) {
    IMU_msg_queue = xQueueCreate(4, sizeof(IMU_msg));

    TaskHandle_t imu_task_handle;
    xTaskCreate(IMU_task, "IMU task", 4096, NULL, 0, &imu_task_handle);

    TaskHandle_t filter_task_handle;
    xTaskCreate(filter_task, "Filter task", 4096, NULL, 0, &filter_task_handle);
}

