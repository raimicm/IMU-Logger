# Tilt Detection System

This is a tilt detection system that approximates roll and pitch using an ESP32 and an MPU6050 IMU. The ESP-IDF framework is used along with FreeRTOS to utilize the ESP32's dual-core architecture.

## Architecture

The code is split into two FreeRTOS tasks:

1. **IMU Task**:
   * Periodically reads accelerometer and gyroscope data from the MPU6050 using I2C
   * Sends readings to a FreeRTOS queue
2. **Filter Task**:
   * Receives IMU readings from the queue
   * Applies a complementary filter to approximate roll and pitch 
   * Logs roll and pitch angles to the console

## Sensor Fusion

A complementary filter is used to fuse data from the accelerometer and gyroscope in the MPU6050. It integrates the short-term accuracy of the gyroscope with the long-term stability of the accelerometer. This strategy combines the strengths of each sensor to provide a computationally inexpensive method for approximating orientation.

## Use Instructions

#### Step 0: Requirements

You will need the following to use this project:
   - ESP32 + corresponding USB Cable
   - MPU6050
   - Jumper Wires
   - VS Code + PlatformIO extension

#### Step 1: Setting Up Hardware

Wire the ESP32 with the MPU6050 according to this diagram:

<div align="center">
  <img src="wiring_diagram.png" alt="Wiring Diagram" width="50%">
</div>

Then, connect the ESP32 to your computer using the USB cable. Make sure the ESP32 is detected properly by your computer. If not, you may need to install some drivers.

#### Step 2: Open the Repository in VS Code

First, clone this repository:
```bash
git clone https://github.com/raimicm/tilt-detector.git
```
Then, open the project in VS Code:
```bash
cd tilt-detector
code .
```
Make sure PlatformIO recognizes the project.

#### Step 3: Run the Project

Build the project using the PlatformIO CLI:
```bash
pio run
```
Once finished, flash the project to the ESP32:
```bash
pio run --target upload
```
To view the output, open the serial monitor:
```bash
pio device monitor
```


