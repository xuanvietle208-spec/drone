#include <Arduino.h>
#include <math.h>
#include "imu_icm20602.h"
#include "kalman.h"

IMU imu_device;
Kalman1D kalman_roll;
Kalman1D kalman_pitch;

bool imu_ready = false;
bool kalman_initialized = false;

uint32_t last_sample_us = 0;
uint32_t last_print_ms = 0;

void setup() {
    Serial.begin(115200);

    if (!imu_device.begin(5)) {
        Serial.println("IMU initialization failed");
        return;
    }

    delay(150);

    Serial.println("Keep the board level and still");

    while (imu_device.calibrate() != CALI_OK) {
        Serial.println("Calibration failed, retrying...");
        delay(500);
    }

    imu_ready = true;
    last_sample_us = micros();
}

void loop() {
    if (!imu_ready) {
        delay(10);
        return;
    }

    uint32_t now_us = micros();
    uint32_t elapsed_us = now_us - last_sample_us;

    if (elapsed_us < 2000U) {
        return;
    }

    last_sample_us = now_us;
    float dt = elapsed_us * 0.000001f;

    imu_device.update();

    // Gia tốc đã trừ bias, đơn vị g.
    float ax = imu_device.data.accel_x_g
             - imu_device.bias.accel_bias_x_g;

    float ay = imu_device.data.accel_y_g
             - imu_device.bias.accel_bias_y_g;

    float az = imu_device.data.accel_z_g
             - imu_device.bias.accel_bias_z_g;

    // Tốc độ góc đã trừ bias, đơn vị độ/giây.
    float gx = imu_device.data.gyro_roll_dps
             - imu_device.bias.gyro_bias_roll_dps;

    float gy = imu_device.data.gyro_pitch_dps
             - imu_device.bias.gyro_bias_pitch_dps;

    float accel_roll = atan2f(ay, az) * 57.2957795f;

    float accel_pitch =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

    float roll;
    float pitch;

    if (!kalman_initialized || dt > 0.02f) {
        kalman_roll.reset(accel_roll);
        kalman_pitch.reset(accel_pitch);

        roll = accel_roll;
        pitch = accel_pitch;

        kalman_initialized = true;
    } else {
        roll = kalman_roll.update(gx, accel_roll, dt);
        pitch = kalman_pitch.update(gy, accel_pitch, dt);
    }

    uint32_t now_ms = millis();

    if (now_ms - last_print_ms >= 100U) {
        last_print_ms = now_ms;

        Serial.print("AccelRoll:");
        Serial.print(accel_roll);

        Serial.print("\tKalmanRoll:");
        Serial.print(roll);

        Serial.print("\tAccelPitch:");
        Serial.print(accel_pitch);

        Serial.print("\tKalmanPitch:");
        Serial.println(pitch);
    }
}