#include <Arduino.h>
#include "imu_icm20602.h"

IMU imu_device;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  bool check_init = imu_device.begin(5);
  // Wait for gyro startup and allow the filters to settle.
  delay(150);
  if(check_init){
    Serial.println("Initialized successfully");
    CaliStatus status = imu_device.calibrate();
    while(status != CALI_OK) {
      Serial.println("Dont move the device");
      status = imu_device.calibrate();
    }
  }
  else {
    Serial.println("Initialized unsuccessfully");
  }

}

void loop() {
  // put your main code here, to run repeatedly:
  imu_device.update();
  Serial.print("Accel x: "); Serial.print(imu_device.data.accel_x_g - imu_device.bias.accel_bias_x_g);
  Serial.print(" | ");
  Serial.print("Accel y: "); Serial.print(imu_device.data.accel_y_g - imu_device.bias.accel_bias_y_g);
  Serial.print(" | ");
  Serial.print("Accel z: "); Serial.println(imu_device.data.accel_z_g - imu_device.bias.accel_bias_z_g);

  Serial.print("Roll: "); Serial.print(imu_device.data.gyro_roll_dps - imu_device.bias.gyro_bias_roll_dps);
  Serial.print(" | ");
  Serial.print("Pitch: "); Serial.print(imu_device.data.gyro_pitch_dps - imu_device.bias.gyro_bias_pitch_dps);
  Serial.print(" | ");
  Serial.print("Yaw: "); Serial.println(imu_device.data.gyro_yaw_dps - imu_device.bias.gyro_bias_yaw_dps);
  delay(1000);
}
