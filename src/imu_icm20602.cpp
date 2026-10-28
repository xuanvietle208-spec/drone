#include <Arduino.h>
#include <SPI.h>
#include <stdlib.h>
#include "imu_icm20602.h"
#include <math.h>

SPISettings icm20602_spi_init_settings(ICM20602_SPI_INIT_HZ, MSBFIRST, SPI_MODE0);
SPISettings icm20602_spi_data_settings(ICM20602_SPI_DATA_HZ, MSBFIRST, SPI_MODE0);

ICM20602::ICM20602() {}

// Implementation of ICM20602::begin
bool ICM20602::begin(uint8_t cs_pin, const ICM20602_Config_t &cfg) {
  this->_config  = cfg;
  this->_cs_pin = cs_pin;

  pinMode(_cs_pin, OUTPUT);
  digitalWrite(_cs_pin, HIGH);

  SPI.begin();

  icm20602_write_reg(REG_PWR_MGMT_1, 0x80);
  delay(100);

  icm20602_write_reg(REG_PWR_MGMT_1, 0x01); // Turn off sleep mode & set clock source
  delay(10); 

  icm20602_write_reg(REG_I2C_IF, 0x40);  // Turn off I2C interface

  uint8_t id = icm20602_read_reg(REG_WHO_AM_I);
  if(id != WHO_AM_I_VALUE) {
    return false; // ICM20602 Connection failed
  }

  icm20602_write_reg(REG_SMPLRT_DIV, _config.smplrt_div);         // Configure sample rate
  icm20602_write_reg(REG_GYRO_CONFIG, _config.gyro_fs << 3);      // Set gyroscope full scale range to ±2000°/s
  icm20602_write_reg(REG_ACCEL_CONFIG, _config.accel_fs << 3);    // Set accelerometer full scale range to ±16g
  icm20602_write_reg(REG_CONFIG, _config.gyro_dlpf);              // Set DLPF configuration for gyroscope
  icm20602_write_reg(REG_ACCEL_CONFIG2, _config.accel_dlpf);      // Set DLPF configuration for accelerometer

  switch (_config.gyro_fs) {
    case GYRO_FS_250DPS:  gyro_lsb_per_dps = 131.0f; break;
    case GYRO_FS_500DPS:  gyro_lsb_per_dps = 65.5f;  break;
    case GYRO_FS_1000DPS: gyro_lsb_per_dps = 32.8f;  break;
    case GYRO_FS_2000DPS: gyro_lsb_per_dps = 16.4f;  break;
  }

  switch (_config.accel_fs) {
    case ACCEL_FS_2G:  accel_lsb_per_g = 16384.0f; break;
    case ACCEL_FS_4G:  accel_lsb_per_g = 8192.0f;  break;
    case ACCEL_FS_8G:  accel_lsb_per_g = 4096.0f;  break;
    case ACCEL_FS_16G: accel_lsb_per_g = 2048.0f;  break;
  }

  Serial.println("ICM20602 initialization complete.");

  return true;
}


// Implementation of ICM20602::update
void ICM20602::update() {
  uint8_t buffer[14];
  burst_read(REG_ACCEL_XOUT_H, buffer, 14);
  _raw_data.accel_x = (int16_t)((buffer[0] << 8) | buffer[1]);
  _raw_data.accel_y = (int16_t)((buffer[2] << 8) | buffer[3]);
  _raw_data.accel_z = (int16_t)((buffer[4] << 8) | buffer[5]);
  
  _raw_data.temp = (int16_t)((buffer[6] << 8) | buffer[7]);

  _raw_data.gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]);
  _raw_data.gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]);
  _raw_data.gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]);
  
  _data.accel_x_g = ((float)_raw_data.accel_x / accel_lsb_per_g);
  _data.accel_y_g = ((float)_raw_data.accel_y / accel_lsb_per_g);
  _data.accel_z_g = ((float)_raw_data.accel_z / accel_lsb_per_g);

  _data.gyro_roll_dps  = ((float)_raw_data.gyro_x / gyro_lsb_per_dps);
  _data.gyro_pitch_dps = ((float)_raw_data.gyro_y / gyro_lsb_per_dps);
  _data.gyro_yaw_dps   = ((float)_raw_data.gyro_z / gyro_lsb_per_dps);

  _data.temp_c = ((float)_raw_data.temp / 326.8f) + 25.0f;
}

ICM20602_Data_t ICM20602::getRealData() const {
  ICM20602_Data_t result = _data;
  result.accel_x_g -= _bias.accel_bias_x_g;
  result.accel_y_g -= _bias.accel_bias_y_g;
  result.accel_z_g -= _bias.accel_bias_z_g;
  result.gyro_roll_dps -= _bias.gyro_bias_roll_dps;
  result.gyro_pitch_dps -= _bias.gyro_bias_pitch_dps;
  result.gyro_yaw_dps -= _bias.gyro_bias_yaw_dps;
  return result;
}

// Implementation of ICM20602::caliberate
CaliStatus ICM20602::calibrate(uint16_t samples, float max_tilt_deg, float max_gyro_delta_dps) {
  float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
  float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
  
  float min_gx = 9999.0f, max_gx = -9999.0f;
  float min_gy = 9999.0f, max_gy = -9999.0f;
  float min_gz = 9999.0f, max_gz = -9999.0f;

  for (uint16_t i = 0; i < samples; i++) {
      update();

      float gx = _data.gyro_roll_dps;
      float gy = _data.gyro_pitch_dps;
      float gz = _data.gyro_yaw_dps;

      // Lưu min/max để kiểm tra rung lắc
      if (gx < min_gx) min_gx = gx;
      if (gx > max_gx) max_gx = gx;
      if (gy < min_gy) min_gy = gy;
      if (gy > max_gy) max_gy = gy;
      if (gz < min_gz) min_gz = gz;
      if (gz > max_gz) max_gz = gz;

      sum_gx += gx;
      sum_gy += gy;
      sum_gz += gz;

      sum_ax += _data.accel_x_g;
      sum_ay += _data.accel_y_g;
      sum_az += _data.accel_z_g;

      delay(2);
  }

  float avg_ax = sum_ax / (float)samples;
  float avg_ay = sum_ay / (float)samples;
  float avg_az = sum_az / (float)samples;

  float avg_gx = sum_gx / (float)samples;
  float avg_gy = sum_gy / (float)samples;
  float avg_gz = sum_gz / (float)samples;

  // 1. Checking stillness
  if ((max_gx - min_gx) > max_gyro_delta_dps ||
      (max_gy - min_gy) > max_gyro_delta_dps ||
      (max_gz - min_gz) > max_gyro_delta_dps) {
      return CALI_ERR_MOVING;
  }

  // 2. Checking the resultant acceleration vector (Must be approximately 1g when standing still)
  float total_accel_mag = sqrtf(avg_ax * avg_ax + avg_ay * avg_ay + avg_az * avg_az);
  if (total_accel_mag < 0.85f || total_accel_mag > 1.15f) {
      return CALI_ERR_MOVING;
  }

  // 3. Calibration pose: level, with the Z axis measuring +1g.
  const float tilt_deg = atan2f(sqrtf(avg_ax * avg_ax + avg_ay * avg_ay), avg_az)* (180.0f / 3.14159265f);

  if (avg_az <= 0.0f || tilt_deg > max_tilt_deg) {
    return CALI_ERR_NOT_FLAT;
  }

  _bias.gyro_bias_roll_dps = avg_gx;
  _bias.gyro_bias_pitch_dps = avg_gy;
  _bias.gyro_bias_yaw_dps = avg_gz;

  _bias.accel_bias_x_g = avg_ax;
  _bias.accel_bias_y_g = avg_ay;
  _bias.accel_bias_z_g = avg_az - 1.0f;
  return CALI_OK;
}

void ICM20602::enableDataReadyInterrupt() {
    icm20602_write_reg(REG_INT_ENABLE, 0x00);
    icm20602_write_reg(REG_INT_PIN_CFG, 0x10);
    icm20602_read_reg(REG_INT_STATUS);
    icm20602_write_reg(REG_INT_ENABLE, 0x01);
}

/*  Lower level functions for reading and writing to the ICM20602 registers  */

// Implementation of ICM20602::icm20602_write_reg
void ICM20602::icm20602_write_reg(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(icm20602_spi_init_settings);
  digitalWrite(_cs_pin, LOW);
  SPI.transfer(reg & 0x7F); //clear bit 7 to write
  SPI.transfer(value);
  digitalWrite(_cs_pin, HIGH);
  SPI.endTransaction();
}

// Implementation of ICM20602::icm20602_read_reg
uint8_t ICM20602::icm20602_read_reg(uint8_t reg) {
  SPI.beginTransaction(icm20602_spi_init_settings);
  digitalWrite(_cs_pin, LOW);
  SPI.transfer(reg | 0x80); ///set bit 7 to read
  uint8_t byteRead = SPI.transfer(0x00);
  digitalWrite(_cs_pin, HIGH);
  SPI.endTransaction();
  return byteRead;
}

// Implementation of ICM20602::burst_read
void ICM20602::burst_read(uint8_t reg, uint8_t *buffer, uint8_t len){
  SPI.beginTransaction(icm20602_spi_data_settings);
  digitalWrite(_cs_pin, LOW);
  
  SPI.transfer(reg | 0x80); // Set bit 7 to read

  for(int i = 0; i < len; i++) {
    buffer[i] = SPI.transfer(0x00);
  }

  digitalWrite(_cs_pin, HIGH);
  SPI.endTransaction();
}
