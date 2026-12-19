#include <Arduino.h>
#include <Wire.h>
#include "baro_bmp388.h"
#include <math.h>

// Implementation of Baro::begin
BMP388_Status Baro::begin(uint8_t address, const BMP388_Config &cfg) {
  _initialized = false;
  _raw_data = {};
  _data = {};

  uint8_t osr_p = (uint8_t)cfg.pressure_osr;
  uint8_t osr_t = (uint8_t)cfg.temperature_osr;
  uint8_t iir = (uint8_t)cfg.iir;
  uint8_t odr = (uint8_t)cfg.odr;

  if ((address != BMP388_I2C_ADDR_LOW && address != BMP388_I2C_ADDR_HIGH) ||
      osr_p > (uint8_t)BMP388_OSR::X32 || osr_t > (uint8_t)BMP388_OSR::X32 ||
      iir > (uint8_t)BMP388_IIR::COEFF_127 || odr > (uint8_t)BMP388_ODR::HZ_12_5) {
    return BMP388_Status::INVALID_CONFIG;
  }

  // BMP388 datasheet section 3.9.2: both conversions must fit in one ODR period.
  uint32_t conversion_us = 234 + (392 + (2000UL << osr_p)) + (313 + (2000UL << osr_t));
  uint32_t period_us = 5000UL << odr;
  if (conversion_us >= period_us) {
    return BMP388_Status::INVALID_CONFIG;
  }

  _address = address;
  if (!Wire.begin()) {
    return BMP388_Status::SENSOR_ERROR;
  }
  delay(3); // Wait for power-on reset

  uint8_t id;
  if (!bmp388_read_reg(BMP388_REG_CHIP_ID, id)) {
    return BMP388_Status::SENSOR_ERROR;
  }
  if (id != BMP388_CHIP_ID_VALUE) {
    return BMP388_Status::WRONG_CHIP_ID;
  }

  BMP388_Status status = waitCommandReady();
  if (status != BMP388_Status::OK) {
    return status;
  }
  if (!bmp388_write_reg(BMP388_REG_CMD, 0xB6)) { // Soft reset
    return BMP388_Status::SENSOR_ERROR;
  }
  delay(3);

  status = waitCommandReady();
  if (status != BMP388_Status::OK) {
    return status;
  }

  uint8_t error;
  if (!bmp388_read_reg(BMP388_REG_ERR, error) || (error & 0x03)) {
    return BMP388_Status::SENSOR_ERROR;
  }
  if (!readCalibrationData()) {
    return BMP388_Status::SENSOR_ERROR;
  }

  // Configure the sensor in sleep mode before switching to normal mode.
  uint8_t osr = (osr_t << 3) | osr_p;
  uint8_t int_ctrl = cfg.data_ready_interrupt ? 0x42 : 0x02; // Active-high, push-pull, non-latched
  if (!bmp388_write_reg(BMP388_REG_OSR, osr) ||
      !bmp388_write_reg(BMP388_REG_ODR, odr) ||
      !bmp388_write_reg(BMP388_REG_CONFIG, iir << 1) ||
      !bmp388_write_reg(BMP388_REG_INT_CTRL, int_ctrl) ||
      !bmp388_write_reg(BMP388_REG_PWR_CTRL, 0x33)) { // Normal mode, pressure and temperature enabled
    return BMP388_Status::SENSOR_ERROR;
  }

  if (!bmp388_read_reg(BMP388_REG_ERR, error) || (error & 0x03)) {
    return BMP388_Status::SENSOR_ERROR;
  }
  if (error & 0x04) {
    return BMP388_Status::INVALID_CONFIG;
  }

  _initialized = true;
  return BMP388_Status::OK;
}

// Implementation of Baro::update
BMP388_Status Baro::update() {
  if (!_initialized) {
    return BMP388_Status::NOT_INITIALIZED;
  }

  uint8_t flags[2]; // ERR_REG and STATUS
  if (!burst_read(BMP388_REG_ERR, flags, 2) || (flags[0] & 0x03)) {
    return BMP388_Status::SENSOR_ERROR;
  }
  if (flags[0] & 0x04) {
    return BMP388_Status::INVALID_CONFIG;
  }
  if ((flags[1] & 0x60) != 0x60) { // Wait for both drdy_press and drdy_temp
    return BMP388_Status::NO_NEW_DATA;
  }

  // Read both channels in a single burst to keep them in the same measurement cycle.
  uint8_t buffer[6];
  if (!burst_read(BMP388_REG_PRESS_XLSB, buffer, 6)) {
    return BMP388_Status::SENSOR_ERROR;
  }
  _raw_data.raw_press = (buffer[2] << 16) | (buffer[1] << 8) | buffer[0];
  _raw_data.raw_temp  = (buffer[5] << 16) | (buffer[4] << 8) | buffer[3];

  _data.temp_c = compensateTemperature(_raw_data.raw_temp);
  _data.press_pa = compensatePressure(_raw_data.raw_press, _data.temp_c);
  return BMP388_Status::OK;
}

BMP388_Data_t Baro::getRealData() const {
  return _data;
}

BMP388_RawData_t Baro::getRawData() const {
  return _raw_data;
}

BMP388_Status Baro::waitCommandReady() {
  uint32_t start_ms = millis();
  while (millis() - start_ms < 20) {
    uint8_t status;
    if (!bmp388_read_reg(BMP388_REG_STATUS, status)) {
      return BMP388_Status::SENSOR_ERROR;
    }
    if (status & 0x10) { // cmd_rdy
      return BMP388_Status::OK;
    }
    delay(1);
  }
  return BMP388_Status::TIMEOUT;
}

// BMP388 datasheet Table 23 and section 9.1. ldexp(x, n) scales x by 2^n.
bool Baro::readCalibrationData() {
  uint8_t buffer[21];
  if (!burst_read(BMP388_REG_CALIB_DATA, buffer, sizeof(buffer))) {
    return false;
  }

  // Reject an empty or erased calibration block.
  bool all_zero = true, all_ff = true;
  for (uint8_t value : buffer) {
    if (value != 0x00) all_zero = false;
    if (value != 0xFF) all_ff = false;
  }
  if (all_zero || all_ff) {
    return false;
  }

  _calib.par_t1 = ldexp((buffer[1] << 8) | buffer[0], 8);
  _calib.par_t2 = ldexp((buffer[3] << 8) | buffer[2], -30);
  _calib.par_t3 = ldexp((int8_t)buffer[4], -48);

  _calib.par_p1 = ldexp((int16_t)((buffer[6] << 8) | buffer[5]) - 16384, -20);
  _calib.par_p2 = ldexp((int16_t)((buffer[8] << 8) | buffer[7]) - 16384, -29);
  _calib.par_p3 = ldexp((int8_t)buffer[9], -32);
  _calib.par_p4 = ldexp((int8_t)buffer[10], -37);
  _calib.par_p5 = ldexp((buffer[12] << 8) | buffer[11], 3);
  _calib.par_p6 = ldexp((buffer[14] << 8) | buffer[13], -6);
  _calib.par_p7 = ldexp((int8_t)buffer[15], -8);
  _calib.par_p8 = ldexp((int8_t)buffer[16], -15);
  _calib.par_p9 = ldexp((int16_t)((buffer[18] << 8) | buffer[17]), -48);
  _calib.par_p10 = ldexp((int8_t)buffer[19], -48);
  _calib.par_p11 = ldexp((int8_t)buffer[20], -65);
  return true;
}

// BMP388 datasheet sections 9.2 and 9.3
double Baro::compensateTemperature(uint32_t raw_temp) const {
  double delta = raw_temp - _calib.par_t1;
  return delta * _calib.par_t2 + delta * delta * _calib.par_t3;
}

double Baro::compensatePressure(uint32_t raw_press, double temp_c) const {
  double t = temp_c;
  double p = raw_press;
  double t2 = t * t;
  double t3 = t2 * t;

  double offset = _calib.par_p5 + _calib.par_p6 * t + _calib.par_p7 * t2 + _calib.par_p8 * t3;
  double sensitivity = _calib.par_p1 + _calib.par_p2 * t + _calib.par_p3 * t2 + _calib.par_p4 * t3;
  double correction = p * p * (_calib.par_p9 + _calib.par_p10 * t + _calib.par_p11 * p);
  return offset + p * sensitivity + correction;
}

/*  Lower level functions for reading and writing to the BMP388 registers  */

bool Baro::bmp388_write_reg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(_address);
  bool queued = Wire.write(reg) == 1 && Wire.write(value) == 1;
  return Wire.endTransmission() == 0 && queued;
}

bool Baro::bmp388_read_reg(uint8_t reg, uint8_t &value) {
  return burst_read(reg, &value, 1);
}

bool Baro::burst_read(uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(_address);
  if (Wire.write(reg) != 1) {
    Wire.endTransmission();
    return false;
  }
  if (Wire.endTransmission(false) != 0) { // Repeated start
    return false;
  }
  if (Wire.requestFrom(_address, len) != len) {
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    int value = Wire.read();
    if (value < 0) {
      return false;
    }
    buffer[i] = (uint8_t)value;
  }
  return true;
}
