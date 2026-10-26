#include <stdint.h>

#ifndef IMU_ICM20602_H
#define IMU_ICM20602_H

//SPI settings for IMU
#define IMU_SPI_INIT_HZ     1000000
#define IMU_SPI_DATA_HZ     10000000
#define IMU_SPI_CS          5
#define IMU_SPI_LED         14

//IMU who_am_i register
#define REG_WHO_AM_I        0x75

//IMU power management register
#define REG_PWR_MGMT_1      0x6B
#define REG_PWR_MGMT_2      0x6C

//IMU I2C interface register
#define REG_I2C_IF          0x70

//IMU configuration registers
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_SMPLRT_DIV      0x19

//IMU acceleration data registers
#define REG_ACCEL_XOUT_H    0x3B
#define REG_ACCEL_XOUT_L    0x3C
#define REG_ACCEL_YOUT_H    0x3D
#define REG_ACCEL_YOUT_L    0x3E
#define REG_ACCEL_ZOUT_H    0x3F
#define REG_ACCEL_ZOUT_L    0x40

//IMU gyroscope data registers
#define REG_GYRO_XOUT_H     0x43
#define REG_GYRO_XOUT_L     0x44
#define REG_GYRO_YOUT_H     0x45
#define REG_GYRO_YOUT_L     0x46
#define REG_GYRO_ZOUT_H     0x47
#define REG_GYRO_ZOUT_L     0x48

//IMU interupt registers
#define REG_INT_PIN_CFG  0x37
#define REG_INT_ENABLE   0x38
#define REG_INT_STATUS   0x3A

//IMU who_am_i expected value
#define WHO_AM_I_VALUE      0x2E

typedef enum {
    CALI_OK           = 0,      //Successfully caliberated
    CALI_ERR_NOT_FLAT = 1,      //The device is not on flat surface
    CALI_ERR_MOVING   = 2       //The device is not staying still
} CaliStatus;

typedef enum {
    GYRO_FS_250DPS  = 0, // 131.0 LSB/dps
    GYRO_FS_500DPS  = 1, // 65.5 LSB/dps
    GYRO_FS_1000DPS = 2, // 32.8 LSB/dps
    GYRO_FS_2000DPS = 3  // 16.4 LSB/dps
} Gyro_FS_t;

typedef enum {
    ACCEL_FS_2G  = 0, // 16384 LSB/g
    ACCEL_FS_4G  = 1, // 8192 LSB/g
    ACCEL_FS_8G  = 2, // 4096 LSB/g
    ACCEL_FS_16G = 3  // 2048 LSB/g
} Accel_FS_t;

typedef struct {
    Gyro_FS_t gyro_fs   = GYRO_FS_2000DPS;  // Default
    Accel_FS_t accel_fs = ACCEL_FS_16G;     // Default
    uint8_t smplrt_div  = 0;                // ODR = 1000 Hz
    uint8_t gyro_dlpf   = 1;                // Gyro DLPF = 176
    uint8_t accel_dlpf  = 3;                // Accel DLPF = 44.8
} IMU_Config_t;

// Data structure to hold the raw data from the IMU
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;

    int16_t temp;

    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;

} IMU_RawData_t;


// Data structure to hold the real data from the IMU
typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;

    float gyro_roll_dps;
    float gyro_pitch_dps;
    float gyro_yaw_dps;

    float temp_c;

} IMU_Data_t;

// Data structure to hold IMU bias values
typedef struct {
    float accel_bias_x_g;
    float accel_bias_y_g;
    float accel_bias_z_g;

    float gyro_bias_roll_dps;
    float gyro_bias_pitch_dps;
    float gyro_bias_yaw_dps;

} IMU_Bias_t;

class IMU {
public:
    IMU_RawData_t raw_data;
    IMU_Data_t    data;
    IMU_Bias_t    bias;
    IMU_Config_t  config;

    /// @brief Constructs an IMU object without initializing the sensor or SPI bus.
    /// @note Takes no arguments and returns no value. Call begin() before
    ///       reading data and calibrate() before using the calibration bias.
    IMU();

    /// @brief Initializes SPI, resets the sensor, checks its identity, and writes its configuration.
    /// @param cs_pin ESP32 GPIO connected to the sensor's active-low SPI chip-select pin.
    /// @param cfg Sample-rate divider, gyro/accel full-scale ranges, and DLPF settings.
    ///            Uses IMU_Config_t defaults when omitted.
    /// @return true if WHO_AM_I matches WHO_AM_I_VALUE and configuration writes
    ///         have been issued; false if the identity check fails.
    /// @note Updates config and the conversion scale factors. Register writes
    ///       are not verified by readback, and data-ready interrupts are not enabled.
    bool begin(uint8_t cs_pin, const IMU_Config_t &cfg = IMU_Config_t());

    /// @brief Reads one 14-byte accel/temperature/gyro register snapshot and scales it.
    /// @return None. Updates raw_data and data in place.
    /// @pre begin() must have completed successfully.
    /// @note Takes no arguments. Acceleration is expressed in g, angular rate
    ///       in degrees per second, and temperature in degrees Celsius.
    ///       Calibration bias is not subtracted. Gyro X/Y/Z values are sensor-axis
    ///       rates, not general Euler roll/pitch/yaw derivatives.
    /// @note Does not wait for data-ready or report SPI transfer errors; repeated
    ///       calls may read the same sample if no new sensor data is available.
    void update();

    /// @brief Estimates gyro zero-rate and accelerometer offsets from a stationary, level pose.
    /// @param samples Number of readings to average, with a 2 ms delay after each
    ///                reading. Must be greater than zero; defaults to 500.
    /// @param max_tilt_deg Maximum permitted angle, in degrees, between the mean
    ///                     acceleration vector and the positive Z axis. Defaults to 2.
    /// @param max_gyro_delta_dps Maximum permitted gyro peak-to-peak range
    ///                           (maximum minus minimum), in degrees per second,
    ///                           on any axis. Defaults to 2.
    /// @return Calibration status indicating whether bias was updated.
    /// @retval CALI_OK Checks passed and the computed offsets were stored in bias.
    /// @retval CALI_ERR_MOVING A gyro peak-to-peak range exceeds its limit, or the
    ///                        mean acceleration magnitude is outside 0.85 to 1.15 g.
    /// @retval CALI_ERR_NOT_FLAT Mean acceleration has a nonpositive Z component,
    ///                          or its tilt exceeds max_tilt_deg.
    /// @pre begin() must have completed successfully. Keep the sensor stationary
    ///      and level, with the positive Z axis measuring approximately +1 g.
    /// @note Blocking operation. A failed calibration preserves the existing bias.
    ///       Successful accel correction targets (0, 0, +1 g), retaining gravity.
    ///       A single pose cannot separate mounting tilt from accelerometer bias.
    CaliStatus calibrate(uint16_t samples = 500, float max_tilt_deg = 2.0f, float max_gyro_delta_dps = 2.0f);

private:
    uint8_t _cs_pin;
    float gyro_lsb_per_dps = 16.4f;
    float accel_lsb_per_g  = 2048.0f;

    // Helper functions (Low level functions)
    /// @brief Writes one sensor register using the initialization SPI settings.
    /// @param reg Register address; bit 7 is cleared to select a write operation.
    /// @param value Unsigned 8-bit value to write.
    /// @return None. The write is not verified by readback.
    /// @pre The SPI bus and chip-select GPIO must already be initialized.
    void imu_write_reg(uint8_t reg, uint8_t value);

    /// @brief Reads one sensor register using the initialization SPI settings.
    /// @param reg Register address; bit 7 is set to select a read operation.
    /// @return The unsigned 8-bit value received from the register.
    /// @pre The SPI bus and chip-select GPIO must already be initialized.
    /// @note The returned value does not include a separate transfer-error status.
    uint8_t imu_read_reg(uint8_t reg);

    /// @brief Reads consecutive sensor registers in one transaction at the data SPI clock.
    /// @param reg Starting register address; bit 7 is set for the read operation.
    /// @param[out] buffer Destination buffer with room for at least len bytes.
    /// @param len Number of consecutive bytes to receive.
    /// @return None. Received bytes are written into buffer.
    /// @pre The SPI bus and chip-select GPIO must already be initialized, and
    ///      buffer must be valid whenever len is greater than zero.
    void burst_read(uint8_t reg, uint8_t *buffer, uint8_t len);

    /// @brief Enables the sensor's optional data-ready interrupt output.
    /// @return None.
    /// @pre begin() must have completed successfully.
    /// @note Takes no arguments. Configures an active-high, push-pull pulse and
    ///       clears interrupt status on any register read. Existing status is
    ///       cleared, and interrupt-enable settings are replaced with data-ready only.
    /// @note Configures the sensor only; it does not attach an ESP32 GPIO ISR.
    ///       This private helper is not called automatically by begin().
    void enableDataReadyInterrupt();
};

#endif // IMU_ICM20602_H
