#include <stdint.h>

#ifndef IMU_ICM20602_H
#define IMU_ICM20602_H

//SPI settings for IMU
#define IMU_SPI_INIT_HZ     1000000
#define IMU_SPI_DATA_HZ     8000000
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

    IMU();

    /// @brief Initializes the IMU hardware interface, verifies device identity, and applies configuration parameters.
    /// @param cs_pin The GPIO pin used for SPI Chip Select (CS).
    /// @param cfg Configuration structure containing sample rate divisor, DLPF modes, and full-scale ranges.
    /// @return `true` if WHO_AM_I matches and configuration succeeded; `false` if connection failed.
    bool begin(uint8_t cs_pin, const IMU_Config_t &cfg = IMU_Config_t());

    /// @brief Reads raw sensor registers via burst SPI read and converts them into physical units (g, dps, °C).
    /// @note Fetches 14 consecutive bytes starting from `REG_ACCEL_XOUT_H`:
    ///       - Accel X, Y, Z (6 bytes)
    ///       - Temperature (2 bytes)
    ///       - Gyro X, Y, Z (6 bytes)
    ///       Populates both `raw_data` (uncalibrated 16-bit integers) and `data` (scaled engineering units).
    void update();

    /// @brief Calibrates accelerometer and gyroscope zero-rate / zero-g offsets while checking for motion and tilt.
    /// @param samples Number of sensor read iterations to average over (each sampled with a 2 ms delay).
    /// @param max_tilt_deg Maximum permissible tilt angle (in degrees) from the horizontal plane along the X/Y axes.
    /// @param max_gyro_delta_dps Maximum allowed peak-to-peak variance (max - min) in degrees per second on any gyro axis during sampling.
    /// @return CaliStatus Calibration outcome:
    ///         - `CALI_OK`: Calibration successful, offsets stored in `bias`.
    ///         - `CALI_ERR_MOVING`: Motion detected (gyro peak-to-peak variation exceeded `max_gyro_delta_dps`, or   resultant gravity magnitude deviated from ~1g).
    ///         - `CALI_ERR_NOT_FLAT`: Sensor exceeds the horizontal tilt angle threshold defined by `max_tilt_deg`.
    CaliStatus calibrate(uint16_t samples = 500, float max_tilt_deg = 2.0f, float max_gyro_delta_dps = 2.0f);

private:
    uint8_t _cs_pin;
    float gyro_lsb_per_dps = 16.4f;
    float accel_lsb_per_g  = 2048.0f;

    // Helper functions (Low level functions)
    /// @brief Writes a value to a specified register
    /// @param reg The register address
    /// @param value The value to write
    void imu_write_reg(uint8_t reg, uint8_t value);

    /// @brief Reads a value from a specified register
    /// @param reg The register address
    /// @return The value read from the register
    uint8_t imu_read_reg(uint8_t reg);

    /// @brief Reads multiple consecutive bytes from an IMU register over SPI in burst mode.
    /// @param reg The starting register address (bit 7 will be automatically set to indicate a read operation).
    /// @param buffer Pointer to the destination array where the received bytes will be stored.
    /// @param len Number of consecutive bytes to read into the buffer.
    void burst_read(uint8_t reg, uint8_t *buffer, uint8_t len);
};

#endif // IMU_ICM20602_H
