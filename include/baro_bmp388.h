#include <stdint.h>

#ifndef BARO_BMP388_H
#define BARO_BMP388_H

// BMP388 I2C addresses (selected by SDO)
#define BMP388_I2C_ADDR_LOW    0x76
#define BMP388_I2C_ADDR_HIGH   0x77

// BMP388 identification and status registers
#define BMP388_REG_CHIP_ID     0x00
#define BMP388_REG_ERR         0x02
#define BMP388_REG_STATUS      0x03
#define BMP388_CHIP_ID_VALUE   0x50

// BMP388 data and calibration registers
#define BMP388_REG_PRESS_XLSB  0x04
#define BMP388_REG_CALIB_DATA  0x31

// BMP388 configuration registers
#define BMP388_REG_INT_CTRL    0x19
#define BMP388_REG_PWR_CTRL    0x1B
#define BMP388_REG_OSR         0x1C
#define BMP388_REG_ODR         0x1D
#define BMP388_REG_CONFIG      0x1F
#define BMP388_REG_CMD         0x7E

enum class BMP388_OSR : uint8_t {
    X1  = 0,
    X2  = 1,
    X4  = 2,
    X8  = 3,
    X16 = 4,
    X32 = 5
};

enum class BMP388_IIR : uint8_t {
    OFF      = 0,
    COEFF_1  = 1,
    COEFF_3  = 2,
    COEFF_7  = 3,
    COEFF_15 = 4,
    COEFF_31 = 5,
    COEFF_63 = 6,
    COEFF_127 = 7
};

enum class BMP388_ODR : uint8_t {
    HZ_200  = 0,
    HZ_100  = 1,
    HZ_50   = 2,
    HZ_25   = 3,
    HZ_12_5 = 4
};

enum class BMP388_Status : uint8_t {
    OK,
    NOT_INITIALIZED,
    NO_NEW_DATA,
    WRONG_CHIP_ID,
    INVALID_CONFIG,
    SENSOR_ERROR,
    TIMEOUT
};

typedef struct {
    uint32_t raw_press = 0;
    uint32_t raw_temp = 0;
} BMP388_RawData_t;

typedef struct {
    double press_pa = 0.0;
    double temp_c = 0.0;
} BMP388_Data_t;

struct BMP388_Config {
    BMP388_OSR pressure_osr    = BMP388_OSR::X8;
    BMP388_OSR temperature_osr = BMP388_OSR::X1;
    BMP388_IIR iir            = BMP388_IIR::COEFF_3;
    BMP388_ODR odr            = BMP388_ODR::HZ_50;
    bool data_ready_interrupt = false;
};

// Factory calibration coefficients after conversion to floating point
typedef struct {
    double par_t1, par_t2, par_t3;
    double par_p1, par_p2, par_p3, par_p4;
    double par_p5, par_p6, par_p7, par_p8;
    double par_p9, par_p10, par_p11;
} BMP388_CalibData_t;

/// @brief I2C driver for BMP388 in normal mode.
class Baro {
public:
    /// @brief Initializes Wire, checks the chip ID and configures continuous measurement.
    /// @param address 0x76 for SDO connected to GND, 0x77 for SDO connected to VDDIO.
    /// @param cfg Oversampling, IIR filter, output data rate and data-ready interrupt.
    /// @return OK on success. A failed begin() leaves the driver uninitialized.
    /// @note For custom ESP32 pins, call Wire.begin(sda, scl) before begin().
    ///       Enabling the interrupt only configures the sensor's INT pin.
    BMP388_Status begin(uint8_t address = BMP388_I2C_ADDR_LOW, const BMP388_Config &cfg = BMP388_Config());

    /// @brief Reads and compensates one pressure/temperature sample without waiting for conversion.
    /// @return OK for a new sample, NO_NEW_DATA if either channel is not ready, or an error.
    /// @note Only a successful update() replaces the cached sample.
    BMP388_Status update();

    /// @brief Returns the latest compensated pressure in Pa and temperature in degrees Celsius.
    /// @pre begin() and at least one update() must have returned OK.
    BMP388_Data_t getRealData() const;

    /// @brief Returns the two 24-bit ADC readings from the same sample as getRealData().
    BMP388_RawData_t getRawData() const;

private:
    BMP388_RawData_t _raw_data{};
    BMP388_Data_t _data{};
    BMP388_CalibData_t _calib{};
    uint8_t _address = BMP388_I2C_ADDR_LOW;
    bool _initialized = false;

    BMP388_Status waitCommandReady();
    bool readCalibrationData();
    double compensateTemperature(uint32_t raw_temp) const;
    double compensatePressure(uint32_t raw_press, double temp_c) const;

    // Helper functions (Low level functions)
    bool bmp388_write_reg(uint8_t reg, uint8_t value);
    bool bmp388_read_reg(uint8_t reg, uint8_t &value);
    bool burst_read(uint8_t reg, uint8_t *buffer, uint8_t len);
};


#endif //BARO_BMP388_H
