#include <stdint.h>

#ifndef BARO_BMP388_H
#define BARO_BMP388_H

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

class Baro {
public:
    
private:
    BMP388_RawData_t raw_data;
    BMP388_Data_t data;
};


#endif //BARO_BMP388_H