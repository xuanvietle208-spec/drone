#ifndef KALMAN_H
#define KALMAN_H

#ifndef M_PI 
#define M_PI 3.14159265358979323846f
#endif

#ifndef RAD_TO_DEG
#define RAD_TO_DEG (180.0f / M\_PI)
#endif

typedef struct {
    float accel_roll_deg    = 0.0f;
    float accel_pitch_deg   = 0.0f;

    float gyro_roll_deg     = 0.0f;
    float gyro_pitch_deg    = 0.0f;
    float gyro_yaw_deg      = 0.0f; 
    
    float kalman_roll_deg   = 0.0f;
    float kalman_pitch_deg  = 0.0f;
} IMU_Angles_t;

class Kalman1D {
public:
    
};

#endif // KALMAN_H
