#ifndef KALMAN_H
#define KALMAN_H

class Kalman1D {
public:
    /// @brief Sets the initial angle and resets its error variance to 9 deg^2.
    /// @param initial_angle Initial angle in degrees, typically obtained from
    ///                      the accelerometer while the sensor is stationary.
    /// @return None. Replaces the previous filter state.
    /// @note The angle is stored as supplied; it is not clamped or normalized.
    void reset(float initial_angle);
    
    /// @brief Predicts the angle from angular rate, then corrects it with a measured angle.
    /// @param rate_dps Angular rate of the estimated angle, in degrees per second,
    ///                 with known gyro bias already removed.
    /// @param measure_deg Measured angle in degrees, typically calculated from
    ///                    the accelerometer in the same axis and sign convention.
    /// @param dt Elapsed time since the previous update, in seconds; must be positive.
    /// @return Updated angle estimate in degrees. The result is not constrained
    ///         to the interval from -180 to +180 degrees.
    /// @pre All arguments must be finite. Initialize with reset() when the
    ///      starting angle is known; inputs are not validated internally.
    /// @note Assumes a gyro-rate noise standard deviation of 1 deg/s and a
    ///       measured-angle noise standard deviation of 3 degrees.
    ///       The innovation is adjusted by one turn when it exceeds +/-180 degrees;
    ///       arbitrary multi-turn differences are not fully normalized.
    float update(float rate_dps, float measure_deg, float dt);

private: 
    float angle = 0.0f;
    float variance = 9.0f;
};

#endif // KALMAN_H
