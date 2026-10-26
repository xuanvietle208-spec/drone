#include <kalman.h>

void Kalman1D::reset(float initial_angle) {
    angle = initial_angle;
    variance = 3.0f * 3.0f;
}

float Kalman1D::update(float rate_dps, float measure_deg, float dt) {
    angle += rate_dps * dt;
    variance += dt * dt * 1.0f * 1.0f;

    float error = measure_deg - angle;

    if(error > 180.0f) error -= 360.0f;
    if(error < -180.0f) error += 360.0f;

    float gain = variance / (variance + 3.0f * 3.0f);

    angle += gain * error;
    variance *= 1.0f - gain;

    return angle;
}