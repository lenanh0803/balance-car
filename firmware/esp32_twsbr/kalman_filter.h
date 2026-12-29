#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

/*
 * 2-State Pitch Kalman Filter for ESP32 (ME6615 - R5)
 * Estimates [theta (rad), gyro_bias (rad/s)] at 200 Hz (dt = 0.005 s).
 * Identical equations to simulation/controllers/state_estimator.py.
 */

typedef struct {
    float angle;
    float bias;
    float rate;
    float P[2][2];
    float q_angle;
    float q_bias;
    float r_measure;
} PitchKalman;

static inline void kalman_init(PitchKalman* kf, float theta0) {
    kf->angle = theta0;
    kf->bias = 0.0f;
    kf->rate = 0.0f;
    kf->P[0][0] = 0.01f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;  kf->P[1][1] = 0.01f;
    kf->q_angle = 1e-4f;
    kf->q_bias = 3e-5f;
    kf->r_measure = 3e-3f;
}

static inline void kalman_update(PitchKalman* kf, float theta_acc, float gyro_meas, float dt) {
    // 1. Predict
    kf->rate = gyro_meas - kf->bias;
    kf->angle += dt * kf->rate;

    float P00 = kf->P[0][0], P01 = kf->P[0][1];
    float P10 = kf->P[1][0], P11 = kf->P[1][1];
    kf->P[0][0] = P00 + dt * (dt * P11 - P01 - P10 + kf->q_angle);
    kf->P[0][1] = P01 - dt * P11;
    kf->P[1][0] = P10 - dt * P11;
    kf->P[1][1] = P11 + kf->q_bias * dt;

    // 2. Update
    float S = kf->P[0][0] + kf->r_measure;
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;

    float y = theta_acc - kf->angle;
    kf->angle += K0 * y;
    kf->bias  += K1 * y;

    float P00_t = kf->P[0][0], P01_t = kf->P[0][1];
    kf->P[0][0] -= K0 * P00_t;
    kf->P[0][1] -= K0 * P01_t;
    kf->P[1][0] -= K1 * P00_t;
    kf->P[1][1] -= K1 * P01_t;
}

#endif // KALMAN_FILTER_H
