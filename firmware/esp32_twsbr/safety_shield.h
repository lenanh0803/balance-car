#ifndef SAFETY_SHIELD_H
#define SAFETY_SHIELD_H

/*
 * Independent 3-Level Supervisory Safety Shield for ESP32 (ME6615 - R7)
 * Level 3: Hard E-Stop cutoff (|theta| > 45 deg, Vbat < 9.9 V, IMU timeout > 50 ms)
 * Level 2: Envelope fallback to certified LQR when |theta| >= 18 deg and RL pushes wrong sign
 * Level 1: Voltage saturation |u| <= U_MAX and slew-rate limit |du| <= DU_MAX
 */

#include <math.h>
#include <stdbool.h>

#define SHIELD_U_MAX        11.1f
#define SHIELD_DU_MAX       3.5f
#define SHIELD_THETA_WARN   0.314159f   // 18 deg
#define SHIELD_THETA_FAIL   0.785398f   // 45 deg
#define SHIELD_VBAT_MIN     9.9f        // LiPo 3S cutoff
#define SHIELD_IMU_TIMEOUT  50          // ms

typedef struct {
    float u_prev;
    bool estop_latched;
    bool l2_latched;
    int last_level;
    unsigned long l2_interventions;
} SafetyShieldState;

static inline void shield_reset(SafetyShieldState* s) {
    s->u_prev = 0.0f;
    s->estop_latched = false;
    s->l2_latched = false;
    s->last_level = 0;
    s->l2_interventions = 0;
}

static inline float shield_clip(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float shield_filter(
    SafetyShieldState* s,
    float u_cmd,
    float u_lqr_fallback,
    float theta,
    float theta_dot,
    float v_bat,
    unsigned long imu_age_ms
) {
    s->last_level = 0;

    // Level 3: Hard E-Stop
    if (s->estop_latched || fabsf(theta) > SHIELD_THETA_FAIL ||
        v_bat < SHIELD_VBAT_MIN || imu_age_ms > SHIELD_IMU_TIMEOUT) {
        s->estop_latched = true;
        s->u_prev = 0.0f;
        s->last_level = 3;
        return 0.0f;
    }

    float u_work = shield_clip(u_cmd, -SHIELD_U_MAX, SHIELD_U_MAX);

    // Level 2: Safe-envelope supervisory fallback with Schmitt-trigger hysteresis
    if (s->l2_latched && fabsf(theta) < 0.105f && fabsf(theta_dot) < 0.5f) {
        s->l2_latched = false;
    }
    bool in_danger = s->l2_latched ||
                     (fabsf(theta) >= SHIELD_THETA_WARN) ||
                     (fabsf(theta) > 0.22f && (theta * theta_dot > 0.15f));
    if (in_danger) {
        bool opposes = (u_work * u_lqr_fallback < 0.0f);
        bool too_weak = (fabsf(u_work) < 0.65f * fabsf(u_lqr_fallback));
        if (s->l2_latched || opposes || too_weak) {
            u_work = u_lqr_fallback;
            s->l2_latched = true;
            s->last_level = 2;
            s->l2_interventions++;
        }
    }

    // Level 1: Slew-rate & saturation limiter (bypassed during L2 emergency rescue)
    float u_sat = shield_clip(u_work, -SHIELD_U_MAX, SHIELD_U_MAX);
    float du = u_sat - s->u_prev;
    float u_safe = u_sat;
    if (s->last_level != 2 && fabsf(du) > SHIELD_DU_MAX) {
        u_safe = s->u_prev + ((du > 0.0f) ? SHIELD_DU_MAX : -SHIELD_DU_MAX);
        if (s->last_level == 0) s->last_level = 1;
    }
    s->u_prev = u_safe;
    return u_safe;
}

#endif // SAFETY_SHIELD_H
