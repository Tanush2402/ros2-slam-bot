#pragma once
#include <cmath>
#include <cstdint>

inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

struct WheelTargets { float left, right; };

inline WheelTargets wheel_targets(float v, float w, float r, float track, float max_rpm) {
    const float factor = 60.0f / (6.28318530718f * r);
    WheelTargets t{(v - track * w * 0.5f) * factor,
                   (v + track * w * 0.5f) * factor};
    float peak = std::fmax(std::fabs(t.left), std::fabs(t.right));
    if (peak > max_rpm) {
        t.left *= max_rpm / peak;
        t.right *= max_rpm / peak;
    }
    return t;
}

inline float encoder_rpm(int32_t delta, float cpr, float dt) {
    return dt > 0 && cpr > 0 ? 60.0f * delta / (cpr * dt) : 0.0f;
}

struct PI {
    float kp, ki, limit, integral;
    PI(float p, float i, float lim) : kp(p), ki(i), limit(lim), integral(0) {}
    void reset() { integral = 0; }
    float update(float target, float measured, float dt) {
        if (std::fabs(target) < 0.05f || dt <= 0) { reset(); return 0; }
        const float error = target - measured;
        const float next = clampf(integral + ki * error * dt, -limit, limit);
        const float raw = kp * error + next;
        if ((raw <= limit && raw >= -limit) || (raw > limit && error < 0) ||
            (raw < -limit && error > 0)) integral = next;
        return clampf(kp * error + integral, -limit, limit);
    }
};
