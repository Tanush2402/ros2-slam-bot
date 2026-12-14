#pragma once
#include <cmath>

namespace slam_bot {
constexpr double pi = 3.14159265358979323846;
struct Pose { double x = 0, y = 0, yaw = 0; };
struct Motion { double distance, angle; };
inline Motion wheel_motion(double dl, double dr, double track) {
    return {(dl + dr) / 2.0, (dr - dl) / track};
}
inline double tick_distance(double ticks, double radius, double cpr) {
    return 2.0 * pi * radius * ticks / cpr;
}
inline void integrate(Pose &p, Motion m) {
    const double half = m.angle / 2.0;
    const double scale = std::abs(half) < 1e-9 ? 1.0 : std::sin(half) / half;
    p.x += m.distance * scale * std::cos(p.yaw + half);
    p.y += m.distance * scale * std::sin(p.yaw + half);
    p.yaw = std::remainder(p.yaw + m.angle, 2.0 * pi);
}
}
