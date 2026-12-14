#include <cassert>
#include <cmath>
#include "slam_bot/odometry.hpp"
using namespace slam_bot;
void near(double a, double b) { assert(std::abs(a - b) < 1e-9); }
int main() {
    Pose p;
    integrate(p, wheel_motion(1, 1, 0.239));
    near(p.x, 1); near(p.y, 0); near(p.yaw, 0);
    p = {};
    integrate(p, wheel_motion(-pi * 0.239 / 4, pi * 0.239 / 4, 0.239));
    near(p.x, 0); near(p.y, 0); near(p.yaw, pi / 2);
    integrate(p, wheel_motion(1, 1, 0.239));
    near(p.x, 0); near(p.y, 1);
    p = {};
    integrate(p, {pi / 2, pi / 2});
    near(p.x, 1); near(p.y, 1); near(p.yaw, pi / 2);
    p = {};
    integrate(p, wheel_motion(-1, -1, 0.239));
    near(p.x, -1); near(p.y, 0);
    near(tick_distance(3510, 0.0367, 3510), 2 * pi * 0.0367);
}
