#include <cassert>
#include <cmath>
#include "../firmware/drive_controller/control_math.h"

int main() {
    auto straight = wheel_targets(0.05f, 0, 0.0367f, 0.239f, 20);
    assert(std::fabs(straight.left - straight.right) < 1e-5f);
    auto turn = wheel_targets(0, 0.6f, 0.0367f, 0.239f, 20);
    assert(turn.left < 0 && turn.right > 0);
    assert(std::fabs(turn.left + turn.right) < 1e-5f);
    auto limited = wheel_targets(0.075f, 0.6f, 0.0367f, 0.239f, 20);
    assert(std::fabs(limited.left) <= 20.001f && std::fabs(limited.right) <= 20.001f);
    assert(std::fabs(encoder_rpm(351, 3510, 0.1f) - 60) < 1e-4f);
    assert(encoder_rpm(1, 3510, 0) == 0);
    PI p(2, 10, 100);
    for (int i = 0; i < 1000; ++i) assert(std::fabs(p.update(20, -100, 0.02f)) <= 100);
    assert(p.update(0, 10, 0.02f) == 0 && p.integral == 0);
}
