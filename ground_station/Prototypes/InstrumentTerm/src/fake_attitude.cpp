#include "fake_attitude.hpp"

#include <cmath>

namespace {

/// -π...π に直す
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

}  // namespace

Attitude fake_attitude(double t) {
    Attitude a;
    a.target_roll = 0.35 * std::sin(t * 0.9);
    a.target_pitch = 0.20 * std::sin(t * 0.6);
    a.roll = 0.35 * std::sin(t * 0.9 - 0.25) + 0.02 * std::sin(t * 11);
    a.pitch = 0.20 * std::sin(t * 0.6 - 0.2) + 0.015 * std::sin(t * 9);
    // ヨーは ±180° をまたぐように動かす
    a.target_yaw = wrap(3.6 * std::sin(t * 0.3));
    a.yaw = wrap(3.6 * std::sin(t * 0.3 - 0.1) + 0.02 * std::sin(t * 7));
    return a;
}
