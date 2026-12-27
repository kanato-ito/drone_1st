#include "fake_flight.hpp"

#include <algorithm>
#include <cmath>

namespace {

/// -π...π に直す
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

}  // namespace

FlightData fake_flight(double t) {
    FlightData a;
    a.target_roll = 0.35 * std::sin(t * 0.9);
    a.target_pitch = 0.20 * std::sin(t * 0.6);
    a.roll = 0.35 * std::sin(t * 0.9 - 0.25) + 0.02 * std::sin(t * 11);
    a.pitch = 0.20 * std::sin(t * 0.6 - 0.2) + 0.015 * std::sin(t * 9);
    // ヨーは ±180° をまたぐように動かす
    a.target_yaw = wrap(3.6 * std::sin(t * 0.3));
    a.yaw = wrap(3.6 * std::sin(t * 0.3 - 0.1) + 0.02 * std::sin(t * 7));
    // スロットルは 0% と 100% で少し止まる
    a.throttle = std::clamp(0.5 + 0.55 * std::sin(t * 0.4), 0.0, 1.0);
    for (std::size_t i = 0; i < a.duty.size(); ++i) {
        const double roll_sign = i < 2 ? 1 : -1;
        const double pitch_sign = i % 2 == 0 ? 1 : -1;
        const double duty = 0.55 * a.throttle + 0.12 * roll_sign * a.roll + 0.10 * pitch_sign * a.pitch;
        a.duty[i] = std::clamp(duty, 0.0, 0.6);
    }
    // 電圧は、警告の値をときどき下回る
    a.battery_v = 3.85 + 0.35 * std::sin(t * 0.25);
    return a;
}
