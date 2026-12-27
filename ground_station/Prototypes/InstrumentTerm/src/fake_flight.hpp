#pragma once

#include <array>

/// 画面に出す値。角度は [rad] で、軸の向きはファームと同じ（x前・y左・z上）。
struct FlightData {
    double roll = 0;
    double pitch = 0;
    double yaw = 0;
    double target_roll = 0;
    double target_pitch = 0;
    double target_yaw = 0;
    double throttle = 0;                ///< 0〜1
    std::array<double, 4> duty{};       ///< モーターのデューティ。先頭が M1
    double battery_v = 0;
};

/// にせの値。姿勢は、ゆっくりした揺れに速い小さな揺れを重ねる。t は秒。
FlightData fake_flight(double t);
