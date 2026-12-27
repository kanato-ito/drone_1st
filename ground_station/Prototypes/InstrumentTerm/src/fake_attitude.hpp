#pragma once

/// 姿勢と目標 [rad]。軸の向きはファームと同じ（x前・y左・z上）。
struct Attitude {
    double roll = 0;
    double pitch = 0;
    double yaw = 0;
    double target_roll = 0;
    double target_pitch = 0;
    double target_yaw = 0;
};

/// にせの姿勢。ゆっくりした揺れに、速い小さな揺れを重ねる。t は秒。
Attitude fake_attitude(double t);
