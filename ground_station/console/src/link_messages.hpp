#pragma once

#include <sys/types.h>

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <variant>

/// 通信係（GSLink）とやり取りする中身。正本は Swift の GSShared/LinkMessages.swift で、
/// ここには画面で使う項目だけを写してある。

/// 機体の状態（ファームの flight_state.h と同じ番号）
enum class DroneState : std::uint8_t { boot = 0, wait_comm = 1, standby = 2, flight = 3, descent = 4, estop = 5 };

/// 機体のログ1件（LogRecord.swift）。角度は [rad] で、順番は roll, pitch, yaw。
struct LogRecord {
    std::uint8_t state = 0;  ///< DroneState の番号。知らない番号が来ることもある
    std::uint8_t estop_reason = 0;
    std::uint8_t descent_reason = 0;
    std::uint8_t takeover_reason = 0;
    std::uint8_t active_controller = 0;  ///< 0 が PID、1 が方策
    std::uint8_t flags = 0;              ///< log_flag の組み合わせ
    std::uint16_t battery_mv = 0;
    std::uint16_t proc_us = 0;
    std::uint16_t int1_missed = 0;
    std::uint32_t dropped_total = 0;
    std::array<double, 3> attitude{};
    std::array<double, 3> target_attitude{};
    std::array<double, 4> duty{};  ///< 先頭が M1

    bool is(DroneState s) const { return state == static_cast<std::uint8_t>(s); }
    bool has(std::uint8_t flag) const { return (flags & flag) != 0; }
};

namespace log_flag {
inline constexpr std::uint8_t motors_on = 1 << 0;
inline constexpr std::uint8_t mixer_saturated = 1 << 1;
}  // namespace log_flag

/// 機体へ送っている操縦（ControlCommand）
struct ControlCommand {
    double throttle = 0;      ///< 0〜1
    std::uint32_t flags = 0;  ///< control_flag の組み合わせ
};

namespace control_flag {
inline constexpr std::uint32_t arm = 1 << 0;
inline constexpr std::uint32_t disarm = 1 << 1;
inline constexpr std::uint32_t estop = 1 << 2;
inline constexpr std::uint32_t takeover_pid = 1 << 3;
}  // namespace control_flag

/// コントローラーのスティックの生の値（-1〜1）
struct Sticks {
    double left_x = 0;
    double left_y = 0;
    double right_x = 0;
    double right_y = 0;
};

/// 機体とのやり取りの様子（DroneLinkStatus）
struct DroneLink {
    std::optional<std::string> host;  ///< 送り先の機体の IP（未設定なら無い）
    std::string sending;              ///< "nothing" / "control" / "watch"
    std::uint64_t records = 0;
    std::uint64_t missing_records = 0;
    std::uint64_t duplicate_packets = 0;
    std::uint64_t bad_packets = 0;
    std::optional<double> last_log_age_s;  ///< 最後にログを受けてからの時間（一度も無ければ無い）
    std::optional<LogRecord> latest;
};

/// 飛行の記録の様子（RecordingStatus）
struct Recording {
    bool active = false;
    std::optional<std::string> file;
    double seconds = 0;
    std::uint64_t bytes = 0;
    std::optional<std::string> error;
};

/// 通信係から 50Hz で届く状態（LinkStatus）
struct LinkStatus {
    std::uint32_t seq = 0;
    bool controller_connected = false;
    std::optional<std::string> controller_name;
    std::uint32_t controller_disconnects = 0;
    Sticks sticks;
    std::optional<ControlCommand> command;  ///< コントローラーが無ければ無い
    bool estop_latched = false;             ///< 非常停止の旗を送り続けている
    double max_tick_late_ms = 0;
    DroneLink drone;
    Recording recording;
};

/// 機体から読めたパラメータの値（番号 → 値）。まだ読めていない番号は無い。
using ParamValues = std::map<int, double>;

/// 通信係 → 画面
using LinkMessage = std::variant<LinkStatus, ParamValues>;

/// 画面 → 通信係（LinkRequest のうち、この画面が使うもの）
namespace request {
struct Shutdown {};
struct ClearEstop {};
struct SetDroneHost {
    std::string host;
};
struct StartRecording {};
struct StopRecording {};
/// この pid の画面が終わったら、通信係も終わる
struct ExitWithScreen {
    pid_t pid;
};
}  // namespace request

using LinkRequest = std::variant<request::Shutdown, request::ClearEstop, request::SetDroneHost,
                                 request::StartRecording, request::StopRecording, request::ExitWithScreen>;
