#pragma once

#include <sys/types.h>

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "param_table.hpp"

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

/// コントローラーのうち、画面の操作に使うボタン。操縦のボタンとは重ねない。
/// - A は、通信係が画面に渡した分だけ（その間、アームには使われない）。
/// - X だけは重ねてよい。機体へもディスアームが送られるが、確認を出せる STANDBY では何も起きず、
///   もし飛行中に確認が残っていても、ディスアームが効くほうが安全なため。
/// - B（非常停止）は、画面では使わない。
struct ScreenButtons {
    bool right_shoulder = false;
    bool dpad_up = false;
    bool dpad_down = false;
    bool dpad_left = false;
    bool dpad_right = false;
    bool a = false;
    bool x = false;
    double left_trigger = 0;  ///< 引き具合。0〜1
    double right_trigger = 0;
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
    ScreenButtons screen_buttons;
    std::optional<ControlCommand> command;  ///< コントローラーが無ければ無い
    bool estop_latched = false;             ///< 非常停止の旗を送り続けている
    double max_tick_late_ms = 0;
    DroneLink drone;
    Recording recording;
};

/// まだ送る順番を待っているだけのときに、通信係が入れる説明
inline constexpr const char* kWaitingToSend = "送信待ち";

/// 最後に送った変更と、その結果（ParamWriteResult）
struct ParamWriteResult {
    float requested = 0;
    std::optional<std::uint8_t> result_code;  ///< 機体の返事。0 が受け付け。返事が無ければ無い
    std::optional<std::string> message;       ///< 返事が無いときの説明
    std::uint32_t serial = 0;                 ///< 変更のたびに増える番号。自分の送った分の返事かを見分ける

    bool accepted() const { return result_code == 0; }
};

/// 1項目の様子（ParamEntry）
struct ParamEntry {
    std::optional<float> value;  ///< 機体の今の値。読めていなければ無い
    bool pending = false;        ///< 返事待ち
    std::optional<std::string> read_error;
    std::optional<ParamWriteResult> last_write;
};

/// 設定の接続の様子
enum class ParamConnection { no_host, connecting, connected, failed };

/// パラメータの全体の様子（ParamStatus）。変わったときと、0.5 秒ごとに届く。
struct ParamStatus {
    ParamConnection connection = ParamConnection::no_host;
    std::string failure;  ///< つながらない理由
    std::optional<std::string> host;
    std::map<std::uint16_t, ParamEntry> entries;
    bool drone_rebooted = false;  ///< 機体が再起動した。画面が「見た」を送るまで立っている
    std::uint32_t in_flight = 0;  ///< 返事待ちの数
    std::uint32_t queued = 0;     ///< 送る順番を待っている数
};

/// 通信係 → 画面
using LinkMessage = std::variant<LinkStatus, ParamStatus>;

/// 画面 → 通信係（LinkRequest のうち、この画面が使うもの）
namespace request {
struct Shutdown {};
struct ClearEstop {};
struct SetDroneHost {
    std::string host;
};
/// A を画面の「決定」に使うか
struct UseAForScreen {
    bool on = false;
};
struct StartRecording {};
struct StopRecording {};
/// 読む。空なら全部
struct ReadParams {
    std::vector<std::uint16_t> ids;
};
struct WriteParams {
    std::vector<ParamWrite> writes;
};
/// 「機体が再起動して既定値に戻った」の知らせを見た
struct AcknowledgeReboot {};
/// この pid の画面が終わったら、通信係も終わる
struct ExitWithScreen {
    pid_t pid;
};
}  // namespace request

using LinkRequest = std::variant<request::Shutdown, request::ClearEstop, request::SetDroneHost,
                                 request::StartRecording, request::StopRecording, request::ExitWithScreen,
                                 request::ReadParams, request::WriteParams, request::AcknowledgeReboot,
                                 request::UseAForScreen>;
