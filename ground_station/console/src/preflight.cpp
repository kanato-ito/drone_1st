#include "preflight.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>

#include "flight_view.hpp"

namespace {

constexpr double kStickCenter = 0.10;  ///< 中央とみなす範囲。通信係の遊び（Pilot.swift の stickDeadzone）と同じ

/// 1項目を確かめた結果
struct Result {
    bool ok = false;
    std::string value;   ///< 合格したときに出す値
    std::string reason;  ///< 合格できない理由（日本語）
    bool caution = false;  ///< 先へ進んでよいが、注意が要る（理由は reason）
};

Result check_link_app(const LinkState& link) {
    const std::string alert = helper_alert(link);
    return {.ok = alert.empty(), .value = "GSLink", .reason = alert};
}

Result check_gamepad(const LinkState& link) {
    const LinkStatus s = link.status.value_or(LinkStatus{});
    return {.ok = s.controller_connected, .value = s.controller_name.value_or("connected"), .reason = kNoController};
}

Result check_sticks(const LinkState& link) {
    const Sticks s = link.status.value_or(LinkStatus{}).sticks;
    const std::array axes = {s.left_x, s.left_y, s.right_x, s.right_y};
    const bool centered = std::ranges::all_of(axes, [](double v) { return std::abs(v) <= kStickCenter; });
    return {.ok = link.status && centered, .value = "centered", .reason = "スティックが中央に戻っていません"};
}

Result check_estop(const LinkState& link) {
    return {.ok = link.status && !link.status->estop_latched, .value = "not pressed", .reason = "非常停止を送信中です"};
}

Result check_drone(const LinkState& link) {
    const std::string alert = drone_alert(link);
    const bool ok = link.status && link.status->drone.host && alert.empty();
    return {.ok = ok, .value = ok ? *link.status->drone.host : "", .reason = alert};
}

/// ファームは、IMU の準備に失敗すると BOOT から ESTOP に行く。そのどちらでもなければ、IMU は返事をしている。
Result check_imu(const LinkState& link) {
    const LogRecord* record = fresh_record(link);
    const bool ok = record != nullptr && !record->is(DroneState::boot) && !record->is(DroneState::estop);
    return {.ok = ok, .value = "responding", .reason = "機体の起動が終わっていません"};
}

Result check_params(const LinkState& link) {
    const auto has_value = [&link](const ParamDef& def) {
        const auto found = link.params->entries.find(def.id);
        return found != link.params->entries.end() && found->second.value;
    };
    const bool ok = params_connected(link) && std::ranges::all_of(all_params(), has_value);
    return {.ok = ok, .value = std::format("{} values", all_params().size()), .reason = "機体の設定をまだ読めていません"};
}

/// 電圧が低くても先へは進む。USB の電源だけの机上の確認で止まらないようにするため。
Result check_battery(const LinkState& link) {
    const auto telemetry = make_flight_view(link).telemetry;
    if (!telemetry) return {.reason = "電池の電圧が届いていません"};
    const bool low = battery_is_low(link);
    return {.ok = true,
            .value = std::format("{:.2f} V", telemetry->battery_v),
            .reason = low ? kBatteryLow : "",
            .caution = low};
}

Result check_motors(const LinkState& link) {
    const LogRecord* record = fresh_record(link);
    return {.ok = record != nullptr && !record->has(log_flag::motors_on),
            .value = "all stopped",
            .reason = "モーターが止まっていません"};
}

Result check_standby(const LinkState& link) {
    const LogRecord* record = fresh_record(link);
    return {.ok = record != nullptr && record->is(DroneState::standby),
            .value = "ready",
            .reason = "機体が STANDBY になっていません"};
}

struct Check {
    CheckId id;
    const char* name;
    const char* doing;     ///< 点検中の表示
    const char* headline;  ///< 点検中に大きく出す文
    Result (*run)(const LinkState&);
};

/// 点検の表。並びは CheckId と同じ。
constexpr std::array kChecks = {
    Check{CheckId::link_app, "link app", "starting", "Starting GSLink", check_link_app},
    Check{CheckId::gamepad, "gamepad", "searching", "Looking for the gamepad", check_gamepad},
    Check{CheckId::sticks, "sticks", "checking", "Checking sticks", check_sticks},
    Check{CheckId::estop, "e-stop", "checking", "Checking e-stop", check_estop},
    Check{CheckId::drone, "drone", "searching", "Connecting to the drone", check_drone},
    Check{CheckId::imu, "imu", "waiting for reply", "Waiting for the IMU", check_imu},
    Check{CheckId::params, "params", "reading", "Reading parameters", check_params},
    Check{CheckId::battery, "battery", "measuring", "Measuring battery", check_battery},
    Check{CheckId::motors, "motors", "checking", "Checking motors", check_motors},
    Check{CheckId::standby, "standby", "waiting", "Waiting for STANDBY", check_standby},
};

constexpr bool in_id_order() {
    for (std::size_t i = 0; i < kChecks.size(); ++i) {
        if (kChecks[i].id != static_cast<CheckId>(i)) return false;
    }
    return true;
}
static_assert(in_id_order(), "点検の表は CheckId の順に並べる");

}  // namespace

std::size_t Preflight::total() { return kChecks.size(); }

void Preflight::update(const LinkState& link, double now_ms) {
    std::vector<Result> results;
    for (const Check& check : kChecks) results.push_back(check.run(link));
    const auto first_failed = std::ranges::find(results, false, &Result::ok);
    const auto good = static_cast<std::size_t>(first_failed - results.begin());  // 上から続けて条件を満たす数

    if (good < passed_) {
        passed_ = good;
        changed_ms_ = now_ms;
    } else if (good > passed_ && now_ms - changed_ms_ >= kStepMs) {
        ++passed_;
        changed_ms_ = now_ms;
    }

    lines_.clear();
    for (std::size_t i = 0; i < kChecks.size(); ++i) {
        CheckLine line{.name = kChecks[i].name};
        if (i < passed_) {
            line.state = results[i].caution ? CheckLine::State::caution : CheckLine::State::passed;
            line.result = results[i].value;
            if (results[i].caution) line.reason = results[i].reason;
        } else if (i == passed_) {
            line.state = CheckLine::State::checking;
            line.result = kChecks[i].doing;
            if (!results[i].ok && now_ms - changed_ms_ >= kStuckMs) line.reason = results[i].reason;
        }
        lines_.push_back(line);
    }
}

std::string Preflight::headline() const { return all_passed() ? "Ready" : kChecks[passed_].headline; }
