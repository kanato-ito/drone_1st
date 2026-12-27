#include "flight_view.hpp"

#include <format>
#include <ftxui/screen/string.hpp>
#include <span>

namespace {

constexpr double kFreshLogS = 1.0;   ///< これより古いログは、今の状態として出さない
constexpr double kLateS = 0.2;       ///< 通信がこれより空いたら、切れたと知らせる
constexpr const char* kSpace = "　";  ///< 理由と警告の間（全角の空白）

// ---- 番号を言葉にする（LogRecord.swift の DroneText と同じ順） ----

std::string name_of(std::span<const char* const> names, std::uint8_t number, const char* unknown) {
    return number < names.size() ? names[number] : std::format("{}({})", unknown, number);
}

std::string state_name(std::uint8_t state) {
    constexpr std::array names = {"BOOT", "WAIT COMM", "STANDBY", "FLIGHT", "DESCENT", "ESTOP"};
    return name_of(names, state, "UNKNOWN");
}

std::string estop_reason(std::uint8_t reason) {
    constexpr std::array names = {"なし",           "起動時にIMU無応答", "ウォッチドッグ再起動", "IMU途絶",
                                  "傾きが大きすぎる", "操縦者の非常停止",  "降下して着地",         "降下の時間切れ",
                                  "内部エラー",       "IMU設定の不一致"};
    return name_of(names, reason, "不明");
}

std::string descent_reason(std::uint8_t reason) {
    constexpr std::array names = {"なし", "通信途絶", "電池低下"};
    return name_of(names, reason, "不明");
}

std::string takeover_reason(std::uint8_t reason) {
    constexpr std::array names = {"なし", "傾き", "角速度", "方策の出力が異常", "方策の出力が張りつき",
                                  "方策の計算超過", "人の指示"};
    return name_of(names, reason, "不明");
}

std::string controller_name(std::uint8_t controller) {
    constexpr std::array names = {"PID", "policy"};
    return name_of(names, controller, "unknown");
}

// ---- 届いた値の新しさ ----

/// 通信係からの知らせが途切れていないか
bool helper_alive(const LinkState& link, double limit_s) {
    return link.status && link.status_age_s.value_or(limit_s) < limit_s;
}

/// 最後のログからの時間。通信係が数えた分に、通信係から届いてからの分を足す。一度も無ければ空。
std::optional<double> log_age(const LinkState& link) {
    if (!link.status || !link.status->drone.last_log_age_s) return std::nullopt;
    return *link.status->drone.last_log_age_s + link.status_age_s.value_or(0);
}

/// 今の状態とみなしてよい、新しいログ。無ければ nullptr。
const LogRecord* fresh_record(const LinkState& link) {
    const auto age = log_age(link);
    if (!age || *age >= kFreshLogS || !link.status->drone.latest) return nullptr;
    return &*link.status->drone.latest;
}

bool flying(const LogRecord* record) {
    return record != nullptr && (record->is(DroneState::flight) || record->is(DroneState::descent));
}

/// 機体の IP は決まっているのに、ログが届いていない
bool drone_lost(const LinkState& link) {
    return link.status && link.status->drone.host && log_age(link).value_or(kLateS) >= kLateS;
}

// ---- 画面の部品ごとの値 ----

Limits read_limits(const ParamValues& params) {
    Limits limits;
    const auto take = [&params](int id, double& value) {
        if (const auto found = params.find(id); found != params.end()) value = found->second;
    };
    take(106, limits.arm_throttle);
    take(100, limits.takeover_tilt);
    take(101, limits.estop_tilt);
    take(120, limits.battery_low_v);
    take(53, limits.duty_max);
    return limits;
}

double battery_volts(const LogRecord& record) { return record.battery_mv / 1000.0; }

Telemetry read_telemetry(const LogRecord& r) {
    return {.attitude = {r.attitude[0], r.attitude[1], r.attitude[2]},
            .target = {r.target_attitude[0], r.target_attitude[1], r.target_attitude[2]},
            .duty = r.duty,
            .battery_v = battery_volts(r)};
}

TonedText drone_state(const LogRecord* record) {
    if (record == nullptr) return {"NO LOG", Tone::dim};
    Tone tone = Tone::normal;
    if (record->is(DroneState::flight)) tone = Tone::good;
    if (record->is(DroneState::descent)) tone = Tone::warning;
    if (record->is(DroneState::estop)) tone = Tone::danger;
    return {state_name(record->state), tone};
}

/// 表示灯。ふだんは暗く、注意が要るものだけ色がつく。
std::vector<TonedText> lights(const LinkState& link, const LogRecord* record) {
    const bool has_host = link.status && link.status->drone.host;
    const bool lost = drone_lost(link);
    const bool pad = helper_alive(link, kFreshLogS) && link.status->controller_connected;
    const bool motors = record != nullptr && record->has(log_flag::motors_on);
    const bool saturated = record != nullptr && record->has(log_flag::mixer_saturated);
    const bool taken_over = record != nullptr && record->takeover_reason != 0;
    const std::string controller = record != nullptr ? controller_name(record->active_controller) : "—";
    return {
        {!has_host ? "LINK —" : lost ? "LINK lost" : "LINK ok", lost ? Tone::danger : Tone::dim},
        {pad ? "PAD ok" : "PAD none", pad ? Tone::dim : Tone::warning},
        {motors ? "MOTORS on" : "MOTORS off", motors ? Tone::good : Tone::dim},
        {"CTRL " + controller, taken_over ? Tone::takeover : Tone::dim},
        {"SAT", saturated ? Tone::warning : Tone::dim},
    };
}

std::string duration(double seconds) {
    const long s = static_cast<long>(seconds);
    if (s >= 3600) return std::format("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60);
    return std::format("{}:{:02}", s / 60, s % 60);
}

TonedText recording(const LinkState& link) {
    if (!helper_alive(link, kFreshLogS)) return {};
    const Recording& r = link.status->recording;
    if (r.active) {
        return {std::format("● REC {}  {:.1f} MB", duration(r.seconds), static_cast<double>(r.bytes) / 1e6),
                Tone::danger};
    }
    if (r.error) return {"REC error", Tone::danger};  // 理由は長いので、警告の行に出す
    return {};
}

/// 通信係とのつながりの警告。無ければ空の文字。
std::string helper_alert(const LinkState& link) {
    if (!link.problem.empty()) return link.problem;
    if (!link.status) {
        return link.unreadable > 0 ? "通信係の知らせを読めません（swift build をやり直してください）"
                                   : "通信係を起動しています…";
    }
    if (helper_alive(link, kLateS)) return "";
    return std::format("通信係から {:.1f} 秒届いていません", link.status_age_s.value_or(0));
}

/// 機体とのつながりの警告。通信係が途切れているときは、そちらだけを知らせる。
std::string drone_alert(const LinkState& link) {
    if (!helper_alive(link, kLateS)) return "";
    if (!link.status->drone.host) return "機体の IP が未設定です（--drone で渡す）";
    if (!drone_lost(link)) return "";
    const auto age = log_age(link);
    return age ? std::format("機体からのログが {:.1f} 秒届いていません", *age)
               : std::format("機体（{}）からログが届いていません", *link.status->drone.host);
}

/// 大事な順に並べる。
std::vector<TonedText> alerts(const LinkState& link, const LogRecord* record, const Limits& limits) {
    std::vector<TonedText> list;
    const auto add = [&list](bool on, const std::string& text, Tone tone) {
        if (on) list.push_back({text, tone});
    };
    const LogRecord r = record != nullptr ? *record : LogRecord{};
    const LinkStatus s = link.status.value_or(LinkStatus{});
    const std::string helper = helper_alert(link);
    const std::string drone = drone_alert(link);

    add(s.estop_latched, "非常停止を送信中：先に c で解除し、次に機体の電源を入れ直す", Tone::danger);
    add(r.estop_reason != 0, "非常停止：" + estop_reason(r.estop_reason), Tone::danger);
    add(r.descent_reason != 0, "降下：" + descent_reason(r.descent_reason), Tone::warning);
    add(r.takeover_reason != 0, "取り上げ：" + takeover_reason(r.takeover_reason), Tone::warning);
    add(!helper.empty(), helper, Tone::danger);
    add(!drone.empty(), drone, Tone::danger);
    if (!s.recording.active && s.recording.error) {
        add(true, *s.recording.error, Tone::danger);
    } else {
        add(!s.recording.active && flying(record), "記録していません", Tone::warning);
    }
    add(record != nullptr && battery_volts(r) < limits.battery_low_v, "電圧が低い", Tone::warning);
    add(link.status && !s.controller_connected, "コントローラーがつながっていません", Tone::warning);
    return list;
}

}  // namespace

FlightView make_flight_view(const LinkState& link) {
    const LogRecord* record = fresh_record(link);
    FlightView view;
    view.limits = read_limits(link.params);
    if (record != nullptr) view.telemetry = read_telemetry(*record);
    if (helper_alive(link, kFreshLogS) && link.status->command) view.throttle = link.status->command->throttle;
    view.recording = recording(link);
    view.drone_state = drone_state(record);
    view.lights = lights(link, record);
    view.alerts = alerts(link, record, view.limits);
    view.estop = (record != nullptr && record->is(DroneState::estop)) || (link.status && link.status->estop_latched);
    return view;
}

bool may_be_flying(const LinkState& link) {
    return link.status && link.status->drone.latest && flying(&*link.status->drone.latest);
}

bool needs_attention(const LinkState& link, const FlightView& view) {
    return view.estop || may_be_flying(link) || !link.problem.empty();
}

std::vector<std::vector<TonedText>> pack_alerts(const std::vector<TonedText>& alerts, int width, int lines) {
    std::vector<std::vector<TonedText>> result(1);
    int used = 0;
    for (std::size_t i = 0; i < alerts.size(); ++i) {
        const std::string rest = std::format("ほか {} 件", alerts.size() - i);
        const bool last_line = static_cast<int>(result.size()) == lines;
        const bool last_alert = i + 1 == alerts.size();
        // 最後の行では、「ほか n 件」を書く場所を残しておく
        const int reserve = last_line && !last_alert ? ftxui::string_width(kSpace + rest) : 0;
        const int gap = ftxui::string_width(kSpace);
        const int length = ftxui::string_width(alerts[i].text);
        if (used > 0 && used + gap + length + reserve > width) {
            if (last_line) {
                result.back().push_back({kSpace + rest, Tone::normal});
                return result;
            }
            result.emplace_back();
            used = 0;
        }
        if (used > 0) result.back().push_back({kSpace, Tone::normal});
        used += (used > 0 ? gap : 0) + length;
        result.back().push_back(alerts[i]);
    }
    return result;
}
