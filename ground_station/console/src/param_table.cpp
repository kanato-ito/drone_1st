#include "param_table.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>

const char* const kPidAxisNames[kPidAxes] = {"roll", "pitch", "yaw"};
const char* const kPidTermNames[kPidTerms] = {"kp", "ki", "kd", "i_limit", "out_limit", "d_lpf_hz"};

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr float kPi = 0x1.921fb4p1F;  // Swift の Float.pi と同じ値（π をこえない、一番近い float）

// ---- 範囲の書き方 ----

constexpr ParamRange any() { return {}; }
constexpr ParamRange positive() { return {.min = 0, .min_open = true}; }
constexpr ParamRange at_least(float min) { return {.min = min}; }
constexpr ParamRange positive_up_to(float max) { return {.min = 0, .max = max, .min_open = true}; }
constexpr ParamRange between(float min, float max) { return {.min = min, .max = max}; }

// ---- PID ----

struct PidTermInfo {
    float defaults[2][kPidAxes];  ///< [外側・内側][軸]
    const char* units[2];
    double steps[2];
};

// 外側は「角度の誤差 [rad] → 角速度の目標 [rad/s]」、内側は「角速度の誤差 [rad/s] → 1モーターあたりの推力 [g]」
constexpr PidTermInfo kPidTermInfo[kPidTerms] = {
    {{{4, 4, 2}, {0.8F, 0.8F, 0.5F}}, {"", ""}, {0.1, 0.05}},        // kp
    {{{0, 0, 0}, {1, 1, 0.5F}}, {"", ""}, {0.1, 0.05}},              // ki
    {{{0, 0, 0}, {0, 0, 0}}, {"", ""}, {0.01, 0.001}},               // kd
    {{{0, 0, 0}, {1, 1, 0.5F}}, {"rad/s", "g"}, {0.1, 0.1}},         // i_limit
    {{{3, 3, 1.5F}, {6, 6, 3}}, {"rad/s", "g"}, {0.1, 0.5}},         // out_limit
    {{{0, 0, 0}, {50, 50, 50}}, {"Hz", "Hz"}, {5, 5}},               // d_lpf_hz
};

ParamDef pid_def(PidLoop loop, int axis, int term) {
    const auto l = static_cast<std::size_t>(loop);
    const PidTermInfo& info = kPidTermInfo[term];
    return {.id = pid_id(loop, axis, term),
            .key = std::format("pid.{}[{}].{}", loop == PidLoop::rate ? "rate" : "angle", kPidAxisNames[axis],
                               kPidTermNames[term]),
            .group = "PID",
            .kind = ParamKind::f32,
            .default_value = info.defaults[l][axis],
            .unit = info.units[l],
            .range = at_least(0),
            .step = info.steps[l]};
}

// ---- 表 ----

std::vector<ParamDef> make_table() {
    using enum ParamKind;
    std::vector<ParamDef> table;
    for (const PidLoop loop : {PidLoop::angle, PidLoop::rate}) {
        for (int axis = 0; axis < kPidAxes; ++axis) {
            for (int term = 0; term < kPidTerms; ++term) table.push_back(pid_def(loop, axis, term));
        }
    }
    // 番号、名前、見出し、型、既定値、単位、範囲、+/- の刻み
    const std::vector<ParamDef> others = {
        {kPidIEnable, "pid.i_enable_thrust_g", "PID", f32, 9, "g", at_least(0), 0.5},

        {40, "attitude.tau_s", "Attitude", f32, 2, "s", positive(), 0.1},
        {41, "attitude.still_gyro_std_rps", "Attitude", f32, 0.02F, "rad/s", at_least(0), 0.005},
        {42, "attitude.still_gyro_abs_max_rps", "Attitude", f32, 0.1F, "rad/s", at_least(0), 0.01},
        {43, "attitude.still_accel_tol_g", "Attitude", f32, 0.05F, "g (gravity)", at_least(0), 0.01},
        {44, "attitude.still_hold_ms", "Attitude", u32, 1000, "ms", at_least(0), 100},
        {45, "attitude.still_window_s", "Attitude", f32, 0.25F, "s", positive(), 0.05},
        {46, "attitude.bias_tau_s", "Attitude", f32, 1, "s", positive(), 0.1},

        {50, "airframe.thrust_k_g_per_vduty", "Airframe", f32, 9.4F, "g/(V·duty)", positive(), 0.1},
        {51, "airframe.voltage_min_calc_v", "Airframe", f32, 3, "V", positive(), 0.1},
        {52, "airframe.throttle_full_thrust_g", "Airframe", f32, 28, "g", at_least(0), 1},
        {53, "airframe.duty_max", "Airframe", f32, 0.6F, "", positive_up_to(1), 0.05},

        {101, "safety.tilt_estop_rad", "Safety", f32, 1.0472F, "rad", positive_up_to(kPi), 0.01},
        {102, "safety.comm_timeout_ms", "Safety", u32, 500, "ms", positive(), 50},
        {103, "safety.imu_timeout_us", "Safety", u32, 5000, "µs", positive(), 500},
        {104, "safety.wdt_timeout_ms", "Safety", u32, 100, "ms", at_least(20), 10},
        {105, "safety.arm_level_tol_rad", "Safety", f32, 0.1745F, "rad", positive(), 0.01},
        {106, "safety.arm_throttle_tol", "Safety", f32, 0.05F, "", at_least(0), 0.01},
        {107, "safety.idle_throttle", "Safety", f32, 0.05F, "", {.min = 0, .max = 1, .max_open = true}, 0.01},

        {100, "guard.tilt_takeover_rad", "Guard (policy watch)", f32, 0.5236F, "rad", positive(), 0.01},
        {110, "guard.rate_takeover_rps", "Guard (policy watch)", f32, 8, "rad/s", positive(), 0.5},
        {111, "guard.policy_sat_ratio", "Guard (policy watch)", f32, 0.95F, "", positive_up_to(1), 0.01},
        {112, "guard.policy_sat_cycles", "Guard (policy watch)", u16, 50, "cycles", between(1, 65'535), 5},
        {113, "guard.policy_budget_us", "Guard (policy watch)", u32, 600, "µs", positive(), 50},

        {120, "battery.v_low", "Battery", f32, 3.6F, "V", positive(), 0.05},
        {121, "battery.adc_divider_ratio", "Battery", f32, 2, "", positive(), 0.01},
        {122, "battery.lpf_tau_s", "Battery", f32, 1, "s", positive(), 0.1},
        {123, "battery.adc_vref_v", "Battery", f32, 3.3F, "V", positive(), 0.01},
        {124, "battery.v_max", "Battery", f32, 4.35F, "V", any(), 0.05},
        {125, "battery.v_min", "Battery", f32, 3.5F, "V", any(), 0.05},
        {126, "battery.low_hold_ms", "Battery", u32, 500, "ms", at_least(0), 100},

        {130, "descent.thrust_ratio", "Descent", f32, 0.9F, "", positive_up_to(1), 0.05},
        {131, "descent.max_time_ms", "Descent", u32, 3000, "ms", positive(), 100},
        {132, "descent.shock_g", "Descent", f32, 3, "g (gravity)", at_least(0), 0.1},
        {133, "descent.quiet_rate_rps", "Descent", f32, 0.3F, "rad/s", at_least(0), 0.05},
        {134, "descent.quiet_accel_tol_g", "Descent", f32, 0.1F, "g (gravity)", at_least(0), 0.01},
        {135, "descent.quiet_hold_ms", "Descent", u32, 500, "ms", at_least(0), 100},

        {140, "gyro_filter.cutoff_hz", "Gyro filter (0 = off)", f32, 80, "Hz", between(0, 1000), 5},

        {150, "comm.log_every_n", "Comm", u32, 1, "", between(1, 100), 1},
    };
    table.insert(table.end(), others.begin(), others.end());
    return table;
}

std::vector<ParamRelation> make_relations() {
    std::vector<ParamRelation> relations = {
        {100, 101, false},  // 取り上げの傾き < 非常停止の傾き
        {125, 124, false},  // 電圧：下限 < 上限
        {125, 120, true},   // 下限 <= 警告
        {120, 124, true},   // 警告 <= 上限
    };
    for (const PidLoop loop : {PidLoop::angle, PidLoop::rate}) {
        for (int axis = 0; axis < kPidAxes; ++axis) {
            relations.push_back({pid_id(loop, axis, 3), pid_id(loop, axis, 4), true});  // i_limit <= out_limit
        }
    }
    return relations;
}

const std::vector<ParamRelation>& all_relations() {
    static const std::vector<ParamRelation> relations = make_relations();
    return relations;
}

/// 「.」より後ろの、一番短い名前。"i_limit" など
std::string last_name(std::uint16_t id) {
    const std::string& key = find_param(id)->key;
    return key.substr(key.rfind('.') + 1);
}

std::string limit_text(float limit) { return limit == kPi ? "pi" : std::format("{}", limit); }

bool holds(const ParamRelation& relation, const ParamValues& values) {
    const auto smaller = values.find(relation.smaller), larger = values.find(relation.larger);
    if (smaller == values.end() || larger == values.end()) return true;
    return relation.equal_ok ? smaller->second <= larger->second : smaller->second < larger->second;
}

}  // namespace

const std::vector<ParamDef>& all_params() {
    static const std::vector<ParamDef> table = make_table();
    return table;
}

const ParamDef* find_param(std::uint16_t id) {
    const auto& table = all_params();
    const auto found = std::ranges::find(table, id, &ParamDef::id);
    return found == table.end() ? nullptr : &*found;
}

std::uint16_t pid_id(PidLoop loop, int axis, int term) {
    return static_cast<std::uint16_t>((loop == PidLoop::rate ? 20 : 1) + axis * kPidTerms + term);
}

std::string format_value(const ParamDef& def, float value) {
    const bool whole = std::isfinite(value) && value == std::round(value) && std::abs(value) < 1e10F;
    if (def.kind != ParamKind::f32 && whole) return std::format("{}", static_cast<long long>(value));
    return std::format("{}", value);  // 桁数を決めなければ、float に戻せる一番短い書き方になる
}

double shortest_double(float value) { return std::stod(std::format("{}", value)); }

std::optional<float> parse_value(const ParamDef& def, const std::string& text) {
    // strtof は "0x10" や "inf" も読むので、先に使ってよい字だけかを見る
    if (text.empty() || text.find_first_not_of("0123456789+-.eE") != std::string::npos) return std::nullopt;
    char* end = nullptr;
    const float value = std::strtof(text.c_str(), &end);
    if (end != text.c_str() + text.size() || !std::isfinite(value)) return std::nullopt;
    if (def.kind != ParamKind::f32 && value != std::round(value)) return std::nullopt;
    return value;
}

bool accepts(const ParamDef& def, float value) {
    if (!std::isfinite(value)) return false;
    if (def.kind != ParamKind::f32) {
        const float too_big = def.kind == ParamKind::u32 ? 4'294'967'296.0F : 65'536.0F;
        if (value < 0 || value >= too_big || value != std::round(value)) return false;
    }
    return def.range.contains(value);
}

std::string range_text(const ParamRange& r) {
    if (r.max == kInfinity) {
        return r.min == -kInfinity ? "" : std::format("x {} {}", r.min_open ? ">" : ">=", limit_text(r.min));
    }
    return std::format("{} {} x {} {}", limit_text(r.min), r.min_open ? "<" : "<=", r.max_open ? "<" : "<=",
                       limit_text(r.max));
}

std::string rule_text(const ParamDef& def) {
    std::string text = range_text(def.range);
    const auto add = [&text](const std::string& more) { text += (text.empty() ? "" : ", ") + more; };
    for (const ParamRelation& r : all_relations()) {
        if (r.smaller == def.id) add(std::format("x {} {}", r.equal_ok ? "<=" : "<", last_name(r.larger)));
        if (r.larger == def.id) add(std::format("x {} {}", r.equal_ok ? ">=" : ">", last_name(r.smaller)));
    }
    return text;
}

std::optional<float> stepped(const ParamDef& def, float value, int direction) {
    // float の端数（0.8 は本当は 0.800000011…）を持ち込まないよう、画面に出る 0.8 から数える。
    // 毎回、刻みの倍数を作り直すので、くり返しても端数がたまらない
    const double count = shortest_double(value) / def.step;
    constexpr double kNearly = 1e-6;  // 割り算の誤差で、ちょうどの倍数を1つ手前と数えないため
    const double next = direction > 0 ? std::floor(count + kNearly) + 1 : std::ceil(count - kNearly) - 1;
    const auto result = static_cast<float>(next * def.step);
    if (!accepts(def, result)) return std::nullopt;
    return result;
}

std::string ParamRelation::text() const {
    const std::string& a = find_param(smaller)->key;
    return std::format("{} {} {}", a, equal_ok ? "<=" : "<", last_name(larger));
}

std::vector<ParamRelation> broken_relations(const ParamValues& values) {
    std::vector<ParamRelation> broken;
    for (const ParamRelation& relation : all_relations()) {
        if (!holds(relation, values)) broken.push_back(relation);
    }
    return broken;
}

std::vector<ParamWrite> in_safe_order(std::vector<ParamWrite> writes, ParamValues current) {
    std::vector<ParamWrite> ordered;
    while (!writes.empty()) {
        // 今送っても条件に外れないものを、前から探す。無ければ（最後の組が条件に合わないとき）そのままの順で送る
        auto next = std::ranges::find_if(writes, [&current](const ParamWrite& w) {
            ParamValues after = current;
            after[w.id] = w.value;
            return broken_relations(after).empty();
        });
        if (next == writes.end()) next = writes.begin();
        current[next->id] = next->value;
        ordered.push_back(*next);
        writes.erase(next);
    }
    return ordered;
}
