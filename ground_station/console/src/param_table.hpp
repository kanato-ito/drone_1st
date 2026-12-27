#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

/// 機体のパラメータの表。番号・名前・型・既定値・条件は、機体（firmware/src/params.c）と同じにする。
/// Swift の表（ParamTable.swift）とは、見本 tests/samples/param_table.json で全項目を突き合わせている。
/// 値はどこでも float（32ビット）で持つ。機体とのやり取りも float なので、比べたときにずれない。

/// 番号 → 値
using ParamValues = std::map<std::uint16_t, float>;

/// 送る変更1件
struct ParamWrite {
    std::uint16_t id = 0;
    float value = 0;
    bool operator==(const ParamWrite&) const = default;
};

enum class ParamKind { f32, u32, u16 };

/// 値の範囲。open が true の端は、その値を含まない。
struct ParamRange {
    float min = -std::numeric_limits<float>::infinity();
    float max = std::numeric_limits<float>::infinity();
    bool min_open = false;
    bool max_open = false;

    bool contains(float v) const {
        return (min_open ? v > min : v >= min) && (max_open ? v < max : v <= max);
    }
};

struct ParamDef {
    std::uint16_t id;
    std::string key;    ///< ファームの項目名。"safety.tilt_estop_rad" など
    std::string group;  ///< 画面の見出し
    ParamKind kind;
    float default_value;
    std::string unit;
    ParamRange range;
    double step;  ///< +/- で動かす刻み（提案。機体には無い、画面だけの決まり）

    /// 種類（最初の「.」まで）を除いた名前。"tilt_estop_rad" など
    std::string name() const { return key.substr(key.find('.') + 1); }
};

/// すべての項目（PID、そのほかの順）
const std::vector<ParamDef>& all_params();

/// 無い番号なら nullptr
const ParamDef* find_param(std::uint16_t id);

/// PID の表の形。番号は 外側 1 + 軸×6 + 項目、内側 20 + 軸×6 + 項目
enum class PidLoop { angle, rate };
inline constexpr int kPidAxes = 3;
inline constexpr int kPidTerms = 6;
inline constexpr std::uint16_t kPidIEnable = 38;  ///< PID のうち、表に入らない1つ
extern const char* const kPidAxisNames[kPidAxes];
extern const char* const kPidTermNames[kPidTerms];
std::uint16_t pid_id(PidLoop loop, int axis, int term);

/// 値を文字にする。float として元に戻せる、一番短い書き方（0.8 が 0.800000011 にならない）。
std::string format_value(const ParamDef& def, float value);

/// JSON に書く数。float をそのまま double にすると 0.800000011920929 になるので、短い書き方の 0.8 に直す。
double shortest_double(float value);

/// 文字を値にする。数として読めない・整数の項目に小数、などは空。
std::optional<float> parse_value(const ParamDef& def, const std::string& text);

/// この項目だけで分かる条件（型と範囲）に合うか。
bool accepts(const ParamDef& def, float value);

/// 範囲を記号で書いたもの。"0 < x <= 1" など
std::string range_text(const ParamRange& range);

/// 条件を記号で書いたもの。ほかの項目との関係も入れる。"0 < x <= 1" など
std::string rule_text(const ParamDef& def);

/// direction（+1 か -1）の向きの、次の刻みの倍数。条件の外へ出るなら空。
std::optional<float> stepped(const ParamDef& def, float value, int direction);

/// 項目どうしの条件：smaller <= larger（equal_ok でなければ <）
struct ParamRelation {
    std::uint16_t smaller;
    std::uint16_t larger;
    bool equal_ok;

    std::string text() const;
};

/// values が満たしていない、項目どうしの条件。値が分からない項目との関係は見ない。
std::vector<ParamRelation> broken_relations(const ParamValues& values);

/// 1件ずつ送っても途中で条件に外れない順番に並べる。
/// 機体は1件ごとに全体の条件を確かめるので、たとえば i_limit と out_limit を両方上げるなら out_limit が先になる。
std::vector<ParamWrite> in_safe_order(std::vector<ParamWrite> writes, ParamValues current);
