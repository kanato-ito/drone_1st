#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "link_client.hpp"

/// 通信係から届いた状態を、画面に出す形に直す。
/// 端末にも時計にも触らない（時間は LinkState::status_age_s で渡す）ので、そのまま試験できる。
/// 判定の時間と色の意味は、Swift の画面（RootView.swift・ControlView.swift）に合わせている。

/// 色の意味。実際の色は画面の側で決める。
enum class Tone { dim, normal, good, warning, danger, takeover };

struct TonedText {
    std::string text;
    Tone tone = Tone::normal;
};

/// 角度 [rad]。軸の向きはファームと同じ（x前・y左・z上）。
struct Angles {
    double roll = 0;
    double pitch = 0;
    double yaw = 0;
};

/// 機体の設定値。機体から読めたものを使い、まだなら既定値（ParamTable.swift と同じ）。
struct Limits {
    double arm_throttle = 0.05;     ///< アームできるスロットルの上限（ID 106）
    double takeover_tilt = 0.5236;  ///< PID が取り上げる傾き [rad]（ID 100）
    double estop_tilt = 1.0472;     ///< 非常停止する傾き [rad]（ID 101）
    double battery_low_v = 3.6;     ///< 電圧の警告 [V]（ID 120）
    double duty_max = 0.6;          ///< デューティの上限（ID 53）
};

/// 新しいログから取り出した値
struct Telemetry {
    Angles attitude;
    Angles target;
    std::array<double, 4> duty{};
    double battery_v = 0;
};

struct FlightView {
    std::optional<Telemetry> telemetry;  ///< ログが古い・届いていないときは無い
    std::optional<double> throttle;      ///< 送っているスロットル（操縦を送っていなければ無い）
    Limits limits;

    // どの画面でも上に出す行
    TonedText recording;            ///< "● REC 1:05  2.5 MB" など。記録していなければ空
    TonedText drone_state;          ///< "FLIGHT" など
    std::vector<TonedText> lights;  ///< LINK・PAD・MOTORS・CTRL・SAT
    std::vector<TonedText> alerts;  ///< 理由と警告（日本語）。大事な順
    bool estop = false;             ///< 非常停止（理由と警告の行を赤くする）
};

/// 機体の IP が決まっていないときの知らせ（上の警告の行と Params の画面で使う）
inline constexpr const char* kNoDroneHost = "機体の IP が未設定です（3 の画面で入れます）";

inline constexpr const char* kNoController = "コントローラーがつながっていません";
inline constexpr const char* kBatteryLow = "電圧が低い";

FlightView make_flight_view(const LinkState& link);

/// 今の状態とみなしてよい、新しいログ。無ければ nullptr。
const LogRecord* fresh_record(const LinkState& link);

/// 新しいログの電圧が、機体の設定の警告の値より低いか
bool battery_is_low(const LinkState& link);

/// 通信係とのつながりの警告（日本語）。無ければ空。
std::string helper_alert(const LinkState& link);

/// 機体とのつながりの警告（日本語）。無ければ空。通信係が途切れているときも空（そちらだけを知らせる）。
std::string drone_alert(const LinkState& link);

/// 最後に分かった状態が、飛行か非常時降下か。ログが古くて今の状態が分からないときも、最後の値で答える。
bool may_be_flying(const LinkState& link);

/// 設定の接続が、今の機体とつながっているか。知らせが途切れていれば、つながっていないとみなす。
bool params_connected(const LinkState& link);

/// パラメータを今変えられない理由（日本語）。変えてよければ空。
std::string param_change_blocker(const LinkState& link);

/// 起動画面をやめて、すぐ見せるべきか：非常停止・飛行中かもしれない・通信係を起動できない
bool needs_attention(const LinkState& link, const FlightView& view);

/// 理由と警告を、width 文字の行に詰める。lines 行に入らない分は、最後の行の終わりに「ほか n 件」と出す。
std::vector<std::vector<TonedText>> pack_alerts(const std::vector<TonedText>& alerts, int width, int lines);
