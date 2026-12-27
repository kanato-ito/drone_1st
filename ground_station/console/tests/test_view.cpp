// 状態の判定：理由・警告・表示灯・終わるときの確認。時間は引数で渡すので、待たずに試せる。
#include <algorithm>
#include <ftxui/screen/string.hpp>

#include "check.hpp"
#include "flight_view.hpp"
#include "quit_confirmation.hpp"
#include "splash.hpp"

namespace {

bool has_alert(const FlightView& view, const std::string& text) {
    return std::ranges::any_of(view.alerts, [&](const TonedText& a) { return a.text.find(text) != std::string::npos; });
}

const TonedText& light(const FlightView& view, const std::string& name) {
    return *std::ranges::find_if(view.lights, [&](const TonedText& l) { return l.text.starts_with(name); });
}

/// 見本の飛行中の状態を、ログの状態だけ変える。
LinkState state_with(DroneState state) {
    LinkState link = state_from("status_flight");
    link.status->drone.latest->state = static_cast<std::uint8_t>(state);
    return link;
}

void test_flight() {
    const FlightView view = make_flight_view(state_from("status_flight"));
    check(view.drone_state.text == "FLIGHT" && view.drone_state.tone == Tone::good, "飛行は緑");
    check(view.telemetry && view.telemetry->attitude.yaw == 1.5 && view.telemetry->battery_v == 3.9 &&
              view.throttle == 0.5,
          "姿勢・電圧・スロットルを出す");
    check(view.recording.text == "● REC 1:05  2.5 MB", "記録の時間と大きさ");
    check(light(view, "LINK").text == "LINK ok" && light(view, "PAD").text == "PAD ok", "つながっていれば ok");
    check(light(view, "MOTORS").tone == Tone::good && light(view, "SAT").tone == Tone::warning &&
              light(view, "CTRL").text == "CTRL policy",
          "モーター・飽和・制御器の表示灯");
    check(view.alerts.empty() && !view.estop, "問題が無ければ警告は出ない");
}

/// ログの古さは、通信係が数えた分と、通信係から届いてからの分の合計
void test_old_log() {
    LinkState link = state_from("status_flight");
    link.status->drone.last_log_age_s = 0.19;
    check(light(make_flight_view(link), "LINK").tone == Tone::dim, "0.2 秒より新しければ、通信は切れていない");
    link.status->drone.last_log_age_s = 0.2;
    FlightView view = make_flight_view(link);
    check(light(view, "LINK").tone == Tone::danger && has_alert(view, "0.2 秒届いていません") && view.telemetry,
          "0.2 秒で通信の警告。計器はまだ出す");
    link.status->drone.last_log_age_s = 0.95;
    link.status_age_s = 0.06;
    view = make_flight_view(link);
    check(!view.telemetry && view.drone_state.text == "NO LOG", "合わせて1秒より古ければ「ログなし」");
    link.status->drone.last_log_age_s.reset();
    link.status_age_s = 0;
    check(has_alert(make_flight_view(link), "192.168.1.50）からログが届いていません"), "一度も届かないときの警告");
}

void test_helper_lost() {
    LinkState link;
    check(has_alert(make_flight_view(link), "通信係を起動しています"), "始めは「起動しています」");
    link.problem = "通信係を起動できません";
    check(has_alert(make_flight_view(link), "起動できません"), "起動できない理由を出す");
    link = state_from("status_flight");
    link.status_age_s = 1.5;
    const FlightView view = make_flight_view(link);
    check(has_alert(view, "通信係から 1.5 秒届いていません") && !has_alert(view, "機体からの"),
          "通信係が途切れたら、それだけを知らせる");
    check(!view.telemetry && !view.throttle && view.recording.text.empty(), "古い値を今の値として出さない");
}

void test_estop() {
    const FlightView view = make_flight_view(state_from("status_estop"));
    check(view.estop && view.drone_state.text == "ESTOP" && view.drone_state.tone == Tone::danger, "非常停止は赤");
    check(view.alerts[0].text == "非常停止を送信中：先に c で解除し、次に機体の電源を入れ直す", "解除の手順を最初に出す");
    check(has_alert(view, "非常停止：操縦者の非常停止") && has_alert(view, "降下：通信途絶") &&
              has_alert(view, "取り上げ：人の指示"),
          "非常停止・降下・取り上げの理由");
    check(light(view, "CTRL").tone == Tone::takeover, "取り上げ中は、制御器の表示灯が紫");
    check(view.recording.text == "REC error" && has_alert(view, "記録を書けなくなった"), "記録の誤りの理由");
    check(has_alert(view, "コントローラーがつながっていません") && !view.throttle, "コントローラーが無い");
}

/// 再起動の知らせは「見た」まで残るので、飛行中の通信断より後ろに出す。
void test_reboot_comes_last() {
    LinkState link = state_from("status_flight");
    link.params = ParamStatus{};
    link.params->drone_rebooted = true;
    link.status->drone.last_log_age_s = 0.5;
    link.status->controller_connected = false;
    const std::vector<TonedText> alerts = make_flight_view(link).alerts;
    check(alerts.front().text.find("機体からのログが 0.5 秒届いていません") != std::string::npos &&
              alerts.back().text == "機体が再起動し、パラメータは既定値に戻っています",
          "飛行中に通信断と再起動が重なったら、通信断が先");
    link.status_age_s = 0.5;
    check(make_flight_view(link).alerts.front().text.find("通信係から 0.5 秒") != std::string::npos,
          "通信係が途切れたときも、再起動の知らせより先");
    link = state_from("status_empty");
    check(has_alert(make_flight_view(link), kNoDroneHost), "IP が未設定なら、入れる画面を知らせる");
}

void test_not_recording() {
    LinkState link = state_from("status_flight");
    link.status->recording = {};
    check(has_alert(make_flight_view(link), "記録していません"), "記録しないで飛行に入ったら知らせる");
    link.status->drone.latest->state = 4;
    check(has_alert(make_flight_view(link), "記録していません"), "非常時降下でも知らせる");
    link.status->drone.latest->state = 2;
    check(!has_alert(make_flight_view(link), "記録していません"), "待機では知らせない");
}

void test_limits() {
    LinkState link = state_from("status_flight");
    check(make_flight_view(link).limits.duty_max == 0.6, "パラメータが読めるまでは既定値");
    link.params = ParamStatus{};
    for (const auto& [id, value] : ParamValues{{53, 0.5F}, {100, 0.4F}, {101, 0.9F}, {106, 0.1F}, {120, 3.95F}}) {
        link.params->entries[id].value = value;
    }
    const FlightView view = make_flight_view(link);
    const Limits& l = view.limits;
    check(l.duty_max == 0.5 && l.takeover_tilt == 0.4 && l.estop_tilt == 0.9 && l.arm_throttle == 0.1,
          "機体から読めた値を使う");
    check(has_alert(view, "電圧が低い"), "電圧の警告も、機体の値で決める");
}

void test_unknown_numbers() {
    LinkState link = state_from("status_flight");
    link.status->drone.latest->state = 77;
    link.status->drone.latest->estop_reason = 88;
    const FlightView view = make_flight_view(link);
    check(view.drone_state.text == "UNKNOWN(77)" && has_alert(view, "不明(88)"), "知らない番号でも落ちない");
}

void test_quit() {
    check(may_be_flying(state_with(DroneState::flight)) && may_be_flying(state_with(DroneState::descent)),
          "飛行と非常時降下では確認が要る");
    check(!may_be_flying(state_with(DroneState::standby)) && !may_be_flying(state_with(DroneState::estop)) &&
              !may_be_flying(LinkState{}),
          "待機・非常停止・つながる前は、確認が要らない");
    LinkState old = state_with(DroneState::flight);
    old.status->drone.last_log_age_s = 60;
    old.status_age_s = 60;
    check(may_be_flying(old), "ログが古くても、最後が飛行なら確認が要る");

    QuitConfirmation quit;
    check(quit.press(0, false), "飛行中でなければ1回で終わる");
    check(!quit.press(1000, true) && quit.asking(1000), "飛行中は1回目で確認を出す");
    check(quit.asking(4000) && !quit.asking(4001), "確認は3秒で消える");
    check(!quit.press(4001, true), "3秒を過ぎたら、もう一度確認から");
    check(quit.press(7001, true), "3秒以内にもう一度押せば終わる");
}

void test_splash() {
    const auto attention = [](const LinkState& link) { return needs_attention(link, make_flight_view(link)); };
    LinkState failed;
    check(!attention(failed) && !attention(state_from("status_empty")) && !attention(state_with(DroneState::standby)),
          "つながる前・待機では、ロゴをやめない");
    failed.problem = "通信係を起動できません";
    check(attention(failed), "通信係を起動できなければ、ロゴをやめる");
    check(attention(state_with(DroneState::flight)) && attention(state_with(DroneState::descent)),
          "飛行中・非常時降下なら、ロゴをやめる");
    check(attention(state_with(DroneState::estop)), "機体が非常停止なら、ロゴをやめる");
    LinkState latched = state_with(DroneState::standby);
    latched.status->estop_latched = true;
    check(attention(latched), "非常停止を送信中なら、ロゴをやめる");

    Splash splash(1000);
    check(splash.showing(1000, false) && splash.showing(2499, false) && !splash.showing(2500, false),
          "ロゴは 1.5 秒で終わる");
    Splash cut(1000);
    check(!cut.showing(1100, true) && !cut.showing(1200, false), "途中でやめたロゴは、もう出さない");
}

void test_pack_alerts() {
    const std::vector<TonedText> alerts = {{"ああああ", {}}, {"いいいい", {}}, {"うううう", {}}, {"ええええ", {}}};
    const auto text = [](const std::vector<TonedText>& line) {
        std::string all;
        for (const TonedText& t : line) all += t.text;
        return all;
    };
    auto lines = pack_alerts(alerts, 100, 2);
    check(lines.size() == 1 && text(lines[0]) == "ああああ　いいいい　うううう　ええええ", "入るなら1行に詰める");
    lines = pack_alerts(alerts, 20, 2);
    check(lines.size() == 2 && text(lines[1]) == "うううう　ええええ", "入らなければ次の行へ");
    lines = pack_alerts(alerts, 18, 2);
    check(lines.size() == 2 && text(lines[1]) == "うううう　ええええ", "ちょうど入る幅");
    lines = pack_alerts(alerts, 17, 2);
    check(text(lines[1]) == "いいいい　ほか 2 件", "あふれた分は数を出す");
    check(pack_alerts({}, 80, 2).size() == 1, "警告が無いとき");
}

}  // namespace

void test_view() {
    test_flight();
    test_old_log();
    test_helper_lost();
    test_estop();
    test_reboot_comes_last();
    test_not_recording();
    test_limits();
    test_unknown_numbers();
    test_quit();
    test_splash();
    test_pack_alerts();
}
