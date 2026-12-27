// 通信係とのつなぎ：JSON、UDP、設定のファイル、通信係のプロセス
#include <signal.h>
#include <unistd.h>

#include <filesystem>
#include <format>
#include <fstream>
#include <nlohmann/json.hpp>
#include <system_error>

#include "check.hpp"
#include "files.hpp"
#include "helper_process.hpp"
#include "link_json.hpp"
#include "options.hpp"
#include "udp_socket.hpp"

namespace fs = std::filesystem;

namespace {

/// Swift が書き出した見本を、項目ごとに確かめる。
void test_read_status() {
    const LinkStatus s = *state_from("status_flight").status;
    check(s.seq == 1000 && s.controller_connected && s.controller_name == "Xbox Wireless Controller" &&
              s.controller_disconnects == 1 && s.max_tick_late_ms == 1.5 && !s.estop_latched,
          "状態：通信係とコントローラー");
    const ScreenButtons& b = s.screen_buttons;
    check(b.right_shoulder && b.dpad_left && !b.dpad_right && b.left_trigger == 0.25 && b.right_trigger == 0.75 && b.a && b.x,
          "状態：画面の操作に使うボタン");
    check(s.sticks.left_x == -0.25 && s.sticks.right_y == 0.5, "状態：スティック");
    check(s.command && s.command->throttle == 0.5 &&
              s.command->flags == (control_flag::arm | control_flag::takeover_pid),
          "状態：操縦と旗");
    const DroneLink& d = s.drone;
    check(d.host == "192.168.1.50" && d.sending == "control" && d.records == 16000 && d.missing_records == 8 &&
              d.duplicate_packets == 2 && d.bad_packets == 1 && d.last_log_age_s == 0.0625,
          "状態：機体とのやり取り");
    const LogRecord& r = d.latest.value();
    check(r.is(DroneState::flight) && r.active_controller == 1 && r.battery_mv == 3900 && r.proc_us == 190 &&
              r.int1_missed == 3 && r.dropped_total == 4 && r.has(log_flag::motors_on) &&
              r.has(log_flag::mixer_saturated),
          "ログ：状態と見張りの値");
    check(r.attitude == std::array{0.25, -0.125, 1.5} && r.target_attitude == std::array{0.5, 0.0, -1.5} &&
              r.duty == std::array{0.125, 0.25, 0.375, 0.5},
          "ログ：姿勢・目標・デューティ");
    check(s.recording.active && s.recording.file == "/tmp/a.d1log" && s.recording.seconds == 65.5 &&
              s.recording.bytes == 2'500'000 && !s.recording.error,
          "状態：記録");
}

void test_read_missing_items() {
    const LinkStatus s = *state_from("status_empty").status;
    check(!s.controller_name && !s.command && !s.drone.host && !s.drone.last_log_age_s && !s.drone.latest &&
              !s.recording.file && !s.recording.error,
          "Swift の nil は、キーが無いので空になる");
    const auto estop = state_from("status_estop");
    check(estop.status->estop_latched && estop.status->recording.error.has_value() &&
              estop.status->drone.latest->estop_reason == 5,
          "非常停止と記録の誤りを読む");
}

void test_read_params() {
    const auto message = read_link_message(sample("params_connected"));
    const auto* params = message ? std::get_if<ParamStatus>(&*message) : nullptr;
    check(params != nullptr && params->connection == ParamConnection::connected && params->host == "192.168.1.50" &&
              params->in_flight == 2 && !params->drone_rebooted && params->entries.size() == 3,
          "パラメータ：接続の様子");
    const ParamEntry limit = params->entries.at(53), unread = params->entries.at(100);
    check(limit.value == 0.5F && limit.last_write && limit.last_write->accepted() && limit.last_write->serial == 3 &&
              params->entries.at(120).value == 3.7F && !unread.value && unread.pending,
          "パラメータ：値・返事待ち・最後の変更");
    const auto failed = std::get<ParamStatus>(read_link_message(sample("params_failed")).value());
    check(failed.connection == ParamConnection::failed && failed.failure == "つながりません" && failed.entries.empty(),
          "パラメータ：つながらない理由");
    const auto rebooted = std::get<ParamStatus>(read_link_message(sample("params_rebooted")).value());
    check(rebooted.drone_rebooted && rebooted.queued == 3 && rebooted.entries.at(20).last_write->result_code == 1 &&
              rebooted.entries.at(21).last_write->message == "接続が切れたので送っていません" &&
              rebooted.entries.at(150).read_error.has_value(),
          "パラメータ：再起動・拒否・読めない項目");
}

/// 見本を1か所ずつ壊しても、落ちずに「読めない」か「読めた」のどちらかになる。
void test_broken_json() {
    for (const char* text : {"", "{", "null", "[]", "{}", "\"status\"", R"({"status":{}})", R"({"status":{"_0":3}})",
                             R"({"other":{"_0":{}}})", R"({"params":{"_0":{"entries":[1]}}})",
                             R"({"params":{"_0":{"entries":[1,2]}}})", "\xff\xfe", "{\"status\":1e999}"}) {
        check(!read_link_message(text), std::format("壊れた JSON は読まない（{} バイト）", std::string(text).size()));
    }
    const std::string good = sample("status_flight");
    int unreadable = 0;
    for (std::size_t i = 0; i < good.size(); ++i) {
        if (!read_link_message(good.substr(0, i))) ++unreadable;
        for (const char c : {'9', '-', '"', '[', '\0'}) {
            std::string bad = good;
            bad[i] = c;
            (void)read_link_message(bad);
        }
    }
    check(unreadable == static_cast<int>(good.size()), "途中で切れた JSON は、どこで切れても読まない");

    nlohmann::json j = nlohmann::json::parse(good);
    j["status"]["_0"]["drone"]["latest"]["state"] = 300;
    check(!read_link_message(j.dump()), "型に入らない数は読まない");
    j = nlohmann::json::parse(good);
    j["status"]["_0"]["drone"]["latest"]["duty"] = {0.1, 0.2};
    check(!read_link_message(j.dump()), "モーターの数が違えば読まない");
}

void test_requests() {
    const auto same = [](const LinkRequest& request, const std::string& name) {
        check(nlohmann::json::parse(write_link_request(request)) == nlohmann::json::parse(sample(name)),
              "指示の形が Swift と同じ：" + name);
    };
    same(request::Shutdown{}, "request_shutdown");
    same(request::ClearEstop{}, "request_clear_estop");
    same(request::SetDroneHost{"192.168.1.50"}, "request_set_drone_host");
    same(request::UseAForScreen{true}, "request_use_a_for_screen");
    same(request::StartRecording{}, "request_start_recording");
    same(request::StopRecording{}, "request_stop_recording");
    same(request::ExitWithScreen{1234}, "request_exit_with_screen");
    same(request::ReadParams{}, "request_read_params");
    same(request::WriteParams{{{20, 0.9F}, {102, 400}}}, "request_write_params");
    same(request::AcknowledgeReboot{}, "request_acknowledge_reboot");
}

void test_udp() {
    constexpr std::uint16_t port = 47199;  // 試験だけで使う番号
    UdpSocket receiver(port);
    check(!receiver.receive(), "何も届いていなければ、待たずに戻る");
    UdpSocket().send("hello", port);
    usleep(20'000);
    const auto packet = receiver.receive();
    check(packet && *packet == "hello", "UDP で届く");
    check(UdpSocket::port_in_use(port), "使われているポートが分かる");
    bool refused = false;
    try {
        const UdpSocket second(port);
    } catch (const std::system_error& e) {
        refused = e.code() == std::errc::address_in_use;
    }
    check(refused, "同じポートは2つ目が取れない（画面が2つ開いているのが分かる）");
}

void test_options() {
    const auto options = parse_options({"--drone", "192.168.1.50", "--link", "/tmp/GSLink"});
    check(options && options->drone_host == "192.168.1.50" && options->helper == "/tmp/GSLink", "引数を読む");
    check(!parse_options({"--drone", "drone.local"}), "IP でない機体は誤り");
    check(!parse_options({"--drone"}), "値の無い引数は誤り");
    check(!parse_options({"--other", "1"}), "知らない引数は誤り");
}

void write_file(const fs::path& file, const std::string& text) {
    fs::create_directories(file.parent_path());
    std::ofstream(file) << text;
}

void test_files(const fs::path& folder) {
    const fs::path settings = folder / "settings" / "settings.json";
    check(load_drone_host(settings) == "127.0.0.1", "設定が無ければ 127.0.0.1");
    save_drone_host(settings, "192.168.1.50");
    check(load_drone_host(settings) == "192.168.1.50", "機体の IP を覚える");
    save_drone_host(settings, "");
    check(load_drone_host(settings).empty(), "空（送らない）を覚えたら、次も空のまま");
    write_file(settings, R"({"other": 1, "drone_host": "x"})");
    check(load_drone_host(settings) == "127.0.0.1", "IP として読めなければ 127.0.0.1");
    save_drone_host(settings, "10.0.0.2");
    check(nlohmann::json::parse(std::ifstream(settings)).at("other") == 1, "ほかの項目を消さない");
    write_file(settings, "{broken");
    check(load_drone_host(settings) == "127.0.0.1", "設定が壊れていても落ちない");

    const fs::path start = folder / "station" / "console" / "build";
    fs::create_directories(start);
    check(!find_helper(start), "通信係が無ければ見つからない");
    const fs::path debug = folder / "station/.build/debug/GSLink", release = folder / "station/.build/release/GSLink";
    write_file(debug, "");
    write_file(release, "");
    fs::last_write_time(debug, fs::last_write_time(release) + std::chrono::seconds(5));
    check(find_helper(start) == debug, "上のフォルダの通信係を見つけ、新しいほうを使う");
    fs::last_write_time(release, fs::last_write_time(debug) + std::chrono::seconds(5));
    check(find_helper(start) == release, "release が新しければ release を使う");
}

void test_helper_process(const fs::path& folder) {
    const fs::path script = folder / "helper.sh", log = folder / "logs" / "helper.log";
    write_file(script, "#!/bin/sh\necho \"session $(ps -o pgid= -p $$ | tr -d ' ') $$\"\nexec sleep 30\n");
    fs::permissions(script, fs::perms::owner_all);
    HelperProcess helper;
    check(!helper.running(), "起動する前は動いていない");
    helper.start(script, log);
    for (int i = 0; i < 200 && (!fs::exists(log) || fs::file_size(log) == 0); ++i) usleep(10'000);
    check(helper.running(), "通信係を起動する");
    std::string word, group, pid;
    std::ifstream(log) >> word >> group >> pid;
    check(word == "session" && group == pid, "ターミナルとは別のセッションで動き、出力はファイルに入る");
    helper.stop(50);
    check(!helper.running() && kill(std::stoi(pid), 0) != 0, "指示で終わらなければ止める");
    bool thrown = false;
    try {
        helper.start(folder / "none", log);
    } catch (const std::system_error&) {
        thrown = true;
    }
    check(thrown && !helper.running(), "起動できなければ、そうと分かる");
}

}  // namespace

void test_link() {
    test_read_status();
    test_read_missing_items();
    test_read_params();
    test_broken_json();
    test_requests();
    test_udp();
    test_options();
    const fs::path folder = fs::temp_directory_path() / std::format("console_tests-{}", getpid());
    fs::create_directories(folder);
    test_files(folder);
    test_helper_process(folder);
    fs::remove_all(folder);
}
