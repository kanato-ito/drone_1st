#include "link_client.hpp"

#include <unistd.h>

#include <system_error>
#include <utility>

#include "link_json.hpp"

namespace {

constexpr double kHostCheckMs = 100;
constexpr double kStopWaitMs = 1000;  ///< 終わりの指示を送ってから、記録を閉じて終わるのを待つ時間

/// 前に実行してから interval_ms たっていれば、時刻を覚えて true。
bool due(std::optional<double>& last_ms, double now_ms, double interval_ms) {
    if (last_ms && now_ms - *last_ms < interval_ms) return false;
    last_ms = now_ms;
    return true;
}

}  // namespace

LinkClient::LinkClient(std::filesystem::path helper, std::filesystem::path helper_log, std::string drone_host)
    : helper_(std::move(helper)), helper_log_(std::move(helper_log)), drone_host_(std::move(drone_host)) {}

void LinkClient::update(double now_ms) {
    receive(now_ms);
    if (due(last_second_ms_, now_ms, 1000)) every_second();
    if (due(last_host_check_ms_, now_ms, kHostCheckMs)) correct_drone_host();
}

void LinkClient::receive(double now_ms) {
    while (const auto packet = receiver_.receive()) {
        auto message = read_link_message(*packet);
        if (!message) {
            ++state_.unreadable;
        } else if (auto* status = std::get_if<LinkStatus>(&*message)) {
            take(std::move(*status), now_ms);
        } else if (auto* params = std::get_if<ParamStatus>(&*message)) {
            state_.params = std::move(*params);
            params_received_ms_ = now_ms;
        }
    }
    if (params_received_ms_) state_.params_age_s = (now_ms - *params_received_ms_) / 1000;
    if (received_ms_) state_.status_age_s = (now_ms - *received_ms_) / 1000;
}

void LinkClient::take(LinkStatus status, double now_ms) {
    if (state_.status && status.seq > state_.status->seq) state_.missed += status.seq - state_.status->seq - 1;
    state_.status = std::move(status);
    received_ms_ = now_ms;
}

/// 起動したときと、その後1秒ごと。
void LinkClient::every_second() {
    // 一度つながったあとは起動し直さない。飛行中に黙ってやり直すより、つながっていないと知らせるほうがよい
    if (!state_.status) start_helper();
    // 画面が突然落ちても通信係が残らないように、見張ってもらう
    send(request::ExitWithScreen{getpid()});
}

/// 通信係が動いていなければ起動する。
void LinkClient::start_helper() {
    if (helper_process_.running() || UdpSocket::port_in_use(kHelperPort)) return;
    try {
        helper_process_.start(helper_, helper_log_);
        state_.problem.clear();
    } catch (const std::system_error& e) {
        state_.problem = e.what();
    }
}

/// 通信係が別の IP を持っていたら（起動したばかりのときも）、こちらの設定を送る。
void LinkClient::correct_drone_host() const {
    if (state_.status && state_.status->drone.host.value_or("") != drone_host_) {
        send(request::SetDroneHost{drone_host_});
    }
}

void LinkClient::send(const LinkRequest& request) const { sender_.send(write_link_request(request), kHelperPort); }

void LinkClient::set_drone_host(const std::string& host) {
    drone_host_ = host;
    correct_drone_host();
}

void LinkClient::stop() {
    send(request::Shutdown{});
    helper_process_.stop(kStopWaitMs);
}
