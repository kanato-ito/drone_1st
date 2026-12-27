#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "helper_process.hpp"
#include "link_messages.hpp"
#include "udp_socket.hpp"

/// 通信係について、画面が知っていること。
struct LinkState {
    std::optional<LinkStatus> status;    ///< 最後に届いた状態
    std::optional<double> status_age_s;  ///< それが届いてからの時間
    std::optional<ParamStatus> params;   ///< 最後に届いた、パラメータの様子
    std::optional<double> params_age_s;  ///< それが届いてからの時間
    std::uint64_t missed = 0;      ///< 通し番号の飛びから数えた、取りこぼした状態の数
    std::uint64_t unreadable = 0;  ///< 読めなかった知らせの数
    std::string problem;           ///< 通信係を起動できないときの理由（無ければ空）
};

/// 通信係とのつなぎ役。起動し、状態を受け、指示を送る（Swift の LinkModel と同じ役目）。
class LinkClient {
public:
    static constexpr std::uint16_t kHelperPort = 47101;  ///< 画面 → 通信係
    static constexpr std::uint16_t kScreenPort = 47102;  ///< 通信係 → 画面

    /// 状態を受けるポートが取れなければ std::system_error を投げる（画面がもう1つ開いている）。
    LinkClient(std::filesystem::path helper, std::filesystem::path helper_log, std::string drone_host);

    /// 1コマに1回呼ぶ。届いた状態を読み、決まった間隔で送るものを送る。
    void update(double now_ms);

    void send(const LinkRequest& request) const;

    /// 機体の IP を変える。空なら、機体へは何も送らない。
    void set_drone_host(const std::string& host);
    const std::string& drone_host() const { return drone_host_; }

    /// 通信係を終わらせる。指示で終わらなければ、自分が起動したものだけ止める。
    void stop();

    const LinkState& state() const { return state_; }

private:
    void receive(double now_ms);
    void take(LinkStatus status, double now_ms);
    void every_second();
    void start_helper();
    void correct_drone_host() const;

    UdpSocket receiver_{kScreenPort};
    UdpSocket sender_;
    HelperProcess helper_process_;
    std::filesystem::path helper_;
    std::filesystem::path helper_log_;
    std::string drone_host_;
    LinkState state_;
    std::optional<double> received_ms_;
    std::optional<double> params_received_ms_;
    std::optional<double> last_second_ms_;
    std::optional<double> last_host_check_ms_;
};
