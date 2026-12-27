#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

/// Mac の中だけ（127.0.0.1）で使う UDP。待たずに読み書きする。
class UdpSocket {
public:
    /// port を渡すと、そのポートで受ける。取れなければ std::system_error を投げる。
    explicit UdpSocket(std::optional<std::uint16_t> port = std::nullopt);
    ~UdpSocket();
    UdpSocket(const UdpSocket&) = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    /// 相手がいなくても気にしない。
    void send(std::string_view data, std::uint16_t port) const;

    /// 届いているものを1つ取り出す。無ければ空。中身は、次に receive を呼ぶまで使える。
    std::optional<std::string_view> receive();

    /// ほかのプロセスがこのポートを使っているか。
    static bool port_in_use(std::uint16_t port);

private:
    int fd_ = -1;
    std::vector<char> buffer_;
};

/// "192.168.1.50" のような IPv4 の書き方として正しいか。
bool is_ipv4(const std::string& text);
