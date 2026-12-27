#include "udp_socket.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <system_error>

namespace {

constexpr std::size_t kMaxPacket = 65'507;  ///< UDP で送れる一番大きな中身

sockaddr_in loopback(std::uint16_t port) {
    sockaddr_in address{};
    address.sin_len = sizeof(address);
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return address;
}

}  // namespace

UdpSocket::UdpSocket(std::optional<std::uint16_t> port) : fd_(socket(AF_INET, SOCK_DGRAM, 0)) {
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "socket");
    fcntl(fd_, F_SETFL, O_NONBLOCK);
    fcntl(fd_, F_SETFD, FD_CLOEXEC);  // 起動した通信係に引き継がない
    if (!port) return;
    const sockaddr_in address = loopback(*port);
    if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        const int error = errno;
        close(fd_);
        throw std::system_error(error, std::generic_category(), "bind");
    }
    buffer_.resize(kMaxPacket);
}

UdpSocket::~UdpSocket() { close(fd_); }

void UdpSocket::send(std::string_view data, std::uint16_t port) const {
    const sockaddr_in address = loopback(port);
    sendto(fd_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&address), sizeof(address));
}

std::optional<std::string_view> UdpSocket::receive() {
    const ssize_t size = recv(fd_, buffer_.data(), buffer_.size(), 0);
    if (size < 0) return std::nullopt;
    return std::string_view(buffer_.data(), static_cast<std::size_t>(size));
}

bool UdpSocket::port_in_use(std::uint16_t port) {
    try {
        const UdpSocket probe(port);
        return false;
    } catch (const std::system_error& e) {
        return e.code().value() == EADDRINUSE;
    }
}

bool is_ipv4(const std::string& text) {
    in_addr address{};
    return inet_pton(AF_INET, text.c_str(), &address) == 1;
}
