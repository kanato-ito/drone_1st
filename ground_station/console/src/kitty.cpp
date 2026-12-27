#include "kitty.hpp"

#include <algorithm>
#include <charconv>
#include <format>

namespace kitty {
namespace {

constexpr std::string_view kBegin = "\x1b_";
constexpr std::string_view kEnd = "\x1b\\";
/// これより長い返事は来ないので、終わりを見失ったとみなす
constexpr std::size_t kMaxReply = 1024;

std::string command(std::string_view keys, std::string_view payload = "") {
    return std::format("{}G{};{}{}", kBegin, keys, payload, kEnd);
}

/// "Gi=1;OK" の形を読む。
std::optional<Reply> parse_reply(std::string_view body) {
    const auto semicolon = body.find(';');
    const auto key = body.find("i=");
    if (semicolon == std::string_view::npos || key == std::string_view::npos || key > semicolon) {
        return std::nullopt;
    }
    Reply reply;
    const auto digits = body.substr(key + 2, semicolon - key - 2);
    const auto result = std::from_chars(digits.data(), digits.data() + digits.size(), reply.id);
    if (result.ec != std::errc{}) return std::nullopt;
    reply.message = body.substr(semicolon + 1);
    return reply;
}

}  // namespace

std::string show_shared_memory(std::uint32_t id, const std::string& name, int width, int height,
                               const Placement& place) {
    // ターミナルの行と列は 1 から数える。C=1：画像を出してもカーソルを動かさない
    const std::string move = std::format("\x1b[{};{}H", place.top + 1, place.left + 1);
    const std::string keys = std::format("a=T,t=s,f=32,i={},s={},v={},c={},r={},C=1", id, width, height,
                                         place.columns, place.rows);
    return move + command(keys, base64(name));
}

std::string remove_image(std::uint32_t id) { return command(std::format("a=d,d=I,i={},q=2", id)); }

std::string remove_all_images() { return command("a=d,d=A,q=2"); }

std::string query_support(std::uint32_t id) {
    return command(std::format("a=q,t=d,f=24,s=1,v=1,i={}", id), "AAAA");
}

std::string base64(std::string_view bytes) {
    constexpr std::string_view table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (std::size_t i = 0; i < bytes.size(); i += 3) {
        // 3バイト（24ビット）を、6ビットずつ4文字にする。足りないところは = で埋める
        const std::size_t count = std::min<std::size_t>(3, bytes.size() - i);
        std::uint32_t bits = 0;
        for (std::size_t k = 0; k < 3; ++k) {
            bits = bits << 8 | (k < count ? static_cast<std::uint8_t>(bytes[i + k]) : 0u);
        }
        for (std::size_t k = 0; k < 4; ++k) {
            out += k <= count ? table[bits >> (18 - 6 * k) & 63] : '=';
        }
    }
    return out;
}

bool ReplyReader::feed(const ftxui::Event& event) {
    const std::string& input = event.input();
    if (!reading_) {
        if (input != kBegin) return false;
        reading_ = true;
        body_.clear();
        return true;
    }
    if (input == kEnd) {
        reading_ = false;
        reply_ = parse_reply(body_);
        return true;
    }
    // 描き直しの合図（Custom）など、文字でないイベントは混ざっても無視する
    if (!event.is_character()) return false;
    // 返事は必ず G で始まる。違えば、人が Alt+_ を押しただけなので、ふつうのキーに戻す
    const bool broken = body_.empty() ? input != "G" : body_.size() > kMaxReply;
    if (broken) {
        reading_ = false;
        return false;
    }
    body_ += input;
    return true;
}

std::optional<Reply> ReplyReader::take() {
    std::optional<Reply> reply = std::move(reply_);
    reply_.reset();
    return reply;
}

}  // namespace kitty
