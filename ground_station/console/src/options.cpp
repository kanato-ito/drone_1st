#include "options.hpp"

#include "udp_socket.hpp"

std::optional<Options> parse_options(const std::vector<std::string>& arguments) {
    if (arguments.size() % 2 != 0) return std::nullopt;  // 名前と値の組になっていない
    Options options;
    for (std::size_t i = 0; i < arguments.size(); i += 2) {
        const std::string& name = arguments[i];
        const std::string& value = arguments[i + 1];
        if (name == "--drone" && is_ipv4(value)) {
            options.drone_host = value;
        } else if (name == "--link") {
            options.helper = value;
        } else {
            return std::nullopt;
        }
    }
    return options;
}
