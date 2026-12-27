#include "options.hpp"

#include <algorithm>
#include <stdexcept>

std::optional<Options> parse_options(const std::vector<std::string>& arguments) {
    if (arguments.size() % 2 != 0) return std::nullopt;  // 名前と値の組になっていない
    Options options;
    try {
        for (std::size_t i = 0; i < arguments.size(); i += 2) {
            const std::string& name = arguments[i];
            const std::string& value = arguments[i + 1];
            if (name == "--fps") {
                options.fps = std::clamp(std::stoi(value), 1, 120);
            } else if (name == "--seconds") {
                options.seconds = std::stod(value);
            } else if (name == "--report") {
                options.report = value;
            } else {
                return std::nullopt;
            }
        }
    } catch (const std::logic_error&) {  // 数として読めない・大きすぎる
        return std::nullopt;
    }
    return options;
}
