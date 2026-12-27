#pragma once

#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "link_json.hpp"
#include "link_client.hpp"

/// 通信係の JSON のファイル（tests/samples/ など）を読み、たった今届いたことにする。
inline LinkState read_sample_state(const std::string& file) {
    std::ifstream in(file);
    const std::string text{std::istreambuf_iterator<char>(in), {}};
    const auto message = read_link_message(text);
    if (!message || !std::holds_alternative<LinkStatus>(*message)) throw std::runtime_error("状態の JSON ではない");
    LinkState link;
    link.status = std::get<LinkStatus>(*message);
    link.status_age_s = 0;
    return link;
}
