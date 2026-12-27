#pragma once

#include <optional>
#include <string>
#include <string_view>

#include "link_messages.hpp"

/// 通信係とやり取りする JSON の読み書き。形は Swift の Codable が決めるもので、
/// 見本（tests/samples/）は Swift の試験 LinkSampleTests が書き出している。

/// 読めない・壊れている・要る項目が無いときは空を返す（例外は出さない）。
std::optional<LinkMessage> read_link_message(std::string_view json);

std::string write_link_request(const LinkRequest& request);
