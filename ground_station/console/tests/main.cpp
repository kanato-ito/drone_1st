// 端末・通信係・機体が無くても確かめられる部分の試験。
#include <fstream>
#include <iostream>
#include <sstream>

#include "check.hpp"
#include "link_json.hpp"

namespace {
int failures = 0;
}

void check(bool ok, const std::string& what) {
    if (!ok) ++failures;
    std::cout << (ok ? "ok    " : "FAIL  ") << what << "\n";
}

std::string sample(const std::string& name) {
    std::ifstream in(std::string(SAMPLES_DIR) + "/" + name + ".json");
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
}

LinkState state_from(const std::string& status_name) {
    const auto message = read_link_message(sample(status_name));
    LinkState link;
    link.status = std::get<LinkStatus>(message.value());
    link.status_age_s = 0;
    return link;
}

int main() {
    test_boot();
    test_link();
    test_view();
    test_pad();
    test_params();
    test_screen();
    test_terminal();
    std::cout << (failures == 0 ? "ALL PASS\n" : "FAIL\n");
    return failures == 0 ? 0 : 1;
}
