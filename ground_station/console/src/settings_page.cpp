#include "settings_page.hpp"

#include "udp_socket.hpp"

using ftxui::Event;

std::optional<std::string> SettingsPage::on_key(const Event& key, const LinkState& link, const std::string& current) {
    notice_ = {};
    if (editing_) {
        if (key == Event::Return) return apply(input_.text(), link);
        if (key == Event::Escape) editing_ = false;
        input_.on_event(key);
    } else if (key == Event::Return && changeable(link)) {
        input_.begin(current);
        editing_ = true;
    } else if (key == Event::Character('f')) {
        return apply("127.0.0.1", link);
    }
    return std::nullopt;
}

/// 飛行中に相手を変えると、今の機体に操縦が届かなくなり、降下が始まってしまう。
bool SettingsPage::changeable(const LinkState& link) {
    if (!may_be_flying(link)) return true;
    say(Tone::warning, "変更できません：飛行中かもしれません（変えると操縦が切れて降下します）");
    return false;
}

std::optional<std::string> SettingsPage::apply(const std::string& host, const LinkState& link) {
    if (!changeable(link)) return std::nullopt;
    if (!host.empty() && !is_ipv4(host)) {
        say(Tone::danger, "IP アドレスとして読めません（例：192.168.1.50）");
        return std::nullopt;
    }
    editing_ = false;
    return host;
}
