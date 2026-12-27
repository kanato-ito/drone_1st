#include "settings_screen.hpp"

#include <format>

#include "files.hpp"
#include "theme.hpp"

using ftxui::Element;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

Element row(const std::string& name, const Element& content) {
    return hbox({label(name) | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, 12), content});
}

/// 今変えられるときは、Params の欄と同じ背景を付ける。
Element host_field(const SettingsPage& page, const LinkState& link, const std::string& host) {
    if (page.editing()) {
        const Element typed = colored(page.input().text(), kBright);
        return hbox({page.input().selected() ? typed | ftxui::inverted : typed, text(" ") | ftxui::inverted});
    }
    const Element shown = host.empty() ? colored("未設定（機体へは何も送りません）", kOrange)
                                       : colored(std::format("{:<15}", host), kBright) | ftxui::bold;
    return may_be_flying(link) ? shown : shown | ftxui::bgcolor(kField);
}

std::string recording_file(const LinkState& link) {
    if (!link.status || !link.status->recording.file) return "—";
    const Recording& r = link.status->recording;
    return short_path(*r.file) + (r.active ? "  (recording)" : "  (closed)");
}

}  // namespace

Element settings_screen(const SettingsPage& page, const LinkState& link, const std::string& drone_host) {
    return vbox({
        heading("Drone"),
        row("IP", host_field(page, link, drone_host)),
        row("Control", value("UDP 47001, 50 Hz")),
        row("Log", value("UDP 47002 on this Mac")),
        row("Params", value("TCP 47003")),
        toned(page.notice()),
        heading("Files"),
        row("Logs", value(short_path(flight_logs_path().string()))),
        row("Last log", value(recording_file(link))),
        row("Param sets", value(short_path(param_sets_path().string()))),
        row("GSLink out", value(short_path(helper_log_path().string()))),
        row("Settings", value(short_path(settings_path().string()))),
    });
}

std::string settings_keys(const SettingsPage& page) {
    return page.editing() ? "Enter: apply (empty: send nothing) | Esc: cancel"
                          : "Enter: edit IP | f: use 127.0.0.1 (FakeDrone)";
}
