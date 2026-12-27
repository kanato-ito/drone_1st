#include "details.hpp"

#include <cstdlib>
#include <format>
#include <numbers>

#include "theme.hpp"

using ftxui::Element;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

/// 左に名前、右に中身の1行
Element row(const std::string& name, const Element& content) {
    return hbox({label(name) | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, 9), content});
}

/// 角度の行。1軸の試験台で使うので、0.1° まで出す。
Element angle_row(const std::string& name, const std::optional<Angles>& angles) {
    if (!angles) return row(name, value(std::format("{:>9}{:>9}{:>9}", "—", "—", "—")));
    const auto degrees = [](double rad) { return std::format("{:+.1f}°", rad * 180 / std::numbers::pi); };
    return row(name, value(std::format("{:>9}{:>9}{:>9}", degrees(angles->roll), degrees(angles->pitch),
                                       degrees(angles->yaw))));
}

/// 送っている旗。立っているものだけ色がつく。
Element flags_row(const LinkStatus& s) {
    const std::uint32_t flags = s.command ? s.command->flags : 0;
    const auto flag = [flags](const std::string& name, std::uint32_t bit, Tone tone) {
        const bool on = (flags & bit) != 0;
        return colored(name + "  ", color_of(on ? tone : Tone::dim)) | (on ? ftxui::bold : ftxui::nothing);
    };
    return row("Flags", hbox({flag("arm (A)", control_flag::arm, Tone::good),
                              flag("disarm (X)", control_flag::disarm, Tone::normal),
                              flag("to PID (Y)", control_flag::takeover_pid, Tone::takeover),
                              flag("estop (B)", control_flag::estop, Tone::danger)}));
}

Element sticks_row(const Sticks& p) {
    return row("Sticks", value(std::format("L x {:+.2f} y {:+.2f}   R x {:+.2f} y {:+.2f}   (raw)", p.left_x, p.left_y,
                                           p.right_x, p.right_y)));
}

/// ホームフォルダを ~ に縮める。
std::string short_path(const std::string& path) {
    const char* home = std::getenv("HOME");
    if (home == nullptr || !path.starts_with(home)) return path;
    return "~" + path.substr(std::string(home).size());
}

Element recording_row(const Recording& r) {
    const std::string file = r.file ? short_path(*r.file) + (r.active ? "" : "  (closed)") : "—";
    return row("File", value(file));
}

Element helper_row(const LinkState& link, const LinkStatus& s) {
    return row("Helper", value(std::format("seq {}  missed {}  unreadable {}  late {:.1f} ms", s.seq, link.missed,
                                           link.unreadable, s.max_tick_late_ms)));
}

Element pad_row(const LinkStatus& s) {
    return row("Pad", value(std::format("{}  disconnects {}", s.controller_name.value_or("—"),
                                        s.controller_disconnects)));
}

Element log_row(const DroneLink& d) {
    const std::string age = d.last_log_age_s ? std::format("{:.2f} s ago", *d.last_log_age_s) : "—";
    return row("Log", value(std::format("{}  records {}  missing {}  dup {}  bad {}", age, d.records,
                                        d.missing_records, d.duplicate_packets, d.bad_packets)));
}

Element drone_row(const DroneLink& d) {
    const std::string sending = d.sending.empty() ? "—" : d.sending;
    return row("Drone", value(std::format("{}  sending {}", d.host.value_or("—"), sending)));
}

/// 機体の中の処理：1周期の処理時間、INT1 の取りこぼし、機体が捨てたログ
Element loop_row(const DroneLink& d) {
    if (!d.latest) return row("Loop", value("—"));
    const LogRecord& r = *d.latest;
    return row("Loop", value(std::format("proc {} us  int1 missed {}  dropped {}", r.proc_us, r.int1_missed,
                                         r.dropped_total)));
}

Element image_row(const ImageCounts& c) {
    return row("Image", value(std::format("shown {}  skipped {}  errors {}  {}", c.shown, c.skipped, c.errors,
                                          c.last_error)));
}

}  // namespace

Element details(const LinkState& link, const FlightView& view, const ImageCounts& images) {
    const LinkStatus s = link.status.value_or(LinkStatus{});
    std::optional<Angles> attitude, target;
    if (view.telemetry) {
        attitude = view.telemetry->attitude;
        target = view.telemetry->target;
    }
    return vbox({
        hbox({heading("Details"), dim_text(std::format("{:>11}{:>9}{:>9}", "roll", "pitch", "yaw"))}),
        angle_row("Angle", attitude),
        angle_row("Target", target),
        sticks_row(s.sticks),
        flags_row(s),
        pad_row(s),
        helper_row(link, s),
        drone_row(s.drone),
        log_row(s.drone),
        loop_row(s.drone),
        recording_row(s.recording),
        image_row(images),
    });
}
