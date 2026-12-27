#include "pad_input.hpp"

#include <algorithm>

namespace {

constexpr double kStaleS = 0.2;           ///< 通信係の知らせ（50Hz）がこれより古ければ、途切れたとみなす
constexpr double kRepeatDelayMs = 400;    ///< 押し続けてから、くり返し始めるまで
constexpr double kRepeatIntervalMs = 100;
constexpr double kTriggerPress = 0.5;     ///< これを超えたら、トリガーを押した
constexpr double kTriggerRelease = 0.3;   ///< これを下回ったら、離した。間は前のまま（境目で何度も押さないように）

constexpr std::array kDirections = {PadAction::up, PadAction::down, PadAction::left, PadAction::right};

/// 押し続けると、くり返すか
bool can_repeat(PadAction a) {
    return std::ranges::find(kDirections, a) != kDirections.end() || a == PadAction::decrease || a == PadAction::increase;
}

bool trigger_down(double pull, bool was_down) { return was_down ? pull >= kTriggerRelease : pull > kTriggerPress; }

}  // namespace

std::optional<PadState> pad_state(const LinkState& link) {
    if (!link.status || !link.status->controller_connected) return std::nullopt;
    if (link.status_age_s.value_or(kStaleS) >= kStaleS) return std::nullopt;
    return PadState{link.status->screen_buttons, link.status->controller_disconnects};
}

std::vector<PadAction> PadInput::update(const std::optional<PadState>& pad, double now_ms) {
    if (!pad) {
        connection_.reset();
        return {};
    }
    const auto before = buttons_;
    read(pad->buttons);
    if (connection_ != pad->connection) {
        for (Button& b : buttons_) b.ignored = b.down;
    }
    connection_ = pad->connection;
    ignore_conflicts(before);

    std::vector<PadAction> actions;
    for (std::size_t i = 0; i < kButtons; ++i) {
        Button& b = buttons_[i];
        const auto action = static_cast<PadAction>(i);
        if (!b.down || b.ignored) continue;
        const bool pressed = !before[i].down;
        const bool repeats = can_repeat(action) && now_ms >= b.next_ms;
        if (!pressed && !repeats) continue;
        b.next_ms = now_ms + (pressed ? kRepeatDelayMs : kRepeatIntervalMs);
        actions.push_back(action);
        if (action == PadAction::next_page) {  // 押したままの RT などが、次の画面で急に効かないように
            for (Button& other : buttons_) other.ignored = other.down;
        }
    }
    return actions;
}

/// 今押されているかを写す。離されたボタンは、また使えるようにする。
void PadInput::read(const ScreenButtons& now) {
    at(PadAction::next_page).down = now.right_shoulder;
    at(PadAction::up).down = now.dpad_up;
    at(PadAction::down).down = now.dpad_down;
    at(PadAction::left).down = now.dpad_left;
    at(PadAction::right).down = now.dpad_right;
    at(PadAction::submit).down = now.a;
    at(PadAction::cancel).down = now.x;
    at(PadAction::decrease).down = trigger_down(now.left_trigger, at(PadAction::decrease).down);
    at(PadAction::increase).down = trigger_down(now.right_trigger, at(PadAction::increase).down);
    for (Button& b : buttons_) b.ignored = b.ignored && b.down;
}

/// 一緒に押されたボタン。十字キーは先に押した方向だけを続け、LT と RT は両方とも効かなくする。
void PadInput::ignore_conflicts(const std::array<Button, kButtons>& before) {
    const auto held = [&](PadAction a) { return at(a).down && !at(a).ignored; };
    const auto held_before = [&](PadAction a) { return held(a) && before[static_cast<std::size_t>(a)].down; };
    auto keep = std::ranges::find_if(kDirections, held_before);
    if (keep == kDirections.end()) keep = std::ranges::find_if(kDirections, held);
    for (const PadAction d : kDirections) {
        if (keep != kDirections.end() && d != *keep) at(d).ignored = at(d).down;
    }
    if (at(PadAction::decrease).down && at(PadAction::increase).down) {
        at(PadAction::decrease).ignored = at(PadAction::increase).ignored = true;
    }
}
