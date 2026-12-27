#pragma once

#include <map>

#include "boot.hpp"
#include "link_client.hpp"

/// 起動画面のある瞬間を作る。試験と道具で使う。

/// 見本の状態を、点検が全部通る形に直す：STANDBY、モーター停止、スティック中央、設定が読めている。
inline LinkState ready_link(LinkState link) {
    link.status->sticks = {};
    link.status->command->throttle = 0;
    LogRecord& record = *link.status->drone.latest;
    record.state = static_cast<std::uint8_t>(DroneState::standby);
    record.flags = 0;
    record.active_controller = 0;
    record.duty = {};
    record.battery_mv = 4000;
    ParamStatus params;
    params.connection = ParamConnection::connected;
    params.host = link.status->drone.host;
    for (const ParamDef& def : all_params()) params.entries[def.id].value = def.default_value;
    link.params = params;
    link.params_age_s = 0;
    return link;
}

/// 点検が全部終わってから seconds 秒の起動画面。負なら起動中（-1 なら、終わる 1 秒前）。
inline Boot boot_at(const LinkState& ready, double seconds) {
    const double ready_ms = static_cast<double>(Preflight::total()) * Preflight::kStepMs;
    const double end_ms = ready_ms + seconds * 1000;
    Boot boot(0);
    for (double now = 0; now < end_ms; now += Preflight::kStepMs) boot.update(ready, false, now);
    boot.update(ready, false, end_ms);
    return boot;
}
