#include "link_json.hpp"

#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

using nlohmann::json;

namespace {

// 読み方の決まり：項目が無い・型が違うときは例外を出し、read_link_message でまとめて受ける。

double number(const json& value) {
    if (!value.is_number()) throw std::runtime_error("数ではない");
    return value.get<double>();
}

/// 整数。型に入らない値も誤りにする。
template <typename T>
T integer(const json& value) {
    if (!value.is_number_unsigned()) throw std::runtime_error("0 以上の整数ではない");
    const auto wide = value.get<std::uint64_t>();
    if (wide > std::numeric_limits<T>::max()) throw std::runtime_error("数が大きすぎる");
    return static_cast<T>(wide);
}

template <std::size_t N>
std::array<double, N> numbers(const json& value) {
    if (!value.is_array() || value.size() != N) throw std::runtime_error("数の並びの長さが違う");
    std::array<double, N> result{};
    for (std::size_t i = 0; i < N; ++i) result[i] = number(value[i]);
    return result;
}

/// あれば読む。Swift の nil は、キーごと無い。
template <typename Read>
auto optional_item(const json& object, const char* key, Read read) -> std::optional<decltype(read(object))> {
    if (!object.is_object()) throw std::runtime_error("項目の集まりではない");
    const auto found = object.find(key);
    if (found == object.end() || found->is_null()) return std::nullopt;
    return read(*found);
}

std::string string(const json& value) { return value.get<std::string>(); }

LogRecord read_record(const json& j) {
    LogRecord r;
    r.state = integer<std::uint8_t>(j.at("state"));
    r.estop_reason = integer<std::uint8_t>(j.at("estopReason"));
    r.descent_reason = integer<std::uint8_t>(j.at("descentReason"));
    r.takeover_reason = integer<std::uint8_t>(j.at("takeoverReason"));
    r.active_controller = integer<std::uint8_t>(j.at("activeController"));
    r.flags = integer<std::uint8_t>(j.at("flags"));
    r.battery_mv = integer<std::uint16_t>(j.at("batteryMv"));
    r.proc_us = integer<std::uint16_t>(j.at("procUs"));
    r.int1_missed = integer<std::uint16_t>(j.at("int1Missed"));
    r.dropped_total = integer<std::uint32_t>(j.at("droppedTotal"));
    r.attitude = numbers<3>(j.at("attitude"));
    r.target_attitude = numbers<3>(j.at("targetAttitude"));
    r.duty = numbers<4>(j.at("duty"));
    return r;
}

DroneLink read_drone(const json& j) {
    DroneLink d;
    d.host = optional_item(j, "host", string);
    d.sending = string(j.at("sending"));
    d.records = integer<std::uint64_t>(j.at("records"));
    d.missing_records = integer<std::uint64_t>(j.at("missingRecords"));
    d.duplicate_packets = integer<std::uint64_t>(j.at("duplicatePackets"));
    d.bad_packets = integer<std::uint64_t>(j.at("badPackets"));
    d.last_log_age_s = optional_item(j, "lastLogAge", number);
    d.latest = optional_item(j, "latest", read_record);
    return d;
}

Recording read_recording(const json& j) {
    Recording r;
    r.active = j.at("active").get<bool>();
    r.file = optional_item(j, "file", string);
    r.seconds = number(j.at("seconds"));
    r.bytes = integer<std::uint64_t>(j.at("bytes"));
    r.error = optional_item(j, "error", string);
    return r;
}

ControlCommand read_command(const json& j) {
    return {.throttle = number(j.at("throttle")), .flags = integer<std::uint32_t>(j.at("flags"))};
}

Sticks read_sticks(const json& j) {
    return {.left_x = number(j.at("leftX")),
            .left_y = number(j.at("leftY")),
            .right_x = number(j.at("rightX")),
            .right_y = number(j.at("rightY"))};
}

ScreenButtons read_screen_buttons(const json& status) {
    const json& j = status.at("pad");
    return {.right_shoulder = j.at("rightShoulder").get<bool>(),
            .dpad_up = j.at("dpadUp").get<bool>(),
            .dpad_down = j.at("dpadDown").get<bool>(),
            .dpad_left = j.at("dpadLeft").get<bool>(),
            .dpad_right = j.at("dpadRight").get<bool>(),
            .a = status.at("screenButtonA").get<bool>(),
            .x = j.at("buttonX").get<bool>(),
            .left_trigger = number(j.at("leftTrigger")),
            .right_trigger = number(j.at("rightTrigger"))};
}

LinkStatus read_status(const json& j) {
    LinkStatus s;
    s.seq = integer<std::uint32_t>(j.at("seq"));
    s.controller_connected = j.at("controllerConnected").get<bool>();
    s.controller_name = optional_item(j, "controllerName", string);
    s.controller_disconnects = integer<std::uint32_t>(j.at("controllerDisconnects"));
    s.sticks = read_sticks(j.at("pad"));
    // 画面だけ新しくて通信係が古いときも、計器は動くようにする（コントローラーの画面操作だけが効かない）
    if (j.contains("screenButtonA")) s.screen_buttons = read_screen_buttons(j);
    s.command = optional_item(j, "command", read_command);
    s.estop_latched = j.at("estopLatched").get<bool>();
    s.max_tick_late_ms = number(j.at("maxTickLateMs"));
    s.drone = read_drone(j.at("drone"));
    s.recording = read_recording(j.at("recording"));
    return s;
}

float small_number(const json& value) { return static_cast<float>(number(value)); }

ParamWriteResult read_write_result(const json& j) {
    ParamWriteResult r;
    r.requested = small_number(j.at("requested"));
    r.result_code = optional_item(j, "resultCode", integer<std::uint8_t>);
    r.message = optional_item(j, "message", string);
    r.serial = integer<std::uint32_t>(j.at("serial"));
    return r;
}

ParamEntry read_entry(const json& j) {
    ParamEntry e;
    e.value = optional_item(j, "value", small_number);
    e.pending = j.at("pending").get<bool>();
    e.read_error = optional_item(j, "readError", string);
    e.last_write = optional_item(j, "lastWrite", read_write_result);
    return e;
}

/// Swift は [UInt16: ParamEntry] を [番号, 様子, 番号, 様子, …] という1本の並びにする。
std::map<std::uint16_t, ParamEntry> read_entries(const json& j) {
    if (!j.is_array() || j.size() % 2 != 0) throw std::runtime_error("entries の形が違う");
    std::map<std::uint16_t, ParamEntry> entries;
    for (std::size_t i = 0; i < j.size(); i += 2) entries[integer<std::uint16_t>(j[i])] = read_entry(j[i + 1]);
    return entries;
}

ParamConnection read_connection(const json& j) {
    if (j.contains("noHost")) return ParamConnection::no_host;
    if (j.contains("connecting")) return ParamConnection::connecting;
    if (j.contains("connected")) return ParamConnection::connected;
    if (j.contains("failed")) return ParamConnection::failed;
    throw std::runtime_error("知らない接続の様子");
}

ParamStatus read_params(const json& j) {
    ParamStatus s;
    const json& connection = j.at("connection");
    s.connection = read_connection(connection);
    if (s.connection == ParamConnection::failed) s.failure = string(connection.at("failed").at("_0"));
    s.host = optional_item(j, "host", string);
    s.entries = read_entries(j.at("entries"));
    s.drone_rebooted = j.at("droneRebooted").get<bool>();
    s.in_flight = integer<std::uint32_t>(j.at("inFlight"));
    s.queued = integer<std::uint32_t>(j.at("queued"));
    return s;
}

// Swift の enum は {"名前": {中身}} の形になる。名前の付いていない中身は "_0"。
json to_json(const request::Shutdown&) { return {{"shutdown", json::object()}}; }
json to_json(const request::ClearEstop&) { return {{"clearEstop", json::object()}}; }
json to_json(const request::SetDroneHost& r) { return {{"setDroneHost", {{"_0", r.host}}}}; }
json to_json(const request::UseAForScreen& r) { return {{"useAForScreen", {{"_0", r.on}}}}; }
json to_json(const request::StartRecording&) { return {{"startRecording", json::object()}}; }
json to_json(const request::StopRecording&) { return {{"stopRecording", json::object()}}; }
json to_json(const request::ReadParams& r) { return {{"readParams", {{"_0", r.ids}}}}; }
json to_json(const request::WriteParams& r) {
    json writes = json::array();
    for (const ParamWrite& w : r.writes) writes.push_back({{"id", w.id}, {"value", shortest_double(w.value)}});
    return {{"writeParams", {{"_0", writes}}}};
}
json to_json(const request::AcknowledgeReboot&) { return {{"acknowledgeReboot", json::object()}}; }
json to_json(const request::ExitWithScreen& r) { return {{"exitWithScreen", {{"pid", r.pid}}}}; }

}  // namespace

std::optional<LinkMessage> read_link_message(std::string_view text) {
    try {
        const json message = json::parse(text);
        if (message.contains("status")) return read_status(message.at("status").at("_0"));
        if (message.contains("params")) return read_params(message.at("params").at("_0"));
    } catch (const std::exception&) {
        // 下で空を返す
    }
    return std::nullopt;
}

std::string write_link_request(const LinkRequest& request) {
    return std::visit([](const auto& r) { return to_json(r).dump(); }, request);
}
