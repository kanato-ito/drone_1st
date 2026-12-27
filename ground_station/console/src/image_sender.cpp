#include "image_sender.hpp"

#include <unistd.h>

#include <format>
#include <iostream>

#include "clock.hpp"
#include "shared_memory.hpp"

namespace {

constexpr std::uint32_t kQueryId = 99;
constexpr double kSupportTimeoutMs = 2000;
constexpr double kReplyTimeoutMs = 1000;

}  // namespace

void ImageSender::start() {
    asked_ms_ = now_ms();
    std::cout << kitty::query_support(kQueryId) << std::flush;
}

ImageSender::Support ImageSender::check_support() const {
    if (supported_) return Support::yes;
    return now_ms() - asked_ms_ < kSupportTimeoutMs ? Support::unknown : Support::none;
}

void ImageSender::send(const std::optional<Telemetry>& telemetry, const Limits& limits, int width_px,
                       const kitty::Placement& place) {
    if (!supported_ || !ready()) return;
    const std::uint32_t id = next_id_;
    const int height_px = InstrumentPainter::height_for(width_px);
    const std::string name = shared_memory_name(id);
    try {
        SharedMemory memory(name, static_cast<std::size_t>(width_px) * static_cast<std::size_t>(height_px) * 4);
        painter_.paint(telemetry, limits, width_px, memory.bytes());
    } catch (const std::exception& e) {
        SharedMemory::remove(name);
        counts_.add_error(e.what());
        return;
    }
    waiting_ = Waiting{id, now_ms()};
    next_id_ = 3 - id;
    std::cout << kitty::show_shared_memory(id, name, width_px, height_px, place) << kitty::remove_image(next_id_)
              << std::flush;
    ++counts_.shown;
}

/// 次の絵を送ってよいか。端末が追いついていなければ、ためずに休む（1秒返事が無ければあきらめる）。
bool ImageSender::ready() {
    if (!waiting_) return true;
    if (now_ms() - waiting_->since_ms < kReplyTimeoutMs) {
        ++counts_.skipped;
        return false;
    }
    counts_.add_error("1秒たっても返事が無い");
    waiting_.reset();
    remove_shared_memory();
    return true;
}

bool ImageSender::on_event(const ftxui::Event& event) {
    const bool consumed = replies_.feed(event);
    const auto reply = replies_.take();
    if (!reply) return consumed;
    if (reply->id == kQueryId) {
        if (reply->message == "OK") supported_ = true;
    } else if (waiting_ && waiting_->id == reply->id) {
        if (reply->message != "OK") {
            counts_.add_error(reply->message);
            SharedMemory::remove(shared_memory_name(reply->id));
        }
        waiting_.reset();
    }
    return consumed;
}

void ImageSender::clear() { std::cout << kitty::remove_all_images(); }

void ImageSender::stop() {
    std::cout << kitty::remove_all_images() << std::flush;
    remove_shared_memory();
}

std::string ImageSender::shared_memory_name(std::uint32_t id) {
    return std::format("/dronecon-{}-{}", getpid(), id);
}

void ImageSender::remove_shared_memory() {
    for (const std::uint32_t id : {1u, 2u}) SharedMemory::remove(shared_memory_name(id));
}
