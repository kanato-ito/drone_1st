#include "stats.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <format>
#include <numeric>

double now_ms() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double, std::milli>(now).count();
}

double cpu_seconds() {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    const auto seconds = [](const timeval& t) { return static_cast<double>(t.tv_sec) + t.tv_usec / 1e6; };
    return seconds(usage.ru_utime) + seconds(usage.ru_stime);
}

std::string Samples::summary() const {
    if (values_.empty()) return "-";
    std::vector<double> sorted = values_;
    std::sort(sorted.begin(), sorted.end());
    const double count = static_cast<double>(sorted.size());
    const double mean = std::accumulate(sorted.begin(), sorted.end(), 0.0) / count;
    const double p95 = sorted[static_cast<std::size_t>(count * 0.95)];
    return std::format("mean {:6.2f}  p95 {:6.2f}  max {:6.2f} ms", mean, p95, sorted.back());
}

void Stats::add_error(const std::string& reason) {
    ++errors;
    last_error = reason;
}

double Stats::actual_fps() const {
    const double elapsed = elapsed_seconds();
    return elapsed > 0 ? frames / elapsed : 0;
}

std::string Stats::report(int target_fps) const {
    const double elapsed = elapsed_seconds();
    std::string text;
    text += std::format("condition: shm, target {} fps, {:.1f} s\n", target_fps, elapsed);
    text += std::format("actual   : {:.1f} fps ({} frames, {} skipped, {} errors) {}\n", actual_fps(), frames,
                        skipped, errors, last_error);
    text += "render   : " + render.summary() + "\n";
    text += "write    : " + write.summary() + "\n";
    text += "reply    : " + reply.summary() + "\n";
    text += "interval : " + interval.summary() + "\n";
    text += std::format("app CPU  : {:.0f}% of one core\n", (cpu_seconds() - cpu_at_start) / elapsed * 100);
    return text;
}
