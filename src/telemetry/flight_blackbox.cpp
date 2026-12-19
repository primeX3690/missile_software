#include "telemetry/flight_blackbox.hpp"
#include <chrono>
#include <cstdio>

namespace Telemetry {

FlightBlackbox::FlightBlackbox(const std::string& output_path)
    : output_path_(output_path), buffer_(std::make_unique<BlackboxFrame[]>(kCapacity)) {}

FlightBlackbox::~FlightBlackbox() {
    stop();
}

void FlightBlackbox::start() {
    if (running_.exchange(true, std::memory_order_acq_rel)) {
        return;
    }
    writer_thread_ = std::thread(&FlightBlackbox::writer_loop, this);
}

void FlightBlackbox::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    if (writer_thread_.joinable()) {
        writer_thread_.join();
    }
}

bool FlightBlackbox::push(const BlackboxFrame& frame) noexcept {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t next = (head + 1) & kMask;
    const size_t tail = tail_.load(std::memory_order_acquire);
    if (next == tail) {
        frames_dropped_.fetch_add(1, std::memory_order_relaxed);
        return false; // Ring buffer full (lock-free drop)
    }
    buffer_[head] = frame;
    head_.store(next, std::memory_order_release);
    return true;
}

void FlightBlackbox::drain_to_stream(std::FILE* fp) {
    if (!fp) {
        return;
    }
    size_t tail = tail_.load(std::memory_order_relaxed);
    const size_t head = head_.load(std::memory_order_acquire);

    while (tail != head) {
        const size_t chunk = (head > tail) ? (head - tail) : (kCapacity - tail);
        const size_t written = std::fwrite(&buffer_[tail], sizeof(BlackboxFrame), chunk, fp);
        frames_written_.fetch_add(written, std::memory_order_relaxed);
        tail = (tail + chunk) & kMask;
        tail_.store(tail, std::memory_order_release);
    }
}

void FlightBlackbox::writer_loop() {
    std::FILE* fp = std::fopen(output_path_.c_str(), "wb");
    if (!fp) {
        running_.store(false, std::memory_order_release);
        return;
    }

    while (running_.load(std::memory_order_acquire)) {
        drain_to_stream(fp);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // Final drain on shutdown
    drain_to_stream(fp);
    std::fflush(fp);
    std::fclose(fp);
}

} // namespace Telemetry
