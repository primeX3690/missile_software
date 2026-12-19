#ifndef FLIGHT_BLACKBOX_HPP
#define FLIGHT_BLACKBOX_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

namespace Telemetry {

#pragma pack(push, 1)
struct BlackboxFrame {
    double timestamp_s;            // 8B
    double pos_x, pos_y, pos_z;    // 24B
    double vel_x, vel_y, vel_z;    // 24B
    double qw, qx, qy, qz;         // 32B
    double p, q, r;                // 24B
    double mach;                   // 8B
    double aoa_rad;                // 8B
    double beta_rad;               // 8B
    double hinge_roll_nm;          // 8B
    double hinge_pitch_nm;         // 8B
    double hinge_yaw_nm;           // 8B
    double ekf_innovation;         // 8B
    double apn_ax, apn_ay, apn_az; // 24B
    uint8_t gnss_lost;             // 1B
    uint8_t interlock_state;       // 1B
    uint8_t fts_reason;            // 1B
    uint8_t reserved;              // 1B
};
#pragma pack(pop)

static_assert(sizeof(BlackboxFrame) == 196, "BlackboxFrame must be tightly packed at 196 bytes");

// Lock-free Single-Producer Single-Consumer (SPSC) ring buffer writing packed
// binary telemetry frames asynchronously to disk (zero heap allocation on push()).
class FlightBlackbox {
public:
    static constexpr size_t kCapacity = 65536; // Must be power of 2
    static constexpr size_t kMask = kCapacity - 1;

    explicit FlightBlackbox(const std::string& output_path = "flight_log.bin");
    ~FlightBlackbox();

    FlightBlackbox(const FlightBlackbox&) = delete;
    FlightBlackbox& operator=(const FlightBlackbox&) = delete;

    void start();
    void stop();

    // Non-blocking, lock-free producer push called from 5kHz real-time loop
    bool push(const BlackboxFrame& frame) noexcept;

    uint64_t frames_written() const noexcept { return frames_written_.load(std::memory_order_relaxed); }
    uint64_t frames_dropped() const noexcept { return frames_dropped_.load(std::memory_order_relaxed); }

private:
    void writer_loop();
    void drain_to_stream(std::FILE* fp);

    std::string output_path_;
    std::unique_ptr<BlackboxFrame[]> buffer_;
    alignas(64) std::atomic<size_t> head_{0}; // Producer write index
    alignas(64) std::atomic<size_t> tail_{0}; // Consumer read index
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> frames_written_{0};
    std::atomic<uint64_t> frames_dropped_{0};
    std::thread writer_thread_;
};

} // namespace Telemetry

#endif // FLIGHT_BLACKBOX_HPP
