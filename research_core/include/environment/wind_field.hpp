#pragma once

#include <cstdint>
#include <random>

namespace environment {

struct WindVector {
    double north_m_s{};
    double east_m_s{};
    double up_m_s{};
};

// Deterministic, bounded first-order Gauss-Markov wind disturbance generator.
// This is a research/test environment model, not a flight-control component.
class WindField final {
public:
    explicit WindField(double turbulence_sigma_m_s, double correlation_time_s = 2.0,
                       std::uint32_t seed = 1337U);
    [[nodiscard]] WindVector step(double dt_s);
    void reset() noexcept;

private:
    double sigma_;
    double correlation_time_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    WindVector state_{};
};

} // namespace environment
