#include "environment/wind_field.hpp"

#include <cmath>
#include <stdexcept>

namespace environment {

WindField::WindField(const double turbulence_sigma_m_s, const double correlation_time_s,
                     const std::uint32_t seed)
    : sigma_(turbulence_sigma_m_s), correlation_time_(correlation_time_s), rng_(seed) {
    if (!std::isfinite(sigma_) || sigma_ < 0.0) {
        throw std::invalid_argument("turbulence sigma must be finite and non-negative");
    }
    if (!std::isfinite(correlation_time_) || correlation_time_ <= 0.0) {
        throw std::invalid_argument("correlation time must be finite and positive");
    }
}

WindVector WindField::step(const double dt_s) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 10.0) {
        throw std::invalid_argument("dt must be finite and in (0, 10] seconds");
    }
    const double decay = std::exp(-dt_s / correlation_time_);
    const double innovation = sigma_ * std::sqrt(1.0 - decay * decay);
    state_.north_m_s = decay * state_.north_m_s + innovation * normal_(rng_);
    state_.east_m_s  = decay * state_.east_m_s  + innovation * normal_(rng_);
    state_.up_m_s    = decay * state_.up_m_s    + innovation * normal_(rng_);
    return state_;
}

void WindField::reset() noexcept {
    state_ = {};
}

} // namespace environment
