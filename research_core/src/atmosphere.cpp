#include "environment/atmosphere.hpp"

#include <cmath>
#include <stdexcept>

namespace environment {
namespace {
constexpr double t0 = 288.15;
constexpr double p0 = 101325.0;
constexpr double g0 = 9.80665;
constexpr double gas_constant = 287.05287;
constexpr double gamma_air = 1.4;
constexpr double lapse = -0.0065;
constexpr double tropopause_m = 11000.0;
constexpr double t11 = 216.65;
constexpr double p11 = 22632.0400950078;
}

AtmosphericState StandardAtmosphere::at_altitude(const double altitude_m) const {
    if (!std::isfinite(altitude_m) || altitude_m < minimum_altitude_m || altitude_m > maximum_altitude_m) {
        throw std::out_of_range("altitude must be finite and within 0..20000 metres");
    }

    AtmosphericState result{};
    result.geopotential_altitude_m = altitude_m;
    if (altitude_m <= tropopause_m) {
        result.temperature_k = t0 + lapse * altitude_m;
        result.pressure_pa = p0 * std::pow(result.temperature_k / t0,
            -g0 / (lapse * gas_constant));
    } else {
        result.temperature_k = t11;
        result.pressure_pa = p11 * std::exp(-g0 * (altitude_m - tropopause_m) /
            (gas_constant * t11));
    }
    result.density_kg_m3 = result.pressure_pa / (gas_constant * result.temperature_k);
    result.speed_of_sound_m_s = std::sqrt(gamma_air * gas_constant * result.temperature_k);
    return result;
}

} // namespace environment
