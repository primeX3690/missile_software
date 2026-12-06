#pragma once

namespace environment {

struct AtmosphericState {
    double geopotential_altitude_m{};
    double temperature_k{};
    double pressure_pa{};
    double density_kg_m3{};
    double speed_of_sound_m_s{};
};

// Simplified ISA troposphere/lower-stratosphere model (0-20 km).
// Inputs outside the documented range are rejected rather than silently clamped.
class StandardAtmosphere final {
public:
    static constexpr double minimum_altitude_m = 0.0;
    static constexpr double maximum_altitude_m = 20000.0;
    [[nodiscard]] AtmosphericState at_altitude(double altitude_m) const;
};

} // namespace environment
