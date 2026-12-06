#include "environment/atmosphere.hpp"
#include "environment/wind_field.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}
}

int main() {
    environment::StandardAtmosphere atmosphere;
    const auto sea = atmosphere.at_altitude(0.0);
    require(std::abs(sea.temperature_k - 288.15) < 1e-9, "sea-level temperature");
    require(std::abs(sea.pressure_pa - 101325.0) < 1e-6, "sea-level pressure");
    require(std::abs(sea.density_kg_m3 - 1.225) < 0.002, "sea-level density");
    const auto tropopause = atmosphere.at_altitude(11000.0);
    require(std::abs(tropopause.temperature_k - 216.65) < 1e-6, "tropopause temperature");
    bool rejected = false;
    try { (void)atmosphere.at_altitude(-1.0); } catch (const std::out_of_range&) { rejected = true; }
    require(rejected, "negative altitude rejected");

    environment::WindField wind_a(2.0, 2.0, 42U);
    environment::WindField wind_b(2.0, 2.0, 42U);
    for (int i = 0; i < 100; ++i) {
        const auto a = wind_a.step(0.02);
        const auto b = wind_b.step(0.02);
        require(a.north_m_s == b.north_m_s && a.east_m_s == b.east_m_s && a.up_m_s == b.up_m_s,
                "seeded wind sequence reproducible");
    }
    rejected = false;
    try { (void)wind_a.step(0.0); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "non-positive timestep rejected");
    wind_a.reset();
    const auto reset = wind_a.step(0.01);
    require(std::isfinite(reset.north_m_s) && std::isfinite(reset.east_m_s) && std::isfinite(reset.up_m_s),
            "wind output finite after reset");
    std::cout << "All environmental research tests passed.\n";
    return EXIT_SUCCESS;
}
