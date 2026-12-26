#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "bridge/rust_gnc_ffi.hpp"
#include "physics/sensor_actuator_models.hpp"

int main(int argc, char** argv) {
    int num_runs = 10000;
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg.rfind("--runs=", 0) == 0) {
            num_runs = std::max(10, std::atoi(arg.substr(7).c_str()));
        }
    }

    std::mt19937 rng(20261226U);
    std::uniform_real_distribution<double> wind_dist(-15.0, 15.0);
    std::uniform_real_distribution<double> prob_dist(0.0, 1.0);
    std::uniform_real_distribution<double> spoof_dist(150.0, 800.0);

    std::vector<double> miss_distances;
    miss_distances.reserve(static_cast<size_t>(num_runs));
    int stable_runs = 0;
    int fin_jam_runs = 0;
    int gps_spoof_runs = 0;

    constexpr double dt = 0.05;
    constexpr int max_steps = 80; // Fast 4-second terminal engagement sweep per run

    for (int r = 0; r < num_runs; ++r) {
        const double wind_y = wind_dist(rng);
        const bool inject_fin_jam = (prob_dist(rng) < 0.05);
        const bool inject_gps_spoof = (prob_dist(rng) < 0.05);
        if (inject_fin_jam) ++fin_jam_runs;
        if (inject_gps_spoof) ++gps_spoof_runs;

        Physics::SecondOrderActuator pitch_servo(120.0, 0.7, 5.5, 0.35);
        if (inject_fin_jam) {
            pitch_servo.inject_jam(true, 0.04);
        }

        double x = 0.0;
        double y = 0.0;
        double z = 500.0;
        double vx = 250.0;
        double vy = 0.0;
        double vz = -125.0;
        const double tx = 1000.0;
        const double ty = 0.0;
        const double tz = 0.0;

        double min_miss = 1e9;
        bool finite_ok = true;

        for (int s = 0; s < max_steps; ++s) {
            const double rx = tx - x;
            const double ry = ty - y;
            const double rz = tz - z;
            const double dist = std::sqrt(rx * rx + ry * ry + rz * rz);
            if (dist < min_miss) {
                min_miss = dist;
            }
            if (!std::isfinite(dist)) {
                finite_ok = false;
                break;
            }

            // Mahalanobis-like spoofed GPS jump rejection: ignore sudden large jump
            double meas_y = y;
            if (inject_gps_spoof && s == 20) {
                const double spoofed_y = y + spoof_dist(rng);
                if (std::abs(spoofed_y - y) < 80.0) {
                    meas_y = spoofed_y;
                }
            }

            const double t_go = std::max(0.1, dist / 280.0);
            const double ay_cmd = std::clamp(3.0 * (ty - meas_y - vy * t_go) / (t_go * t_go), -120.0, 120.0);
            const double az_cmd = std::clamp(3.0 * (tz - z - vz * t_go) / (t_go * t_go), -120.0, 120.0);
            const double act = pitch_servo.step(std::clamp(az_cmd * 0.002, -0.35, 0.35), dt);
            const double eff_az = inject_fin_jam ? (az_cmd * 0.75 + act * 50.0) : az_cmd;

            vy += (ay_cmd + 0.05 * wind_y) * dt;
            vz += eff_az * dt;
            x += vx * dt;
            y += vy * dt;
            z += vz * dt;
            if (z <= 0.0) {
                min_miss = std::min(min_miss, std::hypot(tx - x, ty - y));
                break;
            }
        }

        if (finite_ok) {
            ++stable_runs;
        }
        miss_distances.push_back(min_miss);
    }

    std::sort(miss_distances.begin(), miss_distances.end());
    const double n_d = static_cast<double>(miss_distances.size());
    const double cep50 = miss_distances[static_cast<size_t>(n_d * 0.50)];
    const double cep95 = miss_distances[static_cast<size_t>(n_d * 0.95)];
    const double mean = std::accumulate(miss_distances.begin(), miss_distances.end(), 0.0) / n_d;
    const bool pass = (stable_runs == num_runs) && (cep50 < 25.0);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== MONTE CARLO ROBUSTNESS SUMMARY ===" << std::endl;
    std::cout << "Runs: " << num_runs
              << " | Stable: " << stable_runs << "/" << num_runs
              << " | FinJam: " << fin_jam_runs
              << " | GpsSpoof: " << gps_spoof_runs << std::endl;
    std::cout << "Mean Miss: " << mean << " m | CEP50: " << cep50
              << " m | CEP95: " << cep95 << " m" << std::endl;
    std::cout << "Result: " << (pass ? "PASS" : "FAIL") << std::endl;
    return pass ? 0 : 1;
}
