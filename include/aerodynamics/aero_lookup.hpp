#ifndef AERO_LOOKUP_HPP
#define AERO_LOOKUP_HPP

#include <string>
#include <vector>

namespace Aerodynamics {

struct AeroCoefficients {
    double drag_coefficient = 0.0;      // CD
    double lift_coefficient = 0.0;      // CL
    double pitching_moment_coeff = 0.0; // Cm
    double side_force_coeff = 0.0;      // CY
    double yawing_moment_coeff = 0.0;   // Cn
    double rolling_moment_coeff = 0.0;  // Cl
};

class AeroLookup {
public:
    AeroLookup() = default;
    ~AeroLookup() = default;

    // Load aerodynamic CFD matrix table (supports 6-column [Mach Alpha CD CL Cm CY]
    // and 7-column [Mach Alpha Beta CD CL Cm CY] formats).
    bool load_table(const std::string& filepath);

    // 2D bilinear interpolation (backward-compatible wrapper, assumes beta = 0 rad)
    AeroCoefficients get_coefficients(double mach, double alpha) const;

    // 3D trilinear interpolation over Mach, Angle of Attack (alpha [rad]),
    // and Sideslip Angle (beta [rad]).
    AeroCoefficients get_coefficients_trilinear(double mach, double alpha, double beta) const;

    // Grid introspection
    size_t mach_count() const { return mach_grid_.size(); }
    size_t alpha_count() const { return alpha_grid_.size(); }
    size_t beta_count() const { return beta_grid_.size(); }
    bool loaded_from_file() const { return loaded_from_file_; }

private:
    static size_t find_interval(const std::vector<double>& grid, double value, double& t);
    static AeroCoefficients lerp(const AeroCoefficients& a, const AeroCoefficients& b, double t);
    void build_default_table();

    std::vector<double> mach_grid_;
    std::vector<double> alpha_grid_;
    std::vector<double> beta_grid_;
    // Flattened 3D array indexed as [m * (N_alpha * N_beta) + a * N_beta + b]
    std::vector<AeroCoefficients> table_;
    bool loaded_from_file_ = false;
};

} // namespace Aerodynamics

#endif // AERO_LOOKUP_HPP
