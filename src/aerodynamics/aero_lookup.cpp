#include "aerodynamics/aero_lookup.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace Aerodynamics {

namespace {
constexpr double kSideslipCySlope = -1.65; // dCY/dBeta [1/rad] for axisymmetric body
constexpr double kSideslipCnSlope = 0.45;  // Weathercock directional stability dCn/dBeta [1/rad]
constexpr double kSideslipCdFactor = 0.75; // Induced drag increment from beta^2
constexpr double kSideslipClSlope = -0.05; // Roll-sideslip coupling dCl/dBeta [1/rad]

inline AeroCoefficients apply_sideslip_increment(const AeroCoefficients& base, double beta, double mach) {
    AeroCoefficients out = base;
    const double compressibility = (mach > 1.05) ? (1.0 / std::sqrt(std::max(0.25, mach * mach - 1.0))) : 1.0;
    const double beta_clamped = std::clamp(beta, -0.52, 0.52);
    out.drag_coefficient += kSideslipCdFactor * beta_clamped * beta_clamped;
    out.side_force_coeff += kSideslipCySlope * compressibility * beta_clamped;
    out.yawing_moment_coeff += kSideslipCnSlope * (mach > 1.0 ? 1.15 : 1.0) * beta_clamped;
    out.rolling_moment_coeff += kSideslipClSlope * beta_clamped;
    return out;
}
} // namespace

size_t AeroLookup::find_interval(const std::vector<double>& grid, double value, double& t) {
    if (grid.size() <= 1) {
        t = 0.0;
        return 0;
    }
    const double clamped = std::clamp(value, grid.front(), grid.back());
    auto it = std::upper_bound(grid.begin(), grid.end(), clamped);
    if (it == grid.begin()) {
        t = 0.0;
        return 0;
    }
    if (it == grid.end()) {
        t = 1.0;
        return grid.size() - 2;
    }
    const size_t idx = static_cast<size_t>(std::distance(grid.begin(), it) - 1);
    const double denom = grid[idx + 1] - grid[idx];
    t = (denom > 1e-12) ? (clamped - grid[idx]) / denom : 0.0;
    return idx;
}

AeroCoefficients AeroLookup::lerp(const AeroCoefficients& a, const AeroCoefficients& b, double t) {
    AeroCoefficients r;
    r.drag_coefficient      = a.drag_coefficient      + t * (b.drag_coefficient      - a.drag_coefficient);
    r.lift_coefficient      = a.lift_coefficient      + t * (b.lift_coefficient      - a.lift_coefficient);
    r.pitching_moment_coeff = a.pitching_moment_coeff + t * (b.pitching_moment_coeff - a.pitching_moment_coeff);
    r.side_force_coeff      = a.side_force_coeff      + t * (b.side_force_coeff      - a.side_force_coeff);
    r.yawing_moment_coeff   = a.yawing_moment_coeff   + t * (b.yawing_moment_coeff   - a.yawing_moment_coeff);
    r.rolling_moment_coeff  = a.rolling_moment_coeff  + t * (b.rolling_moment_coeff  - a.rolling_moment_coeff);
    return r;
}

void AeroLookup::build_default_table() {
    mach_grid_ = {0.0, 0.5, 0.8, 1.0, 1.2, 1.5, 2.0, 3.0, 4.0};
    alpha_grid_ = {-0.35, -0.20, -0.10, 0.0, 0.10, 0.20, 0.35, 0.52};
    beta_grid_ = {-0.35, -0.20, -0.10, 0.0, 0.10, 0.20, 0.35};

    const size_t nm = mach_grid_.size();
    const size_t na = alpha_grid_.size();
    const size_t nb = beta_grid_.size();
    table_.assign(nm * na * nb, AeroCoefficients{});

    for (size_t i = 0; i < nm; ++i) {
        const double m = mach_grid_[i];
        const double lift_scale = 2.0 / std::sqrt(std::max(0.25, std::abs(m * m - 1.0)));
        for (size_t j = 0; j < na; ++j) {
            const double alpha = alpha_grid_[j];
            AeroCoefficients base;
            base.drag_coefficient = 0.15 + 0.05 * m + 0.80 * alpha * alpha;
            base.lift_coefficient = lift_scale * alpha;
            base.pitching_moment_coeff = -0.40 * alpha * (m > 1.0 ? 1.2 : 1.0);
            base.side_force_coeff = 0.0;
            for (size_t k = 0; k < nb; ++k) {
                const size_t idx = (i * na + j) * nb + k;
                table_[idx] = apply_sideslip_increment(base, beta_grid_[k], m);
            }
        }
    }
    loaded_from_file_ = false;
}

bool AeroLookup::load_table(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        build_default_table();
        return false;
    }

    struct RawRow {
        double mach;
        double alpha;
        double beta;
        AeroCoefficients coeff;
    };

    std::vector<RawRow> rows;
    std::set<double> mach_set;
    std::set<double> alpha_set;
    std::set<double> beta_set;
    bool has_explicit_beta = false;

    std::string line;
    while (std::getline(file, line)) {
        // Trim leading whitespace
        const auto start = line.find_first_not_of(" \t\r\n");
        if (start == std::string::npos || line[start] == '#') {
            continue;
        }
        std::istringstream iss(line.substr(start));
        std::vector<double> vals;
        double v = 0.0;
        while (iss >> v) {
            vals.push_back(v);
        }

        if (vals.size() == 6) {
            // Legacy 2D CFD table: Mach | Alpha | CD | CL | Cm | CY
            RawRow row;
            row.mach = vals[0];
            row.alpha = vals[1];
            row.beta = 0.0;
            row.coeff.drag_coefficient = vals[2];
            row.coeff.lift_coefficient = vals[3];
            row.coeff.pitching_moment_coeff = vals[4];
            row.coeff.side_force_coeff = vals[5];
            rows.push_back(row);
            mach_set.insert(row.mach);
            alpha_set.insert(row.alpha);
            beta_set.insert(0.0);
        } else if (vals.size() >= 7) {
            // Full 3D CFD table: Mach | Alpha | Beta | CD | CL | Cm | CY
            has_explicit_beta = true;
            RawRow row;
            row.mach = vals[0];
            row.alpha = vals[1];
            row.beta = vals[2];
            row.coeff.drag_coefficient = vals[3];
            row.coeff.lift_coefficient = vals[4];
            row.coeff.pitching_moment_coeff = vals[5];
            row.coeff.side_force_coeff = vals[6];
            rows.push_back(row);
            mach_set.insert(row.mach);
            alpha_set.insert(row.alpha);
            beta_set.insert(row.beta);
        }
    }

    if (rows.empty() || mach_set.empty() || alpha_set.empty()) {
        build_default_table();
        return false;
    }

    mach_grid_.assign(mach_set.begin(), mach_set.end());
    alpha_grid_.assign(alpha_set.begin(), alpha_set.end());

    if (has_explicit_beta && beta_set.size() > 1) {
        beta_grid_.assign(beta_set.begin(), beta_set.end());
    } else {
        // Synthesize symmetric sideslip grid from the 2D CFD base slices
        beta_grid_ = {-0.35, -0.20, -0.10, 0.0, 0.10, 0.20, 0.35};
    }

    const size_t nm = mach_grid_.size();
    const size_t na = alpha_grid_.size();
    const size_t nb = beta_grid_.size();
    table_.assign(nm * na * nb, AeroCoefficients{});

    // Helper maps for fast index lookup
    std::map<double, size_t> m_map, a_map, b_map;
    for (size_t i = 0; i < nm; ++i) m_map[mach_grid_[i]] = i;
    for (size_t j = 0; j < na; ++j) a_map[alpha_grid_[j]] = j;
    for (size_t k = 0; k < nb; ++k) b_map[beta_grid_[k]] = k;

    for (const auto& row : rows) {
        const size_t i = m_map[row.mach];
        const size_t j = a_map[row.alpha];
        if (has_explicit_beta && beta_set.size() > 1) {
            const size_t k = b_map[row.beta];
            table_[(i * na + j) * nb + k] = row.coeff;
        } else {
            for (size_t k = 0; k < nb; ++k) {
                table_[(i * na + j) * nb + k] = apply_sideslip_increment(row.coeff, beta_grid_[k], row.mach);
            }
        }
    }

    loaded_from_file_ = true;
    return true;
}

AeroCoefficients AeroLookup::get_coefficients_trilinear(double mach, double alpha, double beta) const {
    if (table_.empty() || mach_grid_.empty() || alpha_grid_.empty() || beta_grid_.empty()) {
        return AeroCoefficients{};
    }

    double tm = 0.0, ta = 0.0, tb = 0.0;
    const size_t i0 = find_interval(mach_grid_, mach, tm);
    const size_t j0 = find_interval(alpha_grid_, alpha, ta);
    const size_t k0 = find_interval(beta_grid_, beta, tb);

    const size_t i1 = std::min(i0 + 1, mach_grid_.size() - 1);
    const size_t j1 = std::min(j0 + 1, alpha_grid_.size() - 1);
    const size_t k1 = std::min(k0 + 1, beta_grid_.size() - 1);

    const size_t na = alpha_grid_.size();
    const size_t nb = beta_grid_.size();

    auto at = [&](size_t i, size_t j, size_t k) -> const AeroCoefficients& {
        return table_[(i * na + j) * nb + k];
    };

    // Interpolate along beta axis (4 edges)
    const AeroCoefficients c00 = lerp(at(i0, j0, k0), at(i0, j0, k1), tb);
    const AeroCoefficients c01 = lerp(at(i0, j1, k0), at(i0, j1, k1), tb);
    const AeroCoefficients c10 = lerp(at(i1, j0, k0), at(i1, j0, k1), tb);
    const AeroCoefficients c11 = lerp(at(i1, j1, k0), at(i1, j1, k1), tb);

    // Interpolate along alpha axis (2 edges)
    const AeroCoefficients c0 = lerp(c00, c01, ta);
    const AeroCoefficients c1 = lerp(c10, c11, ta);

    // Interpolate along mach axis (final trilinear value)
    return lerp(c0, c1, tm);
}

AeroCoefficients AeroLookup::get_coefficients(double mach, double alpha) const {
    return get_coefficients_trilinear(mach, alpha, 0.0);
}

} // namespace Aerodynamics
