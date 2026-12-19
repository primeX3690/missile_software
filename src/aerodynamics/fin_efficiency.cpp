#include "aerodynamics/fin_efficiency.hpp"
#include <algorithm>
#include <cmath>

namespace Aerodynamics {

namespace {
// Dynamic stall angle envelope as a function of Mach number [rad]
double fin_stall_angle_rad(double mach) {
    if (mach < 0.8) {
        return 0.34906585; // ~20.0 deg subsonic stall margin
    } else if (mach < 1.2) {
        // Transonic shock-induced separation narrows stall envelope (~20 deg -> ~14 deg)
        const double t = (mach - 0.8) / 0.4;
        return 0.34906585 - t * 0.10471976;
    } else {
        // Supersonic oblique-shock envelope tapers with Mach down to ~10 deg
        return std::max(0.17453293, 0.24434610 - 0.025 * (mach - 1.2));
    }
}

// Hinge moment coefficient derivative Ch_delta (increases slightly in supersonic flow)
double hinge_moment_slope(double mach) {
    if (mach < 0.8) {
        return 0.28;
    } else if (mach < 1.2) {
        return 0.42; // Transonic center-of-pressure shift increases hinge load
    } else {
        return 0.36 / std::sqrt(std::max(0.5, mach * mach - 1.0));
    }
}
} // namespace

FinEfficiency::FinEfficiency(double reference_area, double reference_length)
    : ref_area_(std::max(1e-6, reference_area)),
      ref_length_(std::max(1e-6, reference_length)),
      effectiveness_factor_(2.5),
      max_hinge_moment_nm_(180.0),         // Typical high-torque electromechanical servo limit [N*m]
      max_mech_deflection_rad_(0.35),      // ~20 deg hard mechanical stop
      fin_area_(0.25 * ref_area_),         // Individual control surface area estimate [m^2]
      fin_chord_(0.12 * ref_length_) {}    // Mean aerodynamic chord of control surface [m]

void FinEfficiency::set_limits(double max_hinge_moment_nm, double max_mechanical_deflection_rad) {
    max_hinge_moment_nm_ = std::max(1.0, max_hinge_moment_nm);
    max_mech_deflection_rad_ = std::clamp(max_mechanical_deflection_rad, 0.05, 0.785);
}

FinLimiterTelemetry FinEfficiency::compute_control_loads_detailed(
    double dynamic_pressure,
    double mach,
    double alpha_rad,
    const ControlDeflections& deflections,
    Eigen::Vector3d& out_forces_body,
    Eigen::Vector3d& out_moments_body) const {
    FinLimiterTelemetry tel;
    const double q_dyn = std::max(0.0, dynamic_pressure);
    const double safe_mach = std::max(0.0, mach);

    // 1. Dynamic Fin-Stall Guard: limit |alpha + delta| <= stall_angle(M)
    const double stall_limit = std::min(max_mech_deflection_rad_, fin_stall_angle_rad(safe_mach));
    const double stall_margin_pitch = std::max(0.05, stall_limit - 0.35 * std::abs(alpha_rad));

    // 2. Servo Hinge-Moment Limiter: H = q * S_fin * c_fin * Ch_delta * |delta| <= H_max
    const double ch_delta = std::max(0.05, hinge_moment_slope(safe_mach));
    const double hinge_gain = q_dyn * fin_area_ * fin_chord_ * ch_delta;
    const double hinge_deflection_limit =
        (hinge_gain > 1e-6) ? (max_hinge_moment_nm_ / hinge_gain) : max_mech_deflection_rad_;

    const double effective_limit_pitch = std::min({max_mech_deflection_rad_, stall_margin_pitch, hinge_deflection_limit});
    const double effective_limit_yaw   = std::min({max_mech_deflection_rad_, stall_limit, hinge_deflection_limit});
    const double effective_limit_roll  = std::min({max_mech_deflection_rad_, stall_limit, hinge_deflection_limit});

    const double dp = std::clamp(deflections.delta_pitch, -effective_limit_pitch, effective_limit_pitch);
    const double dy = std::clamp(deflections.delta_yaw,   -effective_limit_yaw,   effective_limit_yaw);
    const double dr = std::clamp(deflections.delta_roll,  -effective_limit_roll,  effective_limit_roll);

    tel.clamped_deflections = {dp, dy, dr};
    tel.hinge_moment_limited =
        (hinge_deflection_limit < max_mech_deflection_rad_) &&
        (std::abs(deflections.delta_pitch) > hinge_deflection_limit ||
         std::abs(deflections.delta_yaw)   > hinge_deflection_limit ||
         std::abs(deflections.delta_roll)  > hinge_deflection_limit);
    tel.stall_limited =
        (std::abs(deflections.delta_pitch) > stall_margin_pitch ||
         std::abs(deflections.delta_yaw)   > stall_limit ||
         std::abs(deflections.delta_roll)  > stall_limit);

    tel.hinge_moments_nm << hinge_gain * dr, hinge_gain * dp, hinge_gain * dy;

    // 3. Control effectiveness with smooth Prandtl-Glauert / Ackeret compressibility factor
    double mach_factor = 1.0;
    if (safe_mach < 0.85) {
        mach_factor = 1.0 / std::sqrt(std::max(0.25, 1.0 - safe_mach * safe_mach));
    } else if (safe_mach <= 1.25) {
        // Transonic peak damped cleanly to avoid division-by-zero singularity at Mach 1.0
        mach_factor = 1.45;
    } else {
        mach_factor = 1.0 / std::sqrt(std::max(0.5625, safe_mach * safe_mach - 1.0));
    }

    const double effective_gain = effectiveness_factor_ * mach_factor * q_dyn * ref_area_;

    // Control forces in body frame
    const double normal_force_z = effective_gain * dp;
    const double side_force_y = effective_gain * dy;
    out_forces_body << 0.0, side_force_y, normal_force_z;

    // Control moments in body frame [roll, pitch, yaw]
    const double pitching_moment = normal_force_z * ref_length_ * 0.5;
    const double yawing_moment = -side_force_y * ref_length_ * 0.5;
    const double rolling_moment = effective_gain * ref_length_ * 0.2 * dr;
    out_moments_body << rolling_moment, pitching_moment, yawing_moment;

    return tel;
}

void FinEfficiency::compute_control_loads(double dynamic_pressure,
                                          double mach,
                                          const ControlDeflections& deflections,
                                          Eigen::Vector3d& out_forces_body,
                                          Eigen::Vector3d& out_moments_body) {
    last_telemetry_ = compute_control_loads_detailed(
        dynamic_pressure, mach, 0.0, deflections, out_forces_body, out_moments_body);
}

} // namespace Aerodynamics
