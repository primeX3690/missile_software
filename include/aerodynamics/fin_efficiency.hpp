#ifndef FIN_EFFICIENCY_HPP
#define FIN_EFFICIENCY_HPP

#include <Eigen/Dense>

namespace Aerodynamics {

struct ControlDeflections {
    double delta_pitch = 0.0; // Canard/Elevon pitch deflection [rad]
    double delta_yaw = 0.0;   // Fin yaw deflection [rad]
    double delta_roll = 0.0;  // Differential roll fin deflection [rad]
};

struct FinLimiterTelemetry {
    ControlDeflections clamped_deflections{};
    Eigen::Vector3d hinge_moments_nm = Eigen::Vector3d::Zero(); // [roll, pitch, yaw] hinge moments [N*m]
    bool stall_limited = false;
    bool hinge_moment_limited = false;
};

class FinEfficiency {
public:
    FinEfficiency(double reference_area, double reference_length);
    ~FinEfficiency() = default;

    // Computes control force and moment increments with dynamic fin-stall
    // and servo hinge-moment limiting based on q = 0.5 * rho * V^2 and Mach.
    void compute_control_loads(double dynamic_pressure,
                               double mach,
                               const ControlDeflections& deflections,
                               Eigen::Vector3d& out_forces_body,
                               Eigen::Vector3d& out_moments_body);

    // Extended overload also returning clamped deflections, hinge moments, and limiter flags
    FinLimiterTelemetry compute_control_loads_detailed(double dynamic_pressure,
                                                       double mach,
                                                       double alpha_rad,
                                                       const ControlDeflections& deflections,
                                                       Eigen::Vector3d& out_forces_body,
                                                       Eigen::Vector3d& out_moments_body) const;

    // Configure servo actuator limits
    void set_limits(double max_hinge_moment_nm, double max_mechanical_deflection_rad);

    // Latest diagnostic state
    const FinLimiterTelemetry& last_telemetry() const { return last_telemetry_; }

private:
    double ref_area_;
    double ref_length_;
    double effectiveness_factor_;
    double max_hinge_moment_nm_;
    double max_mech_deflection_rad_;
    double fin_area_;
    double fin_chord_;
    FinLimiterTelemetry last_telemetry_;
};

} // namespace Aerodynamics

#endif // FIN_EFFICIENCY_HPP
