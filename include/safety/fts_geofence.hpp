#ifndef FTS_GEOFENCE_HPP
#define FTS_GEOFENCE_HPP

#include <Eigen/Dense>
#include <cstdint>

namespace Safety {

enum class TerminationReason : uint8_t {
    None = 0,
    DownrangeRadiusExceeded = 1,
    CrossrangeExceeded = 2,
    AltitudeCeilingExceeded = 3,
    AltitudeFloorBreached = 4,
    ControlDivergence = 5,
    ExternalFault = 6
};

struct GeofenceConfig {
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    double max_downrange_radius_m = 15000.0; // Cylindrical radius limit [m]
    double max_crossrange_m = 5000.0;        // Crossrange corridor half-width [m]
    double max_altitude_m = 12000.0;         // Ceiling altitude [m]
    double min_altitude_m = 0.0;             // Floor altitude [m]
    double max_body_rate_rad_s = 12.0;       // Control divergence rate limit [rad/s]
};

struct TerminationAction {
    bool triggered = false;
    TerminationReason reason = TerminationReason::None;
    double thrust_command_n = 0.0;
    double aero_brake_pitch_rad = 0.35; // Max-drag symmetric aero-brake deflection
    double aero_brake_yaw_rad = 0.0;
    double aero_brake_roll_rad = 0.0;
};

class FtsGeofence {
public:
    explicit FtsGeofence(const GeofenceConfig& config = GeofenceConfig{});
    ~FtsGeofence() = default;

    // Evaluate vehicle position and body rates against cylindrical range boundary.
    // Once triggered, termination stays latched permanently.
    TerminationAction evaluate(const Eigen::Vector3d& position,
                               const Eigen::Vector3d& body_rates,
                               bool control_divergence_flag = false);

    // Manually latch Flight Termination (e.g., critical IMU/EKF fault).
    void trigger_external_fault();

    bool is_terminated() const { return terminated_; }
    TerminationReason reason() const { return reason_; }
    const GeofenceConfig& config() const { return config_; }

    static const char* reason_to_string(TerminationReason r);

private:
    GeofenceConfig config_;
    bool terminated_ = false;
    TerminationReason reason_ = TerminationReason::None;
};

} // namespace Safety

#endif // FTS_GEOFENCE_HPP
