#include "safety/fts_geofence.hpp"
#include <cmath>

namespace Safety {

FtsGeofence::FtsGeofence(const GeofenceConfig& config)
    : config_(config), terminated_(false), reason_(TerminationReason::None) {}

void FtsGeofence::trigger_external_fault() {
    if (!terminated_) {
        terminated_ = true;
        reason_ = TerminationReason::ExternalFault;
    }
}

TerminationAction FtsGeofence::evaluate(const Eigen::Vector3d& position,
                                        const Eigen::Vector3d& body_rates,
                                        bool control_divergence_flag) {
    TerminationAction action;

    if (!terminated_) {
        const Eigen::Vector3d rel = position - config_.origin;
        const double horiz_radius = std::hypot(rel.x(), rel.y());
        const double crossrange = std::abs(rel.y());
        const double altitude = position.z();
        const double rate_norm = body_rates.norm();

        if (!position.allFinite() || !body_rates.allFinite() || control_divergence_flag ||
            rate_norm > config_.max_body_rate_rad_s) {
            terminated_ = true;
            reason_ = TerminationReason::ControlDivergence;
        } else if (horiz_radius > config_.max_downrange_radius_m) {
            terminated_ = true;
            reason_ = TerminationReason::DownrangeRadiusExceeded;
        } else if (crossrange > config_.max_crossrange_m) {
            terminated_ = true;
            reason_ = TerminationReason::CrossrangeExceeded;
        } else if (altitude > config_.max_altitude_m) {
            terminated_ = true;
            reason_ = TerminationReason::AltitudeCeilingExceeded;
        } else if (altitude < config_.min_altitude_m) {
            terminated_ = true;
            reason_ = TerminationReason::AltitudeFloorBreached;
        }
    }

    action.triggered = terminated_;
    action.reason = reason_;
    if (terminated_) {
        // Safe recovery termination state: zero thrust + max-drag aero-braking deflection
        action.thrust_command_n = 0.0;
        action.aero_brake_pitch_rad = 0.35;
        action.aero_brake_yaw_rad = 0.35;
        action.aero_brake_roll_rad = 0.0;
    }
    return action;
}

const char* FtsGeofence::reason_to_string(TerminationReason r) {
    switch (r) {
        case TerminationReason::None: return "NONE";
        case TerminationReason::DownrangeRadiusExceeded: return "DOWNRANGE_RADIUS_EXCEEDED";
        case TerminationReason::CrossrangeExceeded: return "CROSSRANGE_EXCEEDED";
        case TerminationReason::AltitudeCeilingExceeded: return "ALTITUDE_CEILING_EXCEEDED";
        case TerminationReason::AltitudeFloorBreached: return "ALTITUDE_FLOOR_BREACHED";
        case TerminationReason::ControlDivergence: return "CONTROL_DIVERGENCE";
        case TerminationReason::ExternalFault: return "EXTERNAL_FAULT";
    }
    return "UNKNOWN";
}

} // namespace Safety
