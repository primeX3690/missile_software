#ifndef COORDINATE_FRAMES_HPP
#define COORDINATE_FRAMES_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace Physics {

// Strict Aerospace Frame Constants:
//   - Inertial NED: +X North, +Y East, +Z Down, gravity = (0, 0, +9.80665) m/s^2
//   - Body FRD:     +X Forward (nose), +Y Right (starboard), +Z Down (belly)
//   - ENU legacy:   +X East, +Y North, +Z Up, gravity = (0, 0, -9.80665) m/s^2
constexpr double kStandardGravity = 9.80665;
inline const Eigen::Vector3d kGravityNed(0.0, 0.0, kStandardGravity);
inline const Eigen::Vector3d kGravityEnu(0.0, 0.0, -kStandardGravity);

inline bool is_finite_vec3(const Eigen::Vector3d& v) {
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

inline Eigen::Vector3d enu_to_ned(const Eigen::Vector3d& v_enu) {
    if (!is_finite_vec3(v_enu)) {
        return Eigen::Vector3d::Zero();
    }
    return Eigen::Vector3d(v_enu.y(), v_enu.x(), -v_enu.z());
}

inline Eigen::Vector3d ned_to_enu(const Eigen::Vector3d& v_ned) {
    return enu_to_ned(v_ned);
}

inline Eigen::Quaterniond normalize_quat_guarded(const Eigen::Quaterniond& q_in) {
    if (!std::isfinite(q_in.w()) || !std::isfinite(q_in.x()) ||
        !std::isfinite(q_in.y()) || !std::isfinite(q_in.z())) {
        return Eigen::Quaterniond::Identity();
    }
    const double n = q_in.norm();
    if (!std::isfinite(n) || n < 1e-12) {
        return Eigen::Quaterniond::Identity();
    }
    return Eigen::Quaterniond(q_in.w() / n, q_in.x() / n, q_in.y() / n, q_in.z() / n);
}

// Singularity-free exponential-map quaternion propagation q <- q * exp(0.5 * omega * dt)
inline Eigen::Quaterniond quat_propagate_exp(const Eigen::Quaterniond& q_in,
                                             const Eigen::Vector3d& omega_body,
                                             double dt) {
    if (!is_finite_vec3(omega_body) || !std::isfinite(dt) || dt <= 0.0) {
        return normalize_quat_guarded(q_in);
    }
    const Eigen::Vector3d dtheta = omega_body * dt;
    const double angle = dtheta.norm();
    Eigen::Quaterniond dq;
    if (angle < 1e-8) {
        dq = Eigen::Quaterniond(1.0, 0.5 * dtheta.x(), 0.5 * dtheta.y(), 0.5 * dtheta.z());
    } else {
        const double half = 0.5 * angle;
        const double s = std::sin(half) / angle;
        dq = Eigen::Quaterniond(std::cos(half), dtheta.x() * s, dtheta.y() * s, dtheta.z() * s);
    }
    return normalize_quat_guarded(normalize_quat_guarded(q_in) * dq);
}

// Safe 3x3 matrix inversion with explicit determinant & finiteness guards
inline bool safe_invert_mat3(const Eigen::Matrix3d& m, Eigen::Matrix3d& out_inv) {
    const double det = m.determinant();
    if (!std::isfinite(det) || std::abs(det) < 1e-12) {
        out_inv = Eigen::Matrix3d::Identity();
        return false;
    }
    Eigen::Matrix3d inv = m.inverse();
    if (!inv.allFinite()) {
        out_inv = Eigen::Matrix3d::Identity();
        return false;
    }
    out_inv = inv;
    return true;
}

// ZYX Euler angles (roll, pitch, yaw) [rad] with explicit +/-90 deg gimbal-lock guard
inline Eigen::Vector3d quat_to_euler_zyx_safe(const Eigen::Quaterniond& q_in) {
    constexpr double kPiOver2 = 1.57079632679489661923;
    const Eigen::Quaterniond q = normalize_quat_guarded(q_in);
    const double w = q.w();
    const double x = q.x();
    const double y = q.y();
    const double z = q.z();
    const double sinp = 2.0 * (w * y - z * x);

    if (sinp >= 0.999999) {
        return Eigen::Vector3d(0.0, kPiOver2, 2.0 * std::atan2(x, w));
    }
    if (sinp <= -0.999999) {
        return Eigen::Vector3d(0.0, -kPiOver2, -2.0 * std::atan2(x, w));
    }

    const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    const double pitch = std::asin(std::clamp(sinp, -1.0, 1.0));
    const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    return Eigen::Vector3d(roll, pitch, yaw);
}

} // namespace Physics

#endif // COORDINATE_FRAMES_HPP
