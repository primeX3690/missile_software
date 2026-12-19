#include "physics/eom_solver.hpp"
#include <algorithm>
#include <cmath>

namespace Physics {

namespace {
constexpr double kGravity = 9.80665; // [m/s^2]

inline Eigen::Matrix3d enforce_symmetric_inertia(const Eigen::Matrix3d& I) {
    // Preserve full Ixx, Iyy, Izz and Ixz cross-coupling (symmetric tensor)
    Eigen::Matrix3d sym = Eigen::Matrix3d::Zero();
    sym(0, 0) = std::max(1e-6, I(0, 0));
    sym(1, 1) = std::max(1e-6, I(1, 1));
    sym(2, 2) = std::max(1e-6, I(2, 2));
    const double ixz = 0.5 * (I(0, 2) + I(2, 0));
    const double ixy = 0.5 * (I(0, 1) + I(1, 0));
    const double iyz = 0.5 * (I(1, 2) + I(2, 1));
    sym(0, 2) = ixz;
    sym(2, 0) = ixz;
    sym(0, 1) = ixy;
    sym(1, 0) = ixy;
    sym(1, 2) = iyz;
    sym(2, 1) = iyz;
    return sym;
}

inline Eigen::Quaterniond normalize_quat_safe(const Eigen::Quaterniond& q) {
    Eigen::Quaterniond out = q;
    const double n = out.norm();
    if (n > 1e-12 && std::isfinite(n)) {
        out.coeffs() /= n;
    } else {
        out = Eigen::Quaterniond::Identity();
    }
    return out;
}
} // namespace

EomSolver::EomSolver(double mass, const Eigen::Matrix3d& inertia_tensor)
    : mass_(std::max(1e-6, mass)),
      dry_mass_(std::max(1e-6, mass)),
      propellant_mass_(0.0),
      initial_propellant_mass_(0.0),
      cg_position_(Eigen::Vector3d::Zero()),
      cg_empty_(Eigen::Vector3d::Zero()),
      cg_full_(Eigen::Vector3d::Zero()),
      empty_inertia_(enforce_symmetric_inertia(inertia_tensor)),
      full_inertia_(enforce_symmetric_inertia(inertia_tensor)),
      inertia_tensor_(enforce_symmetric_inertia(inertia_tensor)),
      inv_inertia_tensor_(inertia_tensor_.inverse()),
      propellant_configured_(false) {}

void EomSolver::update_mass_and_inertia(double new_mass, const Eigen::Matrix3d& new_inertia) {
    mass_ = std::max(1e-6, new_mass);
    inertia_tensor_ = enforce_symmetric_inertia(new_inertia);
    inv_inertia_tensor_ = inertia_tensor_.inverse();
}

void EomSolver::configure_propellant(double dry_mass,
                                     double propellant_mass,
                                     const Eigen::Vector3d& cg_empty,
                                     const Eigen::Vector3d& cg_full,
                                     const Eigen::Matrix3d& empty_inertia,
                                     const Eigen::Matrix3d& full_inertia) {
    dry_mass_ = std::max(1e-6, dry_mass);
    propellant_mass_ = std::max(0.0, propellant_mass);
    initial_propellant_mass_ = std::max(1e-9, propellant_mass_);
    cg_empty_ = cg_empty;
    cg_full_ = cg_full;
    empty_inertia_ = enforce_symmetric_inertia(empty_inertia);
    full_inertia_ = enforce_symmetric_inertia(full_inertia);
    propellant_configured_ = true;

    const double frac = (initial_propellant_mass_ > 0.0)
                            ? std::clamp(propellant_mass_ / initial_propellant_mass_, 0.0, 1.0)
                            : 0.0;
    mass_ = dry_mass_ + propellant_mass_;
    cg_position_ = cg_empty_ + frac * (cg_full_ - cg_empty_);
    inertia_tensor_ = enforce_symmetric_inertia(empty_inertia_ + frac * (full_inertia_ - empty_inertia_));
    inv_inertia_tensor_ = inertia_tensor_.inverse();
}

double EomSolver::consume_propellant(double mass_flow_rate, double dt) {
    if (!propellant_configured_ || propellant_mass_ <= 0.0 || dt <= 0.0 || mass_flow_rate <= 0.0) {
        return 0.0;
    }

    const double burned = std::min(propellant_mass_, mass_flow_rate * dt);
    propellant_mass_ -= burned;
    const double frac = std::clamp(propellant_mass_ / initial_propellant_mass_, 0.0, 1.0);

    mass_ = dry_mass_ + propellant_mass_;
    cg_position_ = cg_empty_ + frac * (cg_full_ - cg_empty_);
    inertia_tensor_ = enforce_symmetric_inertia(empty_inertia_ + frac * (full_inertia_ - empty_inertia_));
    inv_inertia_tensor_ = inertia_tensor_.inverse();
    return burned;
}

Eigen::Vector4d EomSolver::quaternion_derivative(const Eigen::Quaterniond& q_in,
                                                 const Eigen::Vector3d& omega_body) {
    // q_dot = 0.5 * Omega(omega) * q, where q = [w, x, y, z]^T
    // Omega(omega) = [  0, -p, -q, -r ]
    //                [  p,  0,  r, -q ]
    //                [  q, -r,  0,  p ]
    //                [  r,  q, -p,  0 ]
    const double qw = q_in.w();
    const double qx = q_in.x();
    const double qy = q_in.y();
    const double qz = q_in.z();
    const double p = omega_body.x();
    const double q = omega_body.y();
    const double r = omega_body.z();

    Eigen::Vector4d q_dot;
    q_dot(0) = 0.5 * (-p * qx - q * qy - r * qz);
    q_dot(1) = 0.5 * ( p * qw + r * qy - q * qz);
    q_dot(2) = 0.5 * ( q * qw - r * qx + p * qz);
    q_dot(3) = 0.5 * ( r * qw + q * qx - p * qy);
    return q_dot;
}

EomSolver::StateDerivative EomSolver::compute_derivatives(
    const StateVector& s,
    const Eigen::Vector3d& forces_body,
    const Eigen::Vector3d& moments_body) const {
    StateDerivative d;
    const Eigen::Quaterniond q_norm = normalize_quat_safe(s.orientation);

    // 1. Translational kinematics: p_dot = v (inertial)
    d.pos_dot = s.velocity;

    // 2. Translational dynamics: v_dot = (1/m) * R_b2i * F_body + g_inertial
    // ENU convention: +Z is up, gravity = [0, 0, -g]
    const Eigen::Vector3d forces_inertial = q_norm * forces_body;
    const Eigen::Vector3d gravity_inertial(0.0, 0.0, -kGravity);
    d.vel_dot = (forces_inertial / mass_) + gravity_inertial;

    // 3. Quaternion kinematics: q_dot = 0.5 * Omega(omega) * q
    d.quat_dot = quaternion_derivative(q_norm, s.body_rates);

    // 4. Rotational dynamics with full inertia tensor cross-coupling (Ixx, Iyy, Izz, Ixz):
    // I * omega_dot = M_total - omega x (I * omega)
    // Shift moment due to dynamic CG offset relative to body origin: M_cg = M + r_cg x F
    const Eigen::Vector3d shifted_moments = moments_body - cg_position_.cross(forces_body);
    const Eigen::Vector3d angular_momentum = inertia_tensor_ * s.body_rates;
    const Eigen::Vector3d gyroscopic_torque = s.body_rates.cross(angular_momentum);
    d.omega_dot = inv_inertia_tensor_ * (shifted_moments - gyroscopic_torque);

    return d;
}

StateVector EomSolver::apply_derivative(const StateVector& base,
                                        const StateDerivative& k,
                                        double scale) {
    StateVector out;
    out.position = base.position + k.pos_dot * scale;
    out.velocity = base.velocity + k.vel_dot * scale;
    out.orientation = Eigen::Quaterniond(
        base.orientation.w() + k.quat_dot(0) * scale,
        base.orientation.x() + k.quat_dot(1) * scale,
        base.orientation.y() + k.quat_dot(2) * scale,
        base.orientation.z() + k.quat_dot(3) * scale);
    out.orientation = normalize_quat_safe(out.orientation);
    out.body_rates = base.body_rates + k.omega_dot * scale;
    return out;
}

void EomSolver::step(StateVector& state,
                     const Eigen::Vector3d& forces_body,
                     const Eigen::Vector3d& moments_body,
                     double dt) {
    if (dt <= 0.0) {
        return;
    }

    state.orientation = normalize_quat_safe(state.orientation);

    // Fixed-step 4th-Order Runge-Kutta (RK4) integration
    const StateDerivative k1 = compute_derivatives(state, forces_body, moments_body);
    const StateDerivative k2 = compute_derivatives(apply_derivative(state, k1, 0.5 * dt), forces_body, moments_body);
    const StateDerivative k3 = compute_derivatives(apply_derivative(state, k2, 0.5 * dt), forces_body, moments_body);
    const StateDerivative k4 = compute_derivatives(apply_derivative(state, k3, dt), forces_body, moments_body);

    const double w = dt / 6.0;
    state.position += w * (k1.pos_dot + 2.0 * k2.pos_dot + 2.0 * k3.pos_dot + k4.pos_dot);
    state.velocity += w * (k1.vel_dot + 2.0 * k2.vel_dot + 2.0 * k3.vel_dot + k4.vel_dot);

    const Eigen::Vector4d dq = w * (k1.quat_dot + 2.0 * k2.quat_dot + 2.0 * k3.quat_dot + k4.quat_dot);
    state.orientation = Eigen::Quaterniond(
        state.orientation.w() + dq(0),
        state.orientation.x() + dq(1),
        state.orientation.y() + dq(2),
        state.orientation.z() + dq(3));
    state.orientation = normalize_quat_safe(state.orientation);

    state.body_rates += w * (k1.omega_dot + 2.0 * k2.omega_dot + 2.0 * k3.omega_dot + k4.omega_dot);
}

void EomSolver::apply_stage_separation_impulse(StateVector& state, double separation_delta_v) {
    // Stage separation transient kick along vehicle body +X axis transformed to inertial frame
    const Eigen::Vector3d delta_v_body(separation_delta_v, 0.0, 0.0);
    state.velocity += normalize_quat_safe(state.orientation) * delta_v_body;
}

Eigen::Vector3d EomSolver::quaternion_to_euler(const Eigen::Quaterniond& q_in) {
    const Eigen::Quaterniond q = normalize_quat_safe(q_in);
    const double w = q.w();
    const double x = q.x();
    const double y = q.y();
    const double z = q.z();

    // Roll (x-axis rotation)
    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation) clamped safely for +/-90 deg vertical flight
    const double sinp = 2.0 * (w * y - z * x);
    const double pitch = std::asin(std::clamp(sinp, -1.0, 1.0));

    // Yaw (z-axis rotation)
    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    return Eigen::Vector3d(roll, pitch, yaw);
}

} // namespace Physics
