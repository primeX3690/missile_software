#include "physics/sensor_actuator_models.hpp"
#include <algorithm>
#include <cmath>

namespace Physics {

SecondOrderActuator::SecondOrderActuator(double omega_n_rad_s,
                                         double damping_ratio,
                                         double max_rate_rad_s,
                                         double max_deflection_rad)
    : wn_(std::max(1.0, omega_n_rad_s)),
      zeta_(std::clamp(damping_ratio, 0.1, 2.0)),
      max_rate_(std::max(0.1, max_rate_rad_s)),
      max_pos_(std::max(0.01, max_deflection_rad)) {}

void SecondOrderActuator::inject_jam(bool jammed, double stuck_angle_rad) {
    jammed_ = jammed;
    if (jammed_) {
        jam_angle_ = std::clamp(stuck_angle_rad, -max_pos_, max_pos_);
        pos_ = jam_angle_;
        vel_ = 0.0;
    }
}

void SecondOrderActuator::reset(double angle_rad) {
    pos_ = std::clamp(angle_rad, -max_pos_, max_pos_);
    vel_ = 0.0;
    jammed_ = false;
}

double SecondOrderActuator::step(double cmd_rad, double dt) {
    if (jammed_) {
        vel_ = 0.0;
        pos_ = jam_angle_;
        return pos_;
    }
    if (!std::isfinite(cmd_rad) || !std::isfinite(dt) || dt <= 0.0) {
        return pos_;
    }
    const double target = std::clamp(cmd_rad, -max_pos_, max_pos_);
    const double accel = wn_ * wn_ * (target - pos_) - 2.0 * zeta_ * wn_ * vel_;
    vel_ = std::clamp(vel_ + accel * dt, -max_rate_, max_rate_);
    pos_ = std::clamp(pos_ + vel_ * dt, -max_pos_, max_pos_);
    if (pos_ >= max_pos_ && vel_ > 0.0) {
        vel_ = 0.0;
    } else if (pos_ <= -max_pos_ && vel_ < 0.0) {
        vel_ = 0.0;
    }
    return pos_;
}

SensorSuiteModel::SensorSuiteModel(uint32_t seed, const ImuNoiseConfig& cfg)
    : cfg_(cfg), gyro_bias_(cfg.initial_gyro_bias), rng_(seed) {}

void SensorSuiteModel::sample_imu(const Eigen::Vector3d& true_accel,
                                  const Eigen::Vector3d& true_gyro,
                                  double dt,
                                  Eigen::Vector3d& out_accel,
                                  Eigen::Vector3d& out_gyro) {
    const double sqrt_dt = (dt > 0.0) ? std::sqrt(dt) : 0.0;
    for (int i = 0; i < 3; ++i) {
        gyro_bias_(i) += cfg_.gyro_bias_rw_std * sqrt_dt * normal_(rng_);
        out_accel(i) = true_accel(i) + cfg_.accel_vib_std_mps2 * normal_(rng_);
        out_gyro(i) = true_gyro(i) + gyro_bias_(i) + cfg_.gyro_noise_std_rads * normal_(rng_);
    }
}

bool SensorSuiteModel::sample_gnss(const Eigen::Vector3d& true_pos,
                                   const Eigen::Vector3d& true_vel,
                                   Eigen::Vector3d& out_pos,
                                   Eigen::Vector3d& out_vel) const {
    if (gnss_fault_.dropout_active) {
        return false;
    }
    if (gnss_fault_.spoofing_active) {
        out_pos = true_pos + gnss_fault_.spoof_offset_m;
        out_vel = true_vel;
        return true;
    }
    out_pos = true_pos;
    out_vel = true_vel;
    return true;
}

Eigen::Vector3d compute_wind_shear(double altitude_m, double base_wind_mps, double shear_gradient_per_km) {
    const double alt_km = std::max(0.0, altitude_m) * 0.001;
    const double shear = base_wind_mps + shear_gradient_per_km * alt_km;
    return Eigen::Vector3d(0.25 * shear, shear, 0.0);
}

} // namespace Physics
