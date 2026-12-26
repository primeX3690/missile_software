#ifndef SENSOR_ACTUATOR_MODELS_HPP
#define SENSOR_ACTUATOR_MODELS_HPP

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <random>

namespace Physics {

// Second-order fin/TVC servo actuator with slew-rate limit, deflection saturation,
// and single-fin jam fault injection.
class SecondOrderActuator {
public:
    SecondOrderActuator(double omega_n_rad_s = 120.0,
                        double damping_ratio = 0.70,
                        double max_rate_rad_s = 5.5,
                        double max_deflection_rad = 0.35);

    double step(double cmd_rad, double dt);
    void inject_jam(bool jammed, double stuck_angle_rad = 0.0);
    void reset(double angle_rad = 0.0);

    double position_rad() const { return pos_; }
    double rate_rad_s() const { return vel_; }
    bool is_jammed() const { return jammed_; }

private:
    double wn_;
    double zeta_;
    double max_rate_;
    double max_pos_;
    double pos_ = 0.0;
    double vel_ = 0.0;
    bool jammed_ = false;
    double jam_angle_ = 0.0;
};

// Fixed-size zero-allocation circular ring buffer modeling 10-20 ms sensor latency.
template <typename T, size_t Capacity = 128>
class LatencyRingBuffer {
public:
    explicit LatencyRingBuffer(size_t delay_samples = 0)
        : delay_(delay_samples < Capacity ? delay_samples : Capacity - 1) {}

    void set_delay_samples(size_t delay_samples) {
        delay_ = (delay_samples < Capacity) ? delay_samples : (Capacity - 1);
    }

    void reset(const T& initial_value) {
        buf_.fill(initial_value);
        head_ = 0;
        count_ = 0;
    }

    T push_and_read(const T& sample) {
        buf_[head_] = sample;
        const size_t read_idx = (head_ + Capacity - delay_) % Capacity;
        head_ = (head_ + 1) % Capacity;
        if (count_ < Capacity) {
            ++count_;
        }
        return (count_ > delay_) ? buf_[read_idx] : sample;
    }

private:
    std::array<T, Capacity> buf_{};
    size_t head_ = 0;
    size_t count_ = 0;
    size_t delay_ = 0;
};

struct ImuNoiseConfig {
    double accel_vib_std_mps2 = 0.18;
    double gyro_noise_std_rads = 0.002;
    double gyro_bias_rw_std = 0.0005;
    Eigen::Vector3d initial_gyro_bias = Eigen::Vector3d::Zero();
};

struct GnssFaultConfig {
    bool dropout_active = false;
    bool spoofing_active = false;
    Eigen::Vector3d spoof_offset_m = Eigen::Vector3d(500.0, -300.0, 100.0);
};

// Realistic IMU & GNSS error model with gyro bias drift, accel vibration noise,
// and dropout/spoofing fault injection.
class SensorSuiteModel {
public:
    explicit SensorSuiteModel(uint32_t seed = 42, const ImuNoiseConfig& cfg = ImuNoiseConfig{});

    void sample_imu(const Eigen::Vector3d& true_accel,
                    const Eigen::Vector3d& true_gyro,
                    double dt,
                    Eigen::Vector3d& out_accel,
                    Eigen::Vector3d& out_gyro);

    bool sample_gnss(const Eigen::Vector3d& true_pos,
                     const Eigen::Vector3d& true_vel,
                     Eigen::Vector3d& out_pos,
                     Eigen::Vector3d& out_vel) const;

    void set_gnss_fault(const GnssFaultConfig& fault) { gnss_fault_ = fault; }
    const Eigen::Vector3d& current_gyro_bias() const { return gyro_bias_; }

private:
    ImuNoiseConfig cfg_;
    GnssFaultConfig gnss_fault_;
    Eigen::Vector3d gyro_bias_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

// Altitude-dependent atmospheric wind shear vector [m/s].
Eigen::Vector3d compute_wind_shear(double altitude_m, double base_wind_mps, double shear_gradient_per_km);

} // namespace Physics

#endif // SENSOR_ACTUATOR_MODELS_HPP
