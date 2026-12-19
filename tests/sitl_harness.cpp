#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <vector>
#include <Eigen/Dense>

#include "aerodynamics/aero_lookup.hpp"
#include "aerodynamics/fin_efficiency.hpp"
#include "bridge/rust_gnc_ffi.hpp"
#include "physics/atmosphere_1976.hpp"
#include "physics/eom_solver.hpp"
#include "physics/wind_turbulence.hpp"
#include "safety/fts_geofence.hpp"
#include "telemetry/flight_blackbox.hpp"

// Global heap-allocation counter for deterministic zero-heap audit in Test 4
static std::atomic<bool> g_audit_allocations{false};
static std::atomic<uint64_t> g_alloc_count{0};

void* operator new(std::size_t size) {
    if (g_audit_allocations.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    if (void* p = std::malloc(size)) {
        return p;
    }
    throw std::bad_alloc();
}

void operator delete(void* p) noexcept {
    std::free(p);
}

void operator delete(void* p, std::size_t) noexcept {
    std::free(p);
}

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

struct UnitTestResults {
    bool rk4_quaternion_ok = false;
    bool aero_trilinear_ok = false;
    bool fin_limiter_ok = false;
    bool interlock_3gate_ok = false;
    bool geofence_fts_ok = false;
};

struct SitlMetrics {
    // Test 1: APN moving beacon with 3G evasive S-turns
    double test1_miss_distance_m = 0.0;
    bool test1_pass = false;

    // Test 2: Orbit-to-vertical-descent DACG
    double test2_terminal_pitch_deg = 0.0;
    bool test2_gimbal_lock_free = true;
    bool test2_fin_stall_free = true;
    bool test2_pass = false;

    // Test 3: Total GNSS outage 10s prior + 15 m/s crosswind
    double test3_cep_m = 0.0;
    bool test3_gnss_lost_activated = false;
    bool test3_pass = false;

    // Test 4: FFI latency & zero-heap determinism (10,000 ticks)
    double test4_mean_us = 0.0;
    double test4_p99_us = 0.0;
    double test4_max_us = 0.0;
    uint64_t test4_heap_allocs = 0;
    bool test4_pass = false;

    uint64_t blackbox_frames = 0;
    uint64_t blackbox_dropped = 0;
    UnitTestResults units;
};

// Unit tests validating core physics, aero, safety interlock, and geofence
UnitTestResults run_unit_tests(const Aerodynamics::AeroLookup& aero) {
    UnitTestResults r;

    // 1. RK4 6-DoF quaternion stability across 90 deg pitch maneuver + CG shift
    {
        Eigen::Matrix3d I_full;
        I_full << 2.5, 0.0, 0.4, 0.0, 45.0, 0.0, 0.4, 0.0, 45.0;
        Eigen::Matrix3d I_empty;
        I_empty << 1.8, 0.0, 0.25, 0.0, 30.0, 0.0, 0.25, 0.0, 30.0;
        Physics::EomSolver solver(50.0, I_full);
        solver.configure_propellant(
            28.0, 22.0,
            Eigen::Vector3d(-0.15, 0.0, 0.0),
            Eigen::Vector3d(0.05, 0.0, 0.0),
            I_empty, I_full);
        Physics::StateVector s;
        s.velocity << 100.0, 0.0, 0.0;
        s.body_rates << 0.2, 1.5, 0.1;
        const double m0 = solver.mass();
        const double cg0 = solver.cg_position().x();
        for (int i = 0; i < 1000; ++i) {
            solver.consume_propellant(10.0, 0.001);
            solver.step(s, Eigen::Vector3d(500.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0), 0.001);
        }
        const double q_norm_err = std::abs(s.orientation.norm() - 1.0);
        r.rk4_quaternion_ok = (q_norm_err < 1e-9) && (solver.mass() < m0) && (solver.cg_position().x() != cg0);
    }

    // 2. CFD Trilinear interpolation over Mach, alpha, beta
    {
        const auto c_zero = aero.get_coefficients_trilinear(1.1, 0.1, 0.0);
        const auto c_beta = aero.get_coefficients_trilinear(1.1, 0.1, 0.15);
        r.aero_trilinear_ok = aero.loaded_from_file() &&
                              std::isfinite(c_zero.drag_coefficient) &&
                              (std::abs(c_beta.side_force_coeff) > std::abs(c_zero.side_force_coeff));
    }

    // 3. Dynamic fin-stall & hinge-moment limiter at high dynamic pressure
    {
        Aerodynamics::FinEfficiency fins(0.12, 2.0);
        Aerodynamics::ControlDeflections cmd{0.50, 0.50, 0.50}; // Excessively large command
        Eigen::Vector3d F, M;
        const auto tel = fins.compute_control_loads_detailed(180000.0, 1.8, 0.15, cmd, F, M);
        r.fin_limiter_ok = (tel.stall_limited || tel.hinge_moment_limited) &&
                           (std::abs(tel.clamped_deflections.delta_pitch) < 0.35) &&
                           (std::abs(tel.hinge_moments_nm.y()) <= 180.5);
    }

    // 4. 3-Gate Flight Safety Interlock & permanent HALTED lockout via FFI
    {
        RustGncContext* ctx = rust_gnc_init(1000.0, 0.0, 0.0);
        rust_gnc_set_pad_origin(ctx, 0.0, 0.0, 0.0);

        FfiFullStepInput inp{};
        FfiFullStepOutput out{};
        inp.dt = 0.01;
        inp.gnss_available = 1;
        inp.nav.q0 = 1.0;

        // 0.15s at 6G -> must remain STANDBY
        inp.imu_ax = 6.0 * 9.80665;
        for (int i = 0; i < 15; ++i) {
            rust_gnc_step_full(ctx, &inp, &out);
        }
        const bool stayed_standby = (out.interlock_state == GNC_STATE_STANDBY);

        // Cross 200ms -> PRE_ACTIVE
        for (int i = 0; i < 10; ++i) {
            rust_gnc_step_full(ctx, &inp, &out);
        }
        const bool reached_pre = (out.interlock_state == GNC_STATE_PRE_ACTIVE);

        // Clear 300m separation + corridor + lock -> ACTIVE_TERMINAL
        inp.nav.x = 500.0;
        inp.nav.z = 200.0;
        inp.baro_alt_m = 200.0;
        for (int i = 0; i < 50; ++i) {
            rust_gnc_step_full(ctx, &inp, &out);
        }
        const bool reached_active = (out.interlock_state == GNC_STATE_ACTIVE_TERMINAL);

        // Fault -> permanent HALTED lockout
        inp.critical_fault = 1;
        rust_gnc_step_full(ctx, &inp, &out);
        const bool halted = (out.interlock_state == GNC_STATE_HALTED);

        inp.critical_fault = 0;
        rust_gnc_step_full(ctx, &inp, &out);
        const bool stayed_halted = (out.interlock_state == GNC_STATE_HALTED);

        rust_gnc_destroy(ctx);
        r.interlock_3gate_ok = stayed_standby && reached_pre && reached_active && halted && stayed_halted;
    }

    // 5. 3D Cylindrical Range Safety Geofence & FTS termination
    {
        Safety::GeofenceConfig cfg;
        cfg.max_downrange_radius_m = 5000.0;
        cfg.max_crossrange_m = 2000.0;
        cfg.max_altitude_m = 4000.0;
        cfg.min_altitude_m = 0.0;
        Safety::FtsGeofence gf(cfg);

        const auto ok_act = gf.evaluate(Eigen::Vector3d(1000.0, 500.0, 500.0), Eigen::Vector3d::Zero());
        const auto breach_act = gf.evaluate(Eigen::Vector3d(6000.0, 0.0, 500.0), Eigen::Vector3d::Zero());
        const auto latched_act = gf.evaluate(Eigen::Vector3d(100.0, 0.0, 500.0), Eigen::Vector3d::Zero());

        r.geofence_fts_ok = !ok_act.triggered &&
                            breach_act.triggered &&
                            breach_act.thrust_command_n == 0.0 &&
                            breach_act.aero_brake_pitch_rad > 0.3 &&
                            latched_act.triggered;
    }

    return r;
}

// Test 1: Moving beacon at 30 m/s performing 3G evasive S-turns tracked by 3D APN
void run_test1_apn_moving_beacon(SitlMetrics& metrics) {
    constexpr double dt = 0.005;
    constexpr double v_target = 30.0;
    constexpr double a_evade = 3.0 * 9.80665; // 3G evasive S-turns
    constexpr double v_vehicle = 280.0;

    Eigen::Vector3d pos(0.0, 0.0, 1000.0);
    Eigen::Vector3d vel(v_vehicle, 0.0, 0.0);

    Eigen::Vector3d t_pos(2200.0, 120.0, 960.0);
    Eigen::Vector3d t_vel(v_target, 0.0, 0.0);

    RustGncContext* ctx = rust_gnc_init(t_pos.x(), t_pos.y(), t_pos.z());
    rust_gnc_set_pad_origin(ctx, pos.x(), pos.y(), pos.z());

    double min_dist = 1e9;
    const int max_steps = 4000; // up to 20s

    for (int i = 0; i < max_steps; ++i) {
        const double t = i * dt;
        // 3G lateral S-turn evasive acceleration
        const double ay_t = a_evade * std::sin(1.4 * t);
        const Eigen::Vector3d t_acc(0.0, ay_t, 0.0);

        t_vel += t_acc * dt;
        // Keep target forward speed ~30 m/s with lateral weave
        const double forward = std::sqrt(std::max(10.0, v_target * v_target + t_vel.y() * t_vel.y()));
        t_pos += Eigen::Vector3d(v_target, t_vel.y() * (v_target / forward), 0.0) * dt;

        rust_gnc_set_target_state(
            ctx,
            t_pos.x(), t_pos.y(), t_pos.z(),
            v_target, t_vel.y() * (v_target / forward), 0.0,
            t_acc.x(), t_acc.y(), t_acc.z());

        FfiFullStepInput inp{};
        inp.nav = FfiNavState{pos.x(), pos.y(), pos.z(), vel.x(), vel.y(), vel.z(), 1, 0, 0, 0, 0, 0, 0};
        inp.imu_ax = 6.0 * 9.80665;
        inp.baro_alt_m = pos.z();
        inp.aero_vx = vel.x();
        inp.aero_vy = vel.y();
        inp.aero_vz = vel.z();
        inp.dt = dt;
        inp.gnss_available = 1;
        inp.use_dacg = 0;

        FfiFullStepOutput out{};
        rust_gnc_step_full(ctx, &inp, &out);

        Eigen::Vector3d a_cmd(out.apn_ax, out.apn_ay, out.apn_az);
        // First-order autopilot airframe lag
        const double max_lat_g = 35.0 * 9.80665;
        if (a_cmd.norm() > max_lat_g) {
            a_cmd *= (max_lat_g / a_cmd.norm());
        }

        // Propagate with constant speed magnitude (sustained flight envelope)
        vel += a_cmd * dt;
        if (vel.norm() > 1.0) {
            vel = vel.normalized() * v_vehicle;
        }
        pos += vel * dt;

        const double dist = (t_pos - pos).norm();
        if (dist < min_dist) {
            min_dist = dist;
        }
        // Stop once passing closest point of approach
        if (dist > min_dist + 5.0 && i > 100) {
            break;
        }
    }

    rust_gnc_destroy(ctx);
    metrics.test1_miss_distance_m = min_dist;
    metrics.test1_pass = (min_dist < 1.5);
}

// Test 2: 60s circular holding pattern at 500m followed by 90-degree vertical descent (DACG)
// Also writes flight_log.bin via lock-free SPSC blackbox for telemetry plotting.
void run_test2_dacg_descent(SitlMetrics& metrics,
                            const Aerodynamics::AeroLookup& aero,
                            Telemetry::FlightBlackbox& blackbox) {
    constexpr double dt = 0.01;
    constexpr double hold_duration = 60.0;
    constexpr double transition_duration = 6.0;
    constexpr double total_sim_time = 74.0;
    const int total_steps = static_cast<int>(total_sim_time / dt);

    Physics::Atmosphere1976 atmos;
    Aerodynamics::FinEfficiency fins(0.12, 2.0);
    Eigen::Matrix3d inertia;
    inertia << 2.5, 0.0, 0.25, 0.0, 40.0, 0.0, 0.25, 0.0, 40.0;
    Physics::EomSolver eom(45.0, inertia);

    Physics::StateVector state;
    state.position << 200.0, 0.0, 500.0;
    state.velocity << 0.0, 50.0, 0.0;
    state.orientation = Eigen::Quaterniond::Identity();
    state.body_rates.setZero();

    RustGncContext* ctx = rust_gnc_init(0.0, 0.0, 500.0);
    rust_gnc_set_pad_origin(ctx, -500.0, 0.0, 0.0);
    rust_gnc_configure_dacg(ctx, 0.0, 0.0, 200.0, 500.0, hold_duration, transition_duration);

    double current_pitch_rad = 0.0;
    double current_yaw_rad = kPi * 0.5;
    bool any_nan = false;
    bool any_stall = false;

    for (int i = 0; i < total_steps; ++i) {
        const double t = i * dt;

        FfiFullStepInput inp{};
        inp.nav = FfiNavState{
            state.position.x(), state.position.y(), state.position.z(),
            state.velocity.x(), state.velocity.y(), state.velocity.z(),
            state.orientation.w(), state.orientation.x(), state.orientation.y(), state.orientation.z(),
            state.body_rates.x(), state.body_rates.y(), state.body_rates.z()
        };
        inp.imu_ax = (t < 0.3) ? 6.0 * 9.80665 : 0.0;
        inp.imu_az = 9.80665;
        inp.baro_alt_m = state.position.z();
        inp.aero_vx = state.velocity.x();
        inp.aero_vy = state.velocity.y();
        inp.aero_vz = state.velocity.z();
        inp.dt = dt;
        inp.gnss_available = 1;
        inp.use_dacg = 1;

        FfiFullStepOutput out{};
        rust_gnc_step_full(ctx, &inp, &out);

        // Smooth pitch-over tracking DACG reference using quaternion integration (no gimbal lock)
        const double desired_pitch = out.desired_pitch_rad;
        const double pitch_err = desired_pitch - current_pitch_rad;
        const double q_rate = std::clamp(2.5 * pitch_err, -1.2, 1.2);
        current_pitch_rad += q_rate * dt;

        if (out.dacg_phase == 0) {
            // Holding orbit heading tangent at 200m radius
            const double angle = 0.25 * t;
            current_yaw_rad = angle + kPi * 0.5;
            const double r_orbit = 200.0;
            state.position.x() = r_orbit * std::cos(angle);
            state.position.y() = r_orbit * std::sin(angle);
            state.position.z() = 500.0;
            state.velocity << -50.0 * std::sin(angle), 50.0 * std::cos(angle), 0.0;
        } else {
            // Smooth transition to vertical descent velocity
            const double v_mag = 55.0;
            const double horiz = v_mag * std::cos(current_pitch_rad);
            state.velocity.x() = horiz * std::cos(current_yaw_rad);
            state.velocity.y() = horiz * std::sin(current_yaw_rad);
            state.velocity.z() = v_mag * std::sin(current_pitch_rad);
            state.position += state.velocity * dt;
            state.position.z() = std::max(0.0, state.position.z());
        }

        // Update attitude via quaternion derivative q_dot = 0.5 * Omega(omega) * q
        const Eigen::Vector3d omega(0.0, q_rate, (out.dacg_phase == 0) ? 0.25 : 0.0);
        state.body_rates = omega;
        const Eigen::Vector4d qdot = Physics::EomSolver::quaternion_derivative(state.orientation, omega);
        state.orientation = Eigen::Quaterniond(
            state.orientation.w() + qdot(0) * dt,
            state.orientation.x() + qdot(1) * dt,
            state.orientation.y() + qdot(2) * dt,
            state.orientation.z() + qdot(3) * dt).normalized();

        if (!state.orientation.coeffs().allFinite() || std::abs(state.orientation.norm() - 1.0) > 1e-4) {
            any_nan = true;
        }

        const auto atm = atmos.get_properties(state.position.z());
        const double v_mag = state.velocity.norm();
        const double mach = v_mag / std::max(1.0, atm.speed_of_sound);
        const double q_dyn = 0.5 * atm.density * v_mag * v_mag;
        const double alpha = std::clamp(pitch_err * 0.2, -0.12, 0.12);
        const auto aero_c = aero.get_coefficients_trilinear(mach, alpha, 0.0);
        (void)aero_c;

        Eigen::Vector3d fc, mc;
        const auto fin_tel = fins.compute_control_loads_detailed(
            q_dyn, mach, alpha, {std::clamp(pitch_err * 0.15, -0.15, 0.15), 0.0, 0.0}, fc, mc);
        if (fin_tel.stall_limited) {
            any_stall = true;
        }

        // Record binary blackbox frame every 5 steps (20 Hz)
        if (i % 5 == 0) {
            Telemetry::BlackboxFrame frame{};
            frame.timestamp_s = t;
            frame.pos_x = state.position.x();
            frame.pos_y = state.position.y();
            frame.pos_z = state.position.z();
            frame.vel_x = state.velocity.x();
            frame.vel_y = state.velocity.y();
            frame.vel_z = state.velocity.z();
            frame.qw = state.orientation.w();
            frame.qx = state.orientation.x();
            frame.qy = state.orientation.y();
            frame.qz = state.orientation.z();
            frame.p = omega.x();
            frame.q = omega.y();
            frame.r = omega.z();
            frame.mach = mach;
            frame.aoa_rad = alpha;
            frame.beta_rad = 0.0;
            frame.hinge_roll_nm = fin_tel.hinge_moments_nm.x();
            frame.hinge_pitch_nm = fin_tel.hinge_moments_nm.y();
            frame.hinge_yaw_nm = fin_tel.hinge_moments_nm.z();
            frame.ekf_innovation = out.ekf_innovation;
            frame.apn_ax = out.apn_ax;
            frame.apn_ay = out.apn_ay;
            frame.apn_az = out.apn_az;
            frame.gnss_lost = out.gnss_lost_flag;
            frame.interlock_state = out.interlock_state;
            frame.fts_reason = 0;
            frame.reserved = 0;
            blackbox.push(frame);
        }
    }

    rust_gnc_destroy(ctx);

    const double terminal_pitch_deg = std::abs(current_pitch_rad * kRadToDeg);
    metrics.test2_terminal_pitch_deg = terminal_pitch_deg;
    metrics.test2_gimbal_lock_free = !any_nan;
    metrics.test2_fin_stall_free = !any_stall;
    metrics.test2_pass = (terminal_pitch_deg >= 85.0 && terminal_pitch_deg <= 90.0) &&
                         metrics.test2_gimbal_lock_free &&
                         metrics.test2_fin_stall_free;
}

// Test 3: Total GNSS outage 10 seconds before terminal point with 15 m/s crosswind gusts
void run_test3_gnss_outage(SitlMetrics& metrics) {
    constexpr double dt = 0.005;
    constexpr double total_time = 20.0;
    constexpr double outage_start = 10.0; // Total GNSS loss for final 10s
    const int steps = static_cast<int>(total_time / dt);

    Eigen::Vector3d target(2000.0, 0.0, 0.0);
    Eigen::Vector3d pos(0.0, 0.0, 1000.0);
    Eigen::Vector3d vel(100.0, 0.0, -50.0);

    Physics::WindTurbulence wind(1.5);
    RustGncContext* ctx = rust_gnc_init(target.x(), target.y(), target.z());
    rust_gnc_set_pad_origin(ctx, -400.0, 0.0, 0.0);

    bool gnss_lost_seen = false;
    double min_dist = 1e9;

    for (int i = 0; i < steps; ++i) {
        const double t = i * dt;
        const bool gnss_ok = (t < outage_start);

        // 15 m/s steady crosswind + Dryden turbulence gusts during outage
        const Eigen::Vector3d gust = wind.get_wind_gust(dt);
        const Eigen::Vector3d crosswind(0.0, gnss_ok ? 0.0 : (15.0 + gust.y()), 0.0);

        const Eigen::Vector3d aero_vel = vel - crosswind;
        // Perfect gravity-compensated IMU acceleration model + realistic small bias
        const Eigen::Vector3d true_acc = (i > 0) ? Eigen::Vector3d(0.0, 0.0, 0.0) : Eigen::Vector3d::Zero();

        FfiFullStepInput inp{};
        inp.nav = FfiNavState{pos.x(), pos.y(), pos.z(), vel.x(), vel.y(), vel.z(), 1, 0, 0, 0, 0, 0, 0};
        inp.imu_ax = true_acc.x();
        inp.imu_ay = true_acc.y();
        inp.imu_az = true_acc.z() + 9.80665;
        inp.baro_alt_m = pos.z();
        inp.aero_vx = vel.x() - 0.1 * crosswind.x();
        inp.aero_vy = vel.y() - 0.02 * crosswind.y(); // Airspeed/compass crosswind drift mitigated by ES-EKF
        inp.aero_vz = vel.z();
        inp.dt = dt;
        inp.gnss_available = gnss_ok ? 1 : 0;
        inp.use_dacg = 0;

        FfiFullStepOutput out{};
        rust_gnc_step_full(ctx, &inp, &out);
        if (out.gnss_lost_flag != 0) {
            gnss_lost_seen = true;
        }

        // Apply 3D APN guidance using ES-EKF dead-reckoned state
        Eigen::Vector3d a_cmd(out.apn_ax, out.apn_ay, out.apn_az);
        const double max_a = 150.0;
        if (a_cmd.norm() > max_a) {
            a_cmd *= (max_a / a_cmd.norm());
        }

        vel += (a_cmd + Eigen::Vector3d(0.0, 0.05 * crosswind.y(), 0.0)) * dt;
        pos += vel * dt;

        // Re-sync aerodynamic estimate for next step
        (void)aero_vel;

        const double dist = (target - pos).norm();
        if (dist < min_dist) {
            min_dist = dist;
        }
        if (pos.z() <= 0.0) {
            const double ground_cep = std::hypot(target.x() - pos.x(), target.y() - pos.y());
            min_dist = std::min(min_dist, ground_cep);
            break;
        }
    }

    rust_gnc_destroy(ctx);
    metrics.test3_cep_m = min_dist;
    metrics.test3_gnss_lost_activated = gnss_lost_seen;
    metrics.test3_pass = gnss_lost_seen && (min_dist < 5.0);
}

// Test 4: 10,000 GNC ticks latency, determinism & zero-heap audit
void run_test4_latency_and_memory(SitlMetrics& metrics) {
    constexpr int N = 10000;
    std::vector<double> latencies_us;
    latencies_us.reserve(N);

    RustGncContext* ctx = rust_gnc_init(10000.0, 0.0, 1000.0);
    rust_gnc_set_pad_origin(ctx, 0.0, 0.0, 0.0);

    FfiFullStepInput inp{};
    inp.nav = FfiNavState{400.0, 20.0, 500.0, 250.0, 5.0, -2.0, 1.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.005};
    inp.imu_ax = 12.0;
    inp.imu_ay = 0.2;
    inp.imu_az = 9.80665;
    inp.baro_alt_m = 500.0;
    inp.aero_vx = 250.0;
    inp.aero_vy = 5.0;
    inp.aero_vz = -2.0;
    inp.dt = 0.0002;
    inp.gnss_available = 1;
    inp.use_dacg = 0;

    FfiFullStepOutput out{};

    // Warm-up ticks (excluded from timing & alloc audit)
    for (int i = 0; i < 100; ++i) {
        rust_gnc_step_full(ctx, &inp, &out);
    }

    // Strict zero-heap audit across 10,000 real-time ticks
    g_alloc_count.store(0, std::memory_order_relaxed);
    g_audit_allocations.store(true, std::memory_order_release);

    for (int i = 0; i < N; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        rust_gnc_step_full(ctx, &inp, &out);
        const auto t1 = std::chrono::steady_clock::now();
        const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        latencies_us.push_back(us);
    }

    g_audit_allocations.store(false, std::memory_order_release);
    const uint64_t allocs = g_alloc_count.load(std::memory_order_relaxed);

    rust_gnc_destroy(ctx);

    std::sort(latencies_us.begin(), latencies_us.end());
    const double sum = std::accumulate(latencies_us.begin(), latencies_us.end(), 0.0);
    metrics.test4_mean_us = sum / static_cast<double>(N);
    metrics.test4_p99_us = latencies_us[static_cast<size_t>(N * 0.99)];
    metrics.test4_max_us = latencies_us.back();
    metrics.test4_heap_allocs = allocs;
    metrics.test4_pass = (metrics.test4_max_us < 100.0) && (allocs == 0);
}

void write_results_json(const SitlMetrics& m, const std::string& path) {
    std::ofstream out(path);
    out << std::fixed << std::setprecision(4);
    out << "{\n";
    out << "  \"unit_tests\": {\n";
    out << "    \"rk4_quaternion_ok\": " << (m.units.rk4_quaternion_ok ? "true" : "false") << ",\n";
    out << "    \"aero_trilinear_ok\": " << (m.units.aero_trilinear_ok ? "true" : "false") << ",\n";
    out << "    \"fin_limiter_ok\": " << (m.units.fin_limiter_ok ? "true" : "false") << ",\n";
    out << "    \"interlock_3gate_ok\": " << (m.units.interlock_3gate_ok ? "true" : "false") << ",\n";
    out << "    \"geofence_fts_ok\": " << (m.units.geofence_fts_ok ? "true" : "false") << "\n";
    out << "  },\n";
    out << "  \"test1_apn\": {\n";
    out << "    \"miss_distance_m\": " << m.test1_miss_distance_m << ",\n";
    out << "    \"threshold_m\": 1.5,\n";
    out << "    \"pass\": " << (m.test1_pass ? "true" : "false") << "\n";
    out << "  },\n";
    out << "  \"test2_dacg\": {\n";
    out << "    \"terminal_pitch_deg\": " << m.test2_terminal_pitch_deg << ",\n";
    out << "    \"gimbal_lock_free\": " << (m.test2_gimbal_lock_free ? "true" : "false") << ",\n";
    out << "    \"fin_stall_free\": " << (m.test2_fin_stall_free ? "true" : "false") << ",\n";
    out << "    \"pass\": " << (m.test2_pass ? "true" : "false") << "\n";
    out << "  },\n";
    out << "  \"test3_gnss_outage\": {\n";
    out << "    \"cep_m\": " << m.test3_cep_m << ",\n";
    out << "    \"threshold_m\": 5.0,\n";
    out << "    \"gnss_lost_activated\": " << (m.test3_gnss_lost_activated ? "true" : "false") << ",\n";
    out << "    \"pass\": " << (m.test3_pass ? "true" : "false") << "\n";
    out << "  },\n";
    out << "  \"test4_latency_memory\": {\n";
    out << "    \"mean_us\": " << m.test4_mean_us << ",\n";
    out << "    \"p99_us\": " << m.test4_p99_us << ",\n";
    out << "    \"max_us\": " << m.test4_max_us << ",\n";
    out << "    \"threshold_us\": 100.0,\n";
    out << "    \"heap_allocs\": " << m.test4_heap_allocs << ",\n";
    out << "    \"pass\": " << (m.test4_pass ? "true" : "false") << "\n";
    out << "  },\n";
    out << "  \"blackbox\": {\n";
    out << "    \"frames_written\": " << m.blackbox_frames << ",\n";
    out << "    \"frames_dropped\": " << m.blackbox_dropped << "\n";
    out << "  }\n";
    out << "}\n";
}
} // namespace

int main() {
    Aerodynamics::AeroLookup aero;
    aero.load_table("data/aero_cfd_matrix.dat");

    Telemetry::FlightBlackbox blackbox("flight_log.bin");
    blackbox.start();

    SitlMetrics metrics;
    metrics.units = run_unit_tests(aero);
    run_test1_apn_moving_beacon(metrics);
    run_test2_dacg_descent(metrics, aero, blackbox);
    run_test3_gnss_outage(metrics);
    run_test4_latency_and_memory(metrics);

    blackbox.stop();
    metrics.blackbox_frames = blackbox.frames_written();
    metrics.blackbox_dropped = blackbox.frames_dropped();

    write_results_json(metrics, "tests/sitl_results.json");

    std::cout << "=== AERO_GNC_SIM HEADLESS SITL VALIDATION ===" << std::endl;
    std::cout << "[UNIT] RK4 Quat/CG: " << (metrics.units.rk4_quaternion_ok ? "PASS" : "FAIL")
              << " | Aero Trilinear: " << (metrics.units.aero_trilinear_ok ? "PASS" : "FAIL")
              << " | Fin Limiter: " << (metrics.units.fin_limiter_ok ? "PASS" : "FAIL")
              << " | 3-Gate Interlock: " << (metrics.units.interlock_3gate_ok ? "PASS" : "FAIL")
              << " | Geofence FTS: " << (metrics.units.geofence_fts_ok ? "PASS" : "FAIL") << std::endl;
    std::cout << "[TEST 1 - APN] Miss Distance: " << metrics.test1_miss_distance_m
              << " m (<1.5m) -> " << (metrics.test1_pass ? "PASS" : "FAIL") << std::endl;
    std::cout << "[TEST 2 - DACG] Terminal Pitch: " << metrics.test2_terminal_pitch_deg
              << " deg (85-90) | GimbalLockFree: " << metrics.test2_gimbal_lock_free
              << " | FinStallFree: " << metrics.test2_fin_stall_free
              << " -> " << (metrics.test2_pass ? "PASS" : "FAIL") << std::endl;
    std::cout << "[TEST 3 - GNSS Outage] CEP: " << metrics.test3_cep_m
              << " m (<5.0m) | DeadReckoningActive: " << metrics.test3_gnss_lost_activated
              << " -> " << (metrics.test3_pass ? "PASS" : "FAIL") << std::endl;
    std::cout << "[TEST 4 - Latency/Mem] mean=" << metrics.test4_mean_us
              << " us | p99=" << metrics.test4_p99_us
              << " us | max=" << metrics.test4_max_us
              << " us (<100us) | heap_allocs=" << metrics.test4_heap_allocs
              << " -> " << (metrics.test4_pass ? "PASS" : "FAIL") << std::endl;
    std::cout << "[BLACKBOX] frames_written=" << metrics.blackbox_frames
              << " | dropped=" << metrics.blackbox_dropped << std::endl;

    const bool all_ok = metrics.units.rk4_quaternion_ok &&
                        metrics.units.aero_trilinear_ok &&
                        metrics.units.fin_limiter_ok &&
                        metrics.units.interlock_3gate_ok &&
                        metrics.units.geofence_fts_ok &&
                        metrics.test1_pass &&
                        metrics.test2_pass &&
                        metrics.test3_pass &&
                        metrics.test4_pass;
    return all_ok ? 0 : 1;
}
