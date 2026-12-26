#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <Eigen/Dense>

#include "aerodynamics/aero_lookup.hpp"
#include "aerodynamics/fin_efficiency.hpp"
#include "bridge/rust_gnc_ffi.hpp"
#include "network/udp_telemetry.hpp"
#include "physics/atmosphere_1976.hpp"
#include "physics/eom_solver.hpp"
#include "physics/sensor_actuator_models.hpp"
#include "physics/wind_turbulence.hpp"
#include "safety/fts_geofence.hpp"
#include "telemetry/flight_blackbox.hpp"

extern "C" {
    #include "__init_hardware.h"
    #include "flight_recorder.h"
    #include "hal_comms.h"
    #include "watchdog_monitor.h"
    void imu_spi_init(void);
    int8_t imu_spi_read_raw(int16_t* accel_out, int16_t* gyro_out);
    void pwm_actuator_init(void);
    void pwm_set_actuator_deflections(double pitch, double yaw, double roll);
}

int main(int argc, char** argv) {
    bool hil_mode = false;
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--mode=hil") {
            hil_mode = true;
        } else if (arg == "--mode=sim") {
            hil_mode = false;
        }
    }

    std::cout << "=== HYBRID 6-DOF SIMULATOR INITIALIZING (5kHz Real-Time Core, mode="
              << (hil_mode ? "HIL" : "SIM") << ") ===" << std::endl;

    // 1. Initialize Bare-Metal Drivers, Watchdog, HAL Tracker, and FDR
    imu_spi_init();
    pwm_actuator_init();
    WatchdogMonitor_t watchdog{};
    watchdog_init(&watchdog, 200, 3);
    HalLinkTracker_t hal_tracker{};
    hal_link_tracker_init(&hal_tracker, 50000);
    static FlightRecorder_t fdr;
    fdr_init(&fdr);
    Network::UdpTelemetrySender udp_tx("127.0.0.1", 8080);

    // 2. Initialize Physics, Wind & Aero Modules
    Eigen::Matrix3d full_inertia;
    full_inertia << 2.5, 0.0, 0.4,
                    0.0, 45.0, 0.0,
                    0.4, 0.0, 45.0;
    Eigen::Matrix3d empty_inertia;
    empty_inertia << 1.8, 0.0, 0.25,
                     0.0, 30.0, 0.0,
                     0.25, 0.0, 30.0;

    Physics::EomSolver eom(50.0, full_inertia);
    eom.configure_propellant(
        28.0, 22.0,
        Eigen::Vector3d(-0.15, 0.0, 0.0),
        Eigen::Vector3d(0.05, 0.0, 0.0),
        empty_inertia,
        full_inertia);

    Physics::Atmosphere1976 atmos;
    Physics::WindTurbulence wind_model(3.5);
    Aerodynamics::AeroLookup aero_table;
    aero_table.load_table("data/aero_cfd_matrix.dat");
    Aerodynamics::FinEfficiency fins(0.12, 2.0);

    // 3. Initialize Range Safety Geofence & Lock-Free Telemetry Blackbox
    Safety::GeofenceConfig gf_cfg;
    gf_cfg.max_downrange_radius_m = 15000.0;
    gf_cfg.max_crossrange_m = 5000.0;
    gf_cfg.max_altitude_m = 12000.0;
    gf_cfg.min_altitude_m = 0.0;
    Safety::FtsGeofence geofence(gf_cfg);

    Telemetry::FlightBlackbox blackbox("flight_log.bin");
    blackbox.start();

    // 4. Initialize Rust GNC Subsystem Context (Target at X=10000m, Y=0, Z=1000m)
    RustGncContext* gnc_ctx = rust_gnc_init(10000.0, 0.0, 1000.0);
    if (!gnc_ctx) {
        std::cerr << "CRITICAL ERROR: Failed to initialize Rust GNC context!" << std::endl;
        blackbox.stop();
        return -1;
    }

    // 5. Initial Flight State Vector
    Physics::StateVector state;
    state.position << 0.0, 0.0, 100.0;
    state.velocity << 300.0, 0.0, 0.0;
    state.orientation = Eigen::Quaterniond::Identity();
    state.body_rates.setZero();
    rust_gnc_set_pad_origin(gnc_ctx, 0.0, 0.0, 100.0);

    // 6. 5kHz Loop Timing Constants (dt = 0.2 ms = 200 us)
    constexpr double dt = 0.0002;
    constexpr uint64_t total_iterations = 25000;
    auto next_tick = std::chrono::high_resolution_clock::now();
    Physics::SecondOrderActuator pitch_servo(120.0, 0.70, 5.5, 0.35);
    Physics::SecondOrderActuator yaw_servo(120.0, 0.70, 5.5, 0.35);
    Physics::SecondOrderActuator roll_servo(140.0, 0.70, 6.0, 0.35);

    std::cout << "=== CORE LOOP RUNNING AT 5kHz ===" << std::endl;

    uint64_t iteration_count = 0;
    while (iteration_count < total_iterations) {
        const auto cycle_start = std::chrono::steady_clock::now();
        const double sim_time = static_cast<double>(iteration_count) * dt;

        int16_t raw_accel[3] = {0, 0, 0};
        int16_t raw_gyro[3] = {0, 0, 0};
        imu_spi_read_raw(raw_accel, raw_gyro);

        // Atmosphere & Wind
        const auto atm_data = atmos.get_properties(state.position.z());
        const Eigen::Vector3d wind_gust = wind_model.get_wind_gust(dt);
        const Eigen::Vector3d rel_vel_inertial = state.velocity - wind_gust;
        const Eigen::Vector3d rel_vel_body = state.orientation.conjugate() * rel_vel_inertial;
        const double v_mag = rel_vel_body.norm();
        const double mach = v_mag / std::max(1.0, atm_data.speed_of_sound);
        const double alpha = std::atan2(rel_vel_body.z(), std::max(1.0, std::abs(rel_vel_body.x())));
        const double beta = std::asin(std::clamp(rel_vel_body.y() / std::max(1.0, v_mag), -1.0, 1.0));

        // 3D Trilinear CFD aerodynamic coefficients
        const auto aero_coeffs = aero_table.get_coefficients_trilinear(mach, alpha, beta);
        const double q_dyn = 0.5 * atm_data.density * v_mag * v_mag;

        const Eigen::Vector3d aero_forces(
            -aero_coeffs.drag_coefficient * q_dyn * 0.12,
             aero_coeffs.side_force_coeff * q_dyn * 0.12,
            -aero_coeffs.lift_coefficient * q_dyn * 0.12);

        const Eigen::Vector3d aero_moments(
             aero_coeffs.rolling_moment_coeff * q_dyn * 0.12 * 2.0,
             aero_coeffs.pitching_moment_coeff * q_dyn * 0.12 * 2.0,
             aero_coeffs.yawing_moment_coeff * q_dyn * 0.12 * 2.0);

        // Boost-phase thrust and propellant consumption
        double thrust_n = (sim_time < 2.0 && eom.propellant_remaining() > 0.0) ? 4500.0 : 0.0;
        if (thrust_n > 0.0) {
            eom.consume_propellant(10.0, dt);
        }

        // Range Safety Geofence evaluation
        const auto fts_action = geofence.evaluate(state.position, state.body_rates, false);
        if (fts_action.triggered) {
            thrust_n = 0.0;
            rust_gnc_force_halt(gnc_ctx);
        }

        const Eigen::Vector3d spec_force = (aero_forces + Eigen::Vector3d(thrust_n, 0.0, 0.0)) / eom.mass();

        // In HIL mode, frame/verify sensor packets over zero-allocation UART (CRC-16)
        Eigen::Vector3d hil_spec_force = spec_force;
        if (hil_mode) {
            HalImuSample_t imu_pkt{};
            imu_pkt.ax_mps2 = static_cast<float>(spec_force.x());
            imu_pkt.ay_mps2 = static_cast<float>(spec_force.y());
            imu_pkt.az_mps2 = static_cast<float>(spec_force.z());
            imu_pkt.gx_rads = static_cast<float>(state.body_rates.x());
            imu_pkt.gy_rads = static_cast<float>(state.body_rates.y());
            imu_pkt.gz_rads = static_cast<float>(state.body_rates.z());
            imu_pkt.timestamp_us = static_cast<uint32_t>(sim_time * 1e6);

            uint8_t tx_buf[128]{};
            const uint8_t seq = static_cast<uint8_t>(iteration_count & 0xFFU);
            const size_t tx_len = hal_uart_encode(
                HAL_MSG_IMU, seq,
                reinterpret_cast<const uint8_t*>(&imu_pkt),
                static_cast<uint8_t>(sizeof(imu_pkt)),
                tx_buf, sizeof(tx_buf));

            uint8_t rx_id = 0, rx_seq = 0, rx_len = 0;
            HalImuSample_t decoded_imu{};
            const HalStatus_t st = hal_uart_decode(
                tx_buf, tx_len, &rx_id, &rx_seq,
                reinterpret_cast<uint8_t*>(&decoded_imu), &rx_len,
                &hal_tracker, static_cast<uint64_t>(sim_time * 1e6));
            if (st == HAL_OK && rx_len == sizeof(decoded_imu)) {
                hil_spec_force << decoded_imu.ax_mps2, decoded_imu.ay_mps2, decoded_imu.az_mps2;
            }
        }

        // Call Rust GNC full step
        FfiFullStepInput gnc_in{};
        gnc_in.nav = FfiNavState{
            state.position.x(), state.position.y(), state.position.z(),
            state.velocity.x(), state.velocity.y(), state.velocity.z(),
            state.orientation.w(), state.orientation.x(), state.orientation.y(), state.orientation.z(),
            state.body_rates.x(), state.body_rates.y(), state.body_rates.z()
        };
        gnc_in.imu_ax = hil_spec_force.x();
        gnc_in.imu_ay = hil_spec_force.y();
        gnc_in.imu_az = hil_spec_force.z();
        gnc_in.baro_alt_m = state.position.z();
        gnc_in.aero_vx = rel_vel_inertial.x();
        gnc_in.aero_vy = rel_vel_inertial.y();
        gnc_in.aero_vz = rel_vel_inertial.z();
        gnc_in.dt = dt;
        gnc_in.gnss_available = 1;
        gnc_in.critical_fault = 0;
        gnc_in.geofence_breach = fts_action.triggered ? 1 : 0;
        gnc_in.use_dacg = 0;

        FfiFullStepOutput gnc_out{};
        rust_gnc_step_full(gnc_ctx, &gnc_in, &gnc_out);

        Aerodynamics::ControlDeflections deflections{
            fts_action.triggered ? fts_action.aero_brake_pitch_rad : pitch_servo.step(gnc_out.cmd.delta_pitch, dt),
            fts_action.triggered ? fts_action.aero_brake_yaw_rad   : yaw_servo.step(gnc_out.cmd.delta_yaw, dt),
            fts_action.triggered ? fts_action.aero_brake_roll_rad  : roll_servo.step(gnc_out.cmd.delta_roll, dt)
        };

        Eigen::Vector3d control_forces = Eigen::Vector3d::Zero();
        Eigen::Vector3d control_moments = Eigen::Vector3d::Zero();
        const auto fin_tel = fins.compute_control_loads_detailed(
            q_dyn, mach, alpha, deflections, control_forces, control_moments);

        pwm_set_actuator_deflections(
            fin_tel.clamped_deflections.delta_pitch,
            fin_tel.clamped_deflections.delta_yaw,
            fin_tel.clamped_deflections.delta_roll);

        // RK4 6-DoF Integration
        const Eigen::Vector3d total_forces = aero_forces + control_forces + Eigen::Vector3d(thrust_n, 0.0, 0.0);
        const Eigen::Vector3d total_moments = aero_moments + control_moments;
        eom.step(state, total_forces, total_moments, dt);

        // Record binary telemetry frame every 10 ticks (500 Hz blackbox rate)
        if (iteration_count % 10 == 0) {
            Telemetry::BlackboxFrame frame{};
            frame.timestamp_s = sim_time;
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
            frame.p = state.body_rates.x();
            frame.q = state.body_rates.y();
            frame.r = state.body_rates.z();
            frame.mach = mach;
            frame.aoa_rad = alpha;
            frame.beta_rad = beta;
            frame.hinge_roll_nm = fin_tel.hinge_moments_nm.x();
            frame.hinge_pitch_nm = fin_tel.hinge_moments_nm.y();
            frame.hinge_yaw_nm = fin_tel.hinge_moments_nm.z();
            frame.ekf_innovation = gnc_out.ekf_innovation;
            frame.apn_ax = gnc_out.apn_ax;
            frame.apn_ay = gnc_out.apn_ay;
            frame.apn_az = gnc_out.apn_az;
            frame.gnss_lost = gnc_out.gnss_lost_flag;
            frame.interlock_state = gnc_out.interlock_state;
            frame.fts_reason = static_cast<uint8_t>(fts_action.reason);
            frame.reserved = 0;
            blackbox.push(frame);
        }

        const auto cycle_end = std::chrono::steady_clock::now();
        const uint64_t exec_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(cycle_end - cycle_start).count());
        watchdog_record_cycle(&watchdog, exec_us);

        // Log 1kHz binary Flight Data Recorder frame every 5 ticks
        if (iteration_count % 5 == 0) {
            FlightRecorderFrame_t rec{};
            rec.seq = static_cast<uint32_t>(iteration_count / 5);
            rec.timestamp_us = static_cast<uint64_t>(sim_time * 1e6);
            rec.pos_n = static_cast<float>(state.position.y());
            rec.pos_e = static_cast<float>(state.position.x());
            rec.pos_d = static_cast<float>(-state.position.z());
            rec.vel_n = static_cast<float>(state.velocity.y());
            rec.vel_e = static_cast<float>(state.velocity.x());
            rec.vel_d = static_cast<float>(-state.velocity.z());
            rec.raw_ax = static_cast<float>(spec_force.x());
            rec.raw_ay = static_cast<float>(spec_force.y());
            rec.raw_az = static_cast<float>(spec_force.z());
            rec.raw_gx = static_cast<float>(state.body_rates.x());
            rec.raw_gy = static_cast<float>(state.body_rates.y());
            rec.raw_gz = static_cast<float>(state.body_rates.z());
            rec.cmd_pitch = static_cast<float>(deflections.delta_pitch);
            rec.cmd_yaw = static_cast<float>(deflections.delta_yaw);
            rec.cmd_roll = static_cast<float>(deflections.delta_roll);
            rec.tmr_health = 0;
            rec.safety_gates = fts_action.triggered ? 0 : 7;
            rec.interlock_state = gnc_out.interlock_state;
            fdr_push(&fdr, &rec);
        }

        // Stream live UDP telemetry to Streamlit dashboard (127.0.0.1:8080) at 50 Hz in both modes
        if (iteration_count % 100 == 0 && udp_tx.is_ready()) {
            std::ostringstream oss;
            oss << "{\"mode\":\"" << (hil_mode ? "hil" : "sim")
                << "\",\"timestamp_s\":" << sim_time
                << ",\"position\":[" << state.position.x() << "," << state.position.y() << "," << state.position.z() << "]"
                << ",\"velocity\":[" << state.velocity.x() << "," << state.velocity.y() << "," << state.velocity.z() << "]"
                << ",\"mach\":" << mach
                << ",\"interlock\":" << static_cast<int>(gnc_out.interlock_state)
                << ",\"watchdog_max_us\":" << watchdog.max_exec_us << "}";
            udp_tx.send_json(oss.str());
        }

        if (iteration_count % 5000 == 0) {
            std::cout << "[Iter " << iteration_count << "] Alt: " << state.position.z()
                      << " m | Mach: " << mach
                      << " | State: " << static_cast<int>(gnc_out.interlock_state)
                      << " | FTS: " << Safety::FtsGeofence::reason_to_string(fts_action.reason)
                      << std::endl;
        }

        if (fts_action.triggered) {
            std::cout << "[FTS] Flight Termination triggered at t=" << sim_time
                      << "s reason=" << Safety::FtsGeofence::reason_to_string(fts_action.reason)
                      << std::endl;
            break;
        }

        iteration_count++;
        next_tick += std::chrono::microseconds(200);
        std::this_thread::sleep_until(next_tick);
    }

    blackbox.stop();
    std::cout << "Blackbox frames written: " << blackbox.frames_written()
              << " | dropped: " << blackbox.frames_dropped() << std::endl;

    rust_gnc_destroy(gnc_ctx);
    std::cout << "=== HYBRID 6-DOF SIMULATOR SHUTTING DOWN SAFELY ===" << std::endl;
    return 0;
}
