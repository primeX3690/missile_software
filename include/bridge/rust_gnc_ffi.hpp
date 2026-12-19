#ifndef RUST_GNC_FFI_HPP
#define RUST_GNC_FFI_HPP

#include <cstdint>

extern "C" {

// Opaque pointer to Rust GNC controller state
struct RustGncContext;

// Interlock state codes matching Rust FlightInterlockState
constexpr uint8_t GNC_STATE_STANDBY         = 0;
constexpr uint8_t GNC_STATE_PRE_ACTIVE      = 1;
constexpr uint8_t GNC_STATE_ACTIVE_TERMINAL = 2;
constexpr uint8_t GNC_STATE_HALTED          = 3;

// FFI struct matching Rust's memory layout for navigation exchange
struct FfiNavState {
    double x, y, z;          // Position [m]
    double vx, vy, vz;       // Velocity [m/s]
    double q0, q1, q2, q3;   // Attitude Quaternion [w, x, y, z]
    double p, q, r;          // Body rates [rad/s]
};

struct FfiGuidanceCommands {
    double delta_pitch;      // Canard pitch deflection command [rad]
    double delta_yaw;        // Fin yaw deflection command [rad]
    double delta_roll;       // Roll command [rad]
    uint8_t mode_flag;       // Flight mode status indicator
};

struct FfiFullStepInput {
    FfiNavState nav;
    double imu_ax, imu_ay, imu_az;     // Specific force [m/s^2]
    double baro_alt_m;                 // Barometric altitude [m]
    double aero_vx, aero_vy, aero_vz;  // Aerodynamic velocity estimate [m/s]
    double dt;                         // Timestep [s]
    uint8_t gnss_available;            // 1 = GNSS valid, 0 = GNSS-denied dead-reckoning
    uint8_t critical_fault;            // 1 = IMU/EKF critical fault
    uint8_t geofence_breach;           // 1 = Range safety geofence violation
    uint8_t use_dacg;                  // 1 = Loiter + DACG descent mode, 0 = 3D APN mode
};

struct FfiFullStepOutput {
    FfiGuidanceCommands cmd;
    double apn_ax, apn_ay, apn_az;     // Commanded inertial acceleration [m/s^2]
    double desired_pitch_rad;          // DACG desired pitch angle [rad]
    double ekf_x, ekf_y, ekf_z;        // ES-EKF position estimate [m]
    double ekf_vx, ekf_vy, ekf_vz;     // ES-EKF velocity estimate [m/s]
    double ekf_innovation;             // ES-EKF innovation norm [m]
    uint8_t interlock_state;           // 0=STANDBY, 1=PRE_ACTIVE, 2=ACTIVE_TERMINAL, 3=HALTED
    uint8_t gnss_lost_flag;            // 1 = operating in dead-reckoning mode
    uint8_t dacg_phase;                // 0=HOLD, 1=TRANSITION, 2=VERTICAL_TERMINAL
};

// Lifecycle functions
RustGncContext* rust_gnc_init(double target_x, double target_y, double target_z);
void rust_gnc_destroy(RustGncContext* ctx);

// Core GNC update step called at high frequency from C++ core loop (backward compatible)
void rust_gnc_update(RustGncContext* ctx, const FfiNavState* state, FfiGuidanceCommands* out_cmd);

// Extended zero-heap FFI controls
void rust_gnc_set_target_state(RustGncContext* ctx,
                               double tx, double ty, double tz,
                               double tvx, double tvy, double tvz,
                               double tax, double tay, double taz);

void rust_gnc_configure_dacg(RustGncContext* ctx,
                             double center_x, double center_y,
                             double radius_m, double loiter_altitude_m,
                             double hold_duration_s, double transition_duration_s);

void rust_gnc_set_pad_origin(RustGncContext* ctx, double px, double py, double pz);
void rust_gnc_force_halt(RustGncContext* ctx);
uint8_t rust_gnc_get_interlock_state(const RustGncContext* ctx);

void rust_gnc_step_full(RustGncContext* ctx,
                        const FfiFullStepInput* input,
                        FfiFullStepOutput* output);

}

#endif // RUST_GNC_FFI_HPP
