pub mod guidance;
pub mod interface;
pub mod navigation;
pub mod safety;

use guidance::guidance_laws::ProportionalNavigation;
use guidance::loiter_logic::{LoiterPattern, LoiterPhase};
use navigation::kalman_filter::ExtendedKalmanFilter;
use safety::flight_interlock::{FlightInterlock, FlightInterlockState, InterlockInputs};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct FfiNavState {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub q0: f64,
    pub q1: f64,
    pub q2: f64,
    pub q3: f64,
    pub p: f64,
    pub q: f64,
    pub r: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct FfiGuidanceCommands {
    pub delta_pitch: f64,
    pub delta_yaw: f64,
    pub delta_roll: f64,
    pub mode_flag: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct FfiFullStepInput {
    pub nav: FfiNavState,
    pub imu_ax: f64,
    pub imu_ay: f64,
    pub imu_az: f64,
    pub baro_alt_m: f64,
    pub aero_vx: f64,
    pub aero_vy: f64,
    pub aero_vz: f64,
    pub dt: f64,
    pub gnss_available: u8,
    pub critical_fault: u8,
    pub geofence_breach: u8,
    pub use_dacg: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct FfiFullStepOutput {
    pub cmd: FfiGuidanceCommands,
    pub apn_ax: f64,
    pub apn_ay: f64,
    pub apn_az: f64,
    pub desired_pitch_rad: f64,
    pub ekf_x: f64,
    pub ekf_y: f64,
    pub ekf_z: f64,
    pub ekf_vx: f64,
    pub ekf_vy: f64,
    pub ekf_vz: f64,
    pub ekf_innovation: f64,
    pub interlock_state: u8,
    pub gnss_lost_flag: u8,
    pub dacg_phase: u8,
}

pub struct GncContext {
    pub ekf: ExtendedKalmanFilter,
    pub pn_guidance: ProportionalNavigation,
    pub loiter: LoiterPattern,
    pub interlock: FlightInterlock,
    pub launch_pad_pos: [f64; 3],
    pub initialized_pad: bool,
    pub corridor_radius_m: f64,
}

#[inline]
fn quat_to_pitch_rad(w: f64, x: f64, y: f64, z: f64) -> f64 {
    let sinp = 2.0 * (w * y - z * x);
    let clamped = if sinp < -1.0 {
        -1.0
    } else if sinp > 1.0 {
        1.0
    } else {
        sinp
    };
    clamped.asin()
}

#[no_mangle]
pub extern "C" fn rust_gnc_init(target_x: f64, target_y: f64, target_z: f64) -> *mut GncContext {
    let ctx = GncContext {
        ekf: ExtendedKalmanFilter::new(),
        pn_guidance: ProportionalNavigation::new(target_x, target_y, target_z),
        loiter: LoiterPattern::new(target_x, target_y, 200.0),
        interlock: FlightInterlock::new(),
        launch_pad_pos: [0.0, 0.0, 0.0],
        initialized_pad: false,
        corridor_radius_m: 15000.0,
    };
    Box::into_raw(Box::new(ctx))
}

#[no_mangle]
pub extern "C" fn rust_gnc_destroy(ctx: *mut GncContext) {
    if !ctx.is_null() {
        unsafe {
            let _ = Box::from_raw(ctx);
        }
    }
}

#[no_mangle]
pub extern "C" fn rust_gnc_set_target_state(
    ctx: *mut GncContext,
    tx: f64,
    ty: f64,
    tz: f64,
    tvx: f64,
    tvy: f64,
    tvz: f64,
    tax: f64,
    tay: f64,
    taz: f64,
) {
    if ctx.is_null() {
        return;
    }
    unsafe {
        (*ctx).pn_guidance.set_target_state([tx, ty, tz], [tvx, tvy, tvz], [tax, tay, taz]);
    }
}

#[no_mangle]
pub extern "C" fn rust_gnc_configure_dacg(
    ctx: *mut GncContext,
    center_x: f64,
    center_y: f64,
    radius_m: f64,
    loiter_altitude_m: f64,
    hold_duration_s: f64,
    transition_duration_s: f64,
) {
    if ctx.is_null() {
        return;
    }
    unsafe {
        let context = &mut *ctx;
        context.loiter = LoiterPattern::new(center_x, center_y, radius_m);
        context.loiter.configure_profile(
            loiter_altitude_m,
            hold_duration_s,
            transition_duration_s,
            0.25,
        );
    }
}

#[no_mangle]
pub extern "C" fn rust_gnc_set_pad_origin(ctx: *mut GncContext, px: f64, py: f64, pz: f64) {
    if ctx.is_null() {
        return;
    }
    unsafe {
        let context = &mut *ctx;
        context.launch_pad_pos = [px, py, pz];
        context.initialized_pad = true;
    }
}

#[no_mangle]
pub extern "C" fn rust_gnc_force_halt(ctx: *mut GncContext) {
    if ctx.is_null() {
        return;
    }
    unsafe {
        (*ctx).interlock.force_halt();
    }
}

#[no_mangle]
pub extern "C" fn rust_gnc_get_interlock_state(ctx: *const GncContext) -> u8 {
    if ctx.is_null() {
        return FlightInterlockState::Halted as u8;
    }
    unsafe { (*ctx).interlock.state() as u8 }
}

/// Zero-heap real-time GNC step (legacy signature kept strictly intact).
#[no_mangle]
pub extern "C" fn rust_gnc_update(
    ctx: *mut GncContext,
    state: *const FfiNavState,
    out_cmd: *mut FfiGuidanceCommands,
) {
    if ctx.is_null() || state.is_null() || out_cmd.is_null() {
        return;
    }

    unsafe {
        let context = &mut *ctx;
        let s = &*state;

        if !context.initialized_pad {
            context.launch_pad_pos = [s.x, s.y, s.z];
            context.initialized_pad = true;
        }

        // 1. Zero-heap ES-EKF state fusion
        context.ekf.update(s.x, s.y, s.z, s.vx, s.vy, s.vz);
        context.ekf.update_attitude([s.q0, s.q1, s.q2, s.q3]);

        let st = context.ekf.state();

        // 2. If permanently HALTED, command safe aero-braking neutral/drag state
        if context.interlock.state() == FlightInterlockState::Halted {
            let cmd = &mut *out_cmd;
            cmd.delta_pitch = 0.0;
            cmd.delta_yaw = 0.0;
            cmd.delta_roll = 0.0;
            cmd.mode_flag = FlightInterlockState::Halted as u8;
            return;
        }

        // 3. 3D Augmented Proportional Navigation guidance command
        let (pitch_cmd, yaw_cmd, roll_cmd) = context.pn_guidance.compute_command(
            st.pos[0], st.pos[1], st.pos[2], st.vel[0], st.vel[1], st.vel[2],
        );

        let cmd = &mut *out_cmd;
        cmd.delta_pitch = pitch_cmd;
        cmd.delta_yaw = yaw_cmd;
        cmd.delta_roll = roll_cmd;
        cmd.mode_flag = 1; // Active guidance tracking
    }
}

/// Full zero-heap GNC step integrating 15-state ES-EKF, GNSS-denied dead-reckoning,
/// 3D APN, DACG transition guidance, and the 3-gate flight safety interlock.
#[no_mangle]
pub extern "C" fn rust_gnc_step_full(
    ctx: *mut GncContext,
    input: *const FfiFullStepInput,
    output: *mut FfiFullStepOutput,
) {
    if ctx.is_null() || input.is_null() || output.is_null() {
        return;
    }

    unsafe {
        let context = &mut *ctx;
        let inp = &*input;
        let s = &inp.nav;

        if !context.initialized_pad {
            context.launch_pad_pos = [s.x, s.y, s.z];
            context.ekf.initialize([s.x, s.y, s.z], [s.vx, s.vy, s.vz], [s.q0, s.q1, s.q2, s.q3]);
            context.initialized_pad = true;
        }

        // 1. Strapdown IMU propagation (15-state ES-EKF)
        context.ekf.predict_imu(
            [inp.imu_ax, inp.imu_ay, inp.imu_az],
            [s.p, s.q, s.r],
            inp.dt,
        );
        context.ekf.update_attitude([s.q0, s.q1, s.q2, s.q3]);

        // 2. GNSS update vs GNSS-denied dead-reckoning mode
        if inp.gnss_available != 0 {
            context.ekf.update_gnss([s.x, s.y, s.z], [s.vx, s.vy, s.vz]);
        } else {
            context.ekf.update_dead_reckoning_baro_aero(
                inp.baro_alt_m,
                [inp.aero_vx, inp.aero_vy, inp.aero_vz],
            );
        }

        let ekf_pos = context.ekf.state().pos;
        let ekf_vel = context.ekf.state().vel;
        let ekf_healthy = context.ekf.is_healthy();

        // 3. Evaluate 3-Gate Flight Safety Interlock
        let dx = ekf_pos[0] - context.launch_pad_pos[0];
        let dy = ekf_pos[1] - context.launch_pad_pos[1];
        let dz = ekf_pos[2] - context.launch_pad_pos[2];
        let sep_m = (dx * dx + dy * dy + dz * dz).sqrt();
        let accel_mag = (inp.imu_ax * inp.imu_ax + inp.imu_ay * inp.imu_ay + inp.imu_az * inp.imu_az).sqrt();
        let in_corridor = context.loiter.is_in_descent_corridor(
            ekf_pos[0],
            ekf_pos[1],
            ekf_pos[2],
            context.corridor_radius_m,
        );
        let crit_fault = inp.critical_fault != 0 || !ekf_healthy;

        let interlock_state = context.interlock.evaluate(&InterlockInputs {
            accel_magnitude_mps2: accel_mag,
            pad_separation_m: sep_m,
            in_descent_corridor: in_corridor,
            guidance_locked: context.pn_guidance.is_locked(),
            critical_fault: crit_fault,
            geofence_breach: inp.geofence_breach != 0,
            dt: inp.dt,
        });

        let out = &mut *output;
        out.ekf_x = ekf_pos[0];
        out.ekf_y = ekf_pos[1];
        out.ekf_z = ekf_pos[2];
        out.ekf_vx = ekf_vel[0];
        out.ekf_vy = ekf_vel[1];
        out.ekf_vz = ekf_vel[2];
        out.ekf_innovation = context.ekf.innovation_norm();
        out.interlock_state = interlock_state as u8;
        out.gnss_lost_flag = if context.ekf.is_gnss_lost() { 1 } else { 0 };

        // 4. Guidance Output (if HALTED, zero command and report FTS mode)
        if interlock_state == FlightInterlockState::Halted {
            out.cmd = FfiGuidanceCommands {
                delta_pitch: 0.0,
                delta_yaw: 0.0,
                delta_roll: 0.0,
                mode_flag: FlightInterlockState::Halted as u8,
            };
            out.apn_ax = 0.0;
            out.apn_ay = 0.0;
            out.apn_az = 0.0;
            out.desired_pitch_rad = 0.0;
            out.dacg_phase = LoiterPhase::HoldingOrbit as u8;
            return;
        }

        if inp.use_dacg != 0 {
            let cur_pitch = quat_to_pitch_rad(s.q0, s.q1, s.q2, s.q3);
            let (wp, des_pitch, az_cmd) = context.loiter.compute_dacg_reference(
                ekf_pos[0], ekf_pos[1], ekf_pos[2], cur_pitch, inp.dt,
            );
            context.pn_guidance.set_target_state(wp, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
            let (dp, dy, dr) = context.pn_guidance.compute_command(
                ekf_pos[0], ekf_pos[1], ekf_pos[2], ekf_vel[0], ekf_vel[1], ekf_vel[2],
            );
            let a_cmd = context.pn_guidance.last_commanded_accel();
            out.cmd = FfiGuidanceCommands {
                delta_pitch: dp,
                delta_yaw: dy,
                delta_roll: dr,
                mode_flag: 2, // DACG mode
            };
            out.apn_ax = a_cmd[0];
            out.apn_ay = a_cmd[1];
            out.apn_az = az_cmd;
            out.desired_pitch_rad = des_pitch;
            out.dacg_phase = context.loiter.phase() as u8;
        } else {
            let a_cmd = context.pn_guidance.compute_acceleration_command(
                ekf_pos[0], ekf_pos[1], ekf_pos[2], ekf_vel[0], ekf_vel[1], ekf_vel[2],
            );
            let (dp, dy, dr) = context.pn_guidance.compute_command(
                ekf_pos[0], ekf_pos[1], ekf_pos[2], ekf_vel[0], ekf_vel[1], ekf_vel[2],
            );
            out.cmd = FfiGuidanceCommands {
                delta_pitch: dp,
                delta_yaw: dy,
                delta_roll: dr,
                mode_flag: 1, // APN mode
            };
            out.apn_ax = a_cmd[0];
            out.apn_ay = a_cmd[1];
            out.apn_az = a_cmd[2];
            out.desired_pitch_rad = quat_to_pitch_rad(s.q0, s.q1, s.q2, s.q3);
            out.dacg_phase = LoiterPhase::HoldingOrbit as u8;
        }
    }
}
