//! 3D True & Augmented Proportional Navigation (APN) guidance law.
//! Strictly `no_std` compatible with zero heap allocations.

use crate::math;

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    let s = dot3(a, a);
    if s <= 0.0 {
        0.0
    } else {
        math::sqrt(s)
    }
}

#[inline]
fn clamp_f64(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// 3D True and Augmented Proportional Navigation controller.
///
/// Law:
///   a_c = N * V_c * (omega_los x u_los) + (N / 2) * a_T_perp
///
/// where:
///   - `N` is the navigation constant (typically 3.0 - 5.0),
///   - `V_c` is closing velocity along line of sight (`-r_dot`),
///   - `omega_los = (r x v_rel) / |r|^2` is the 3D LOS rotation vector,
///   - `a_T_perp` is the target acceleration component perpendicular to LOS.
#[derive(Clone, Copy, Debug)]
pub struct ProportionalNavigation {
    target_pos: [f64; 3],
    target_vel: [f64; 3],
    target_accel: [f64; 3],
    navigation_constant: f64,
    max_accel_cmd: f64,
    max_fin_deflection: f64,
    use_apn: bool,
    last_accel_cmd: [f64; 3],
    last_closing_velocity: f64,
    last_range: f64,
    guidance_locked: bool,
}

impl ProportionalNavigation {
    pub const fn new(tx: f64, ty: f64, tz: f64) -> Self {
        Self {
            target_pos: [tx, ty, tz],
            target_vel: [0.0, 0.0, 0.0],
            target_accel: [0.0, 0.0, 0.0],
            navigation_constant: 4.0,
            max_accel_cmd: 350.0,       // ~35G lateral acceleration limit [m/s^2]
            max_fin_deflection: 0.35,   // ~20 deg max surface command [rad]
            use_apn: true,
            last_accel_cmd: [0.0, 0.0, 0.0],
            last_closing_velocity: 0.0,
            last_range: 0.0,
            guidance_locked: true,
        }
    }

    pub fn set_target_state(&mut self, pos: [f64; 3], vel: [f64; 3], accel: [f64; 3]) {
        self.target_pos = pos;
        self.target_vel = vel;
        self.target_accel = accel;
        self.guidance_locked = true;
    }

    pub fn set_navigation_constant(&mut self, n: f64) {
        self.navigation_constant = clamp_f64(n, 2.0, 6.0);
    }

    pub fn set_apn_enabled(&mut self, enabled: bool) {
        self.use_apn = enabled;
    }

    pub fn is_locked(&self) -> bool {
        self.guidance_locked
    }

    pub fn target_position(&self) -> [f64; 3] {
        self.target_pos
    }

    pub fn last_commanded_accel(&self) -> [f64; 3] {
        self.last_accel_cmd
    }

    pub fn last_closing_velocity(&self) -> f64 {
        self.last_closing_velocity
    }

    pub fn last_range(&self) -> f64 {
        self.last_range
    }

    /// Compute 3D APN commanded acceleration vector in inertial coordinates [m/s^2].
    pub fn compute_acceleration_command(
        &mut self,
        x: f64,
        y: f64,
        z: f64,
        vx: f64,
        vy: f64,
        vz: f64,
    ) -> [f64; 3] {
        let r = [
            self.target_pos[0] - x,
            self.target_pos[1] - y,
            self.target_pos[2] - z,
        ];
        let v_rel = [
            self.target_vel[0] - vx,
            self.target_vel[1] - vy,
            self.target_vel[2] - vz,
        ];

        let r_sq = dot3(r, r);
        let r_mag = math::sqrt(r_sq);
        self.last_range = r_mag;

        if r_mag < 1e-2 {
            self.last_accel_cmd = [0.0, 0.0, 0.0];
            self.last_closing_velocity = 0.0;
            return [0.0, 0.0, 0.0];
        }

        let u_los = [r[0] / r_mag, r[1] / r_mag, r[2] / r_mag];
        // Closing velocity V_c = -dot(r, v_rel) / |r|
        let v_c = -dot3(u_los, v_rel);
        self.last_closing_velocity = v_c;

        // 3D Line-of-Sight angular rate vector: omega_los = (r x v_rel) / |r|^2
        let omega_los = {
            let c = cross3(r, v_rel);
            [c[0] / r_sq, c[1] / r_sq, c[2] / r_sq]
        };

        // True Proportional Navigation term: N * V_c * (omega_los x u_los)
        let vc_eff = v_c.max(1.0);
        let los_term = cross3(omega_los, u_los);
        let mut a_cmd = [
            self.navigation_constant * vc_eff * los_term[0],
            self.navigation_constant * vc_eff * los_term[1],
            self.navigation_constant * vc_eff * los_term[2],
        ];

        // Augmented Proportional Navigation bias term: + (N / 2) * a_T_perp
        if self.use_apn {
            let at_along = dot3(self.target_accel, u_los);
            let at_perp = [
                self.target_accel[0] - at_along * u_los[0],
                self.target_accel[1] - at_along * u_los[1],
                self.target_accel[2] - at_along * u_los[2],
            ];
            let apn_gain = 0.5 * self.navigation_constant;
            a_cmd[0] += apn_gain * at_perp[0];
            a_cmd[1] += apn_gain * at_perp[1];
            a_cmd[2] += apn_gain * at_perp[2];
        }

        // Saturate commanded acceleration magnitude cleanly
        let a_mag = norm3(a_cmd);
        if a_mag > self.max_accel_cmd {
            let s = self.max_accel_cmd / a_mag;
            a_cmd[0] *= s;
            a_cmd[1] *= s;
            a_cmd[2] *= s;
        }

        self.last_accel_cmd = a_cmd;
        a_cmd
    }

    /// Backward-compatible wrapper mapping 3D APN acceleration to pitch/yaw/roll fin deflections [rad].
    pub fn compute_command(
        &mut self,
        x: f64,
        y: f64,
        z: f64,
        vx: f64,
        vy: f64,
        vz: f64,
    ) -> (f64, f64, f64) {
        let a_cmd = self.compute_acceleration_command(x, y, z, vx, vy, vz);
        let speed = norm3([vx, vy, vz]).max(10.0);

        // Scale commanded lateral acceleration into normalized control surface deflections
        let gain = 1.0 / (speed * 0.8 + 20.0);
        let pitch_cmd = clamp_f64(a_cmd[2] * gain, -self.max_fin_deflection, self.max_fin_deflection);
        let yaw_cmd = clamp_f64(a_cmd[1] * gain, -self.max_fin_deflection, self.max_fin_deflection);
        let roll_cmd = 0.0;

        (pitch_cmd, yaw_cmd, roll_cmd)
    }
}
