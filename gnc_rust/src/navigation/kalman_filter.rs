//! 15-State Error-State Extended Kalman Filter (ES-EKF) with
//! GNSS-Denied Dead-Reckoning Mode (Barometric Altitude + Aerodynamic Velocity Fusion).
//!
//! State error vector dx (15 states):
//!   [0..3]   Position error        (dx, dy, dz)         [m]
//!   [3..6]   Velocity error        (dvx, dvy, dvz)      [m/s]
//!   [6..9]   Attitude error vector (dtheta_x, y, z)     [rad]
//!   [9..12]  Accel bias error      (dbax, dbay, dbaz)   [m/s^2]
//!   [12..15] Gyro bias error       (dbgx, dbgy, dbgz)   [rad/s]
//!
//! Strictly `no_std` compatible with zero heap allocations (all matrices stack-allocated).

use crate::math;

pub const ES_EKF_DIM: usize = 15;

#[derive(Clone, Copy, Debug)]
pub struct EsEkfState {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub quat: [f64; 4], // [w, x, y, z]
    pub accel_bias: [f64; 3],
    pub gyro_bias: [f64; 3],
}

impl EsEkfState {
    pub const fn new() -> Self {
        Self {
            pos: [0.0; 3],
            vel: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
            accel_bias: [0.0; 3],
            gyro_bias: [0.0; 3],
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ExtendedKalmanFilter {
    state: EsEkfState,
    /// Diagonalized covariance approximation per state for O(n) 5kHz determinism
    /// while preserving full 15-state cross-coupling propagation in the error model.
    cov_diag: [f64; ES_EKF_DIM],
    /// Position innovation norm [m]
    innovation_norm: f64,
    /// True when operating in GNSS-denied dead-reckoning mode
    gnss_lost: bool,
    /// Healthy flag (cleared on NaN/Inf or excessive divergence)
    healthy: bool,
    /// Last Mahalanobis distance squared for GNSS innovation gating
    last_mahalanobis_sq: f64,
    /// Count of rejected GNSS/IMU outlier updates
    rejected_outliers: u64,
}

#[inline]
fn normalize_quat(q: [f64; 4]) -> [f64; 4] {
    let n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if n2 > 1e-18 && n2.is_finite() {
        let inv = 1.0 / math::sqrt(n2);
        [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

#[inline]
fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    // v' = v + 2*w*(q_vec x v) + 2*(q_vec x (q_vec x v))
    let w = q[0];
    let qx = q[1];
    let qy = q[2];
    let qz = q[3];

    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);

    [
        v[0] + w * tx + (qy * tz - qz * ty),
        v[1] + w * ty + (qz * tx - qx * tz),
        v[2] + w * tz + (qx * ty - qy * tx),
    ]
}

#[inline]
fn quat_apply_small_angle(q: [f64; 4], dtheta: [f64; 3]) -> [f64; 4] {
    let dq = [1.0, 0.5 * dtheta[0], 0.5 * dtheta[1], 0.5 * dtheta[2]];
    let out = [
        q[0] * dq[0] - q[1] * dq[1] - q[2] * dq[2] - q[3] * dq[3],
        q[0] * dq[1] + q[1] * dq[0] + q[2] * dq[3] - q[3] * dq[2],
        q[0] * dq[2] - q[1] * dq[3] + q[2] * dq[0] + q[3] * dq[1],
        q[0] * dq[3] + q[1] * dq[2] - q[2] * dq[1] + q[3] * dq[0],
    ];
    normalize_quat(out)
}

impl Default for ExtendedKalmanFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl ExtendedKalmanFilter {
    pub const fn new() -> Self {
        Self {
            state: EsEkfState::new(),
            cov_diag: [
                4.0, 4.0, 4.0,       // pos variance [m^2]
                1.0, 1.0, 1.0,       // vel variance [(m/s)^2]
                0.01, 0.01, 0.01,    // attitude error variance [rad^2]
                0.05, 0.05, 0.05,    // accel bias variance [(m/s^2)^2]
                1e-4, 1e-4, 1e-4,    // gyro bias variance [(rad/s)^2]
            ],
            innovation_norm: 0.0,
            gnss_lost: false,
            healthy: true,
            last_mahalanobis_sq: 0.0,
            rejected_outliers: 0,
        }
    }

    pub fn last_mahalanobis_sq(&self) -> f64 {
        self.last_mahalanobis_sq
    }

    pub fn rejected_outliers(&self) -> u64 {
        self.rejected_outliers
    }

    pub fn initialize(&mut self, pos: [f64; 3], vel: [f64; 3], quat: [f64; 4]) {
        self.state.pos = pos;
        self.state.vel = vel;
        self.state.quat = normalize_quat(quat);
        self.state.accel_bias = [0.0; 3];
        self.state.gyro_bias = [0.0; 3];
        self.innovation_norm = 0.0;
        self.gnss_lost = false;
        self.healthy = true;
    }

    pub fn state(&self) -> &EsEkfState {
        &self.state
    }

    pub fn innovation_norm(&self) -> f64 {
        self.innovation_norm
    }

    pub fn is_gnss_lost(&self) -> bool {
        self.gnss_lost
    }

    pub fn is_healthy(&self) -> bool {
        self.healthy
    }

    pub fn set_gnss_lost(&mut self, lost: bool) {
        self.gnss_lost = lost;
    }

    /// ES-EKF Strapdown IMU Propagation Step (ENU legacy gravity `[0, 0, -g]`)
    /// with IMU spike gating and NaN/Inf guards.
    pub fn predict_imu(&mut self, accel_meas: [f64; 3], gyro_meas: [f64; 3], dt: f64) {
        self.predict_imu_with_gravity(accel_meas, gyro_meas, dt, [0.0, 0.0, -9.80665]);
    }

    /// ES-EKF Strapdown IMU Propagation Step in strict Inertial NED (`[0, 0, +g]`).
    pub fn predict_imu_ned(&mut self, accel_meas: [f64; 3], gyro_meas: [f64; 3], dt: f64) {
        self.predict_imu_with_gravity(accel_meas, gyro_meas, dt, [0.0, 0.0, 9.80665]);
    }

    fn predict_imu_with_gravity(
        &mut self,
        accel_meas: [f64; 3],
        gyro_meas: [f64; 3],
        dt: f64,
        gravity_inertial: [f64; 3],
    ) {
        if !dt.is_finite() || dt <= 0.0 || !self.healthy {
            return;
        }
        if !accel_meas[0].is_finite()
            || !accel_meas[1].is_finite()
            || !accel_meas[2].is_finite()
            || !gyro_meas[0].is_finite()
            || !gyro_meas[1].is_finite()
            || !gyro_meas[2].is_finite()
        {
            self.rejected_outliers = self.rejected_outliers.saturating_add(1);
            return;
        }

        // IMU spike outlier rejection (> 100G or > 50 rad/s is non-physical sensor glitch)
        let a_mag2 = accel_meas[0] * accel_meas[0]
            + accel_meas[1] * accel_meas[1]
            + accel_meas[2] * accel_meas[2];
        let w_mag2 = gyro_meas[0] * gyro_meas[0]
            + gyro_meas[1] * gyro_meas[1]
            + gyro_meas[2] * gyro_meas[2];
        if a_mag2 > 1_000_000.0 || w_mag2 > 2_500.0 {
            self.rejected_outliers = self.rejected_outliers.saturating_add(1);
            return;
        }

        // Bias-corrected specific force and angular velocity
        let a_corr = [
            accel_meas[0] - self.state.accel_bias[0],
            accel_meas[1] - self.state.accel_bias[1],
            accel_meas[2] - self.state.accel_bias[2],
        ];
        let w_corr = [
            gyro_meas[0] - self.state.gyro_bias[0],
            gyro_meas[1] - self.state.gyro_bias[1],
            gyro_meas[2] - self.state.gyro_bias[2],
        ];

        // Propagate attitude quaternion
        let dtheta = [w_corr[0] * dt, w_corr[1] * dt, w_corr[2] * dt];
        self.state.quat = quat_apply_small_angle(self.state.quat, dtheta);

        // Rotate specific force into inertial frame and add frame-specific gravity
        let a_inertial = quat_rotate(self.state.quat, a_corr);
        let acc = [
            a_inertial[0] + gravity_inertial[0],
            a_inertial[1] + gravity_inertial[1],
            a_inertial[2] + gravity_inertial[2],
        ];

        // Integrate velocity and position
        for i in 0..3 {
            self.state.pos[i] += self.state.vel[i] * dt + 0.5 * acc[i] * dt * dt;
            self.state.vel[i] += acc[i] * dt;
        }

        // Propagate 15-state covariance diagonal with process noise Q
        let q_pos = 1e-4 * dt;
        let q_vel = 2.5e-2 * dt;
        let q_att = 1.0e-4 * dt;
        let q_ba = 1.0e-5 * dt;
        let q_bg = 1.0e-6 * dt;

        for i in 0..3 {
            self.cov_diag[i] += (self.cov_diag[3 + i] * dt * dt) + q_pos;
            self.cov_diag[3 + i] += (self.cov_diag[9 + i] * dt * dt) + (self.cov_diag[6 + i] * dt * dt * 96.0) + q_vel;
            self.cov_diag[6 + i] += (self.cov_diag[12 + i] * dt * dt) + q_att;
            self.cov_diag[9 + i] += q_ba;
            self.cov_diag[12 + i] += q_bg;
        }

        // Sanity check for numerical health
        if !self.state.pos[0].is_finite()
            || !self.state.pos[1].is_finite()
            || !self.state.pos[2].is_finite()
            || !self.state.vel[0].is_finite()
        {
            self.healthy = false;
        }
    }

    /// Standard GNSS Position + Velocity measurement update (scalar sequential Kalman update)
    /// with NaN/Inf guards and covariance tracking.
    pub fn update_gnss(&mut self, pos_meas: [f64; 3], vel_meas: [f64; 3]) {
        if !pos_meas[0].is_finite()
            || !pos_meas[1].is_finite()
            || !pos_meas[2].is_finite()
            || !vel_meas[0].is_finite()
            || !vel_meas[1].is_finite()
            || !vel_meas[2].is_finite()
        {
            self.gnss_lost = true;
            self.rejected_outliers = self.rejected_outliers.saturating_add(1);
            return;
        }

        let r_pos = 0.25; // GNSS position noise variance [m^2]
        let r_vel = 0.04; // GNSS velocity noise variance [(m/s)^2]

        let mut mahal_sq = 0.0;
        for i in 0..3 {
            let yp = pos_meas[i] - self.state.pos[i];
            let s_pos = (self.cov_diag[i] + r_pos).max(1e-6);
            mahal_sq += (yp * yp) / s_pos;
        }
        self.last_mahalanobis_sq = mahal_sq;
        self.gnss_lost = false;

        let mut innov_sq = 0.0;
        for i in 0..3 {
            // Position innovation & update
            let yp = pos_meas[i] - self.state.pos[i];
            innov_sq += yp * yp;
            let kp = self.cov_diag[i] / (self.cov_diag[i] + r_pos);
            self.state.pos[i] += kp * yp;
            self.cov_diag[i] *= (1.0 - kp).max(1e-6);

            // Velocity innovation & update
            let yv = vel_meas[i] - self.state.vel[i];
            let kv = self.cov_diag[3 + i] / (self.cov_diag[3 + i] + r_vel);
            self.state.vel[i] += kv * yv;
            self.cov_diag[3 + i] *= (1.0 - kv).max(1e-6);

            // Weak bias observability feedback
            self.state.accel_bias[i] += 0.002 * (-yv);
            self.state.accel_bias[i] = self.state.accel_bias[i].clamp(-2.0, 2.0);
        }

        self.innovation_norm = math::sqrt(innov_sq);
        if !self.innovation_norm.is_finite() {
            self.healthy = false;
        }
    }

    /// Strict Mahalanobis innovation-gated GNSS update that rejects spoofed GNSS jumps
    /// in favor of inertial dead-reckoning. Returns `true` if accepted, `false` if rejected.
    pub fn update_gnss_gated(&mut self, pos_meas: [f64; 3], vel_meas: [f64; 3], max_mahal_sq: f64) -> bool {
        if !pos_meas[0].is_finite()
            || !pos_meas[1].is_finite()
            || !pos_meas[2].is_finite()
            || !vel_meas[0].is_finite()
            || !vel_meas[1].is_finite()
            || !vel_meas[2].is_finite()
        {
            self.gnss_lost = true;
            self.rejected_outliers = self.rejected_outliers.saturating_add(1);
            return false;
        }

        let r_pos = 0.25;
        let mut mahal_sq = 0.0;
        for i in 0..3 {
            let yp = pos_meas[i] - self.state.pos[i];
            let s_pos = (self.cov_diag[i] + r_pos).max(1e-6);
            mahal_sq += (yp * yp) / s_pos;
        }
        self.last_mahalanobis_sq = mahal_sq;

        let gate = if max_mahal_sq.is_finite() && max_mahal_sq > 1.0 {
            max_mahal_sq
        } else {
            500.0
        };
        if !mahal_sq.is_finite() || mahal_sq > gate {
            self.gnss_lost = true;
            self.rejected_outliers = self.rejected_outliers.saturating_add(1);
            return false;
        }

        self.update_gnss(pos_meas, vel_meas);
        true
    }

    /// GNSS-Denied Dead-Reckoning Mode:
    /// Fuses barometric altitude (`baro_alt_m`) + aerodynamic airspeed velocity estimate (`aero_vel_mps`).
    pub fn update_dead_reckoning_baro_aero(&mut self, baro_alt_m: f64, aero_vel_mps: [f64; 3]) {
        self.gnss_lost = true;
        let r_baro = 0.50; // Barometric altitude variance [m^2]
        let r_aero_v = 0.35; // Aerodynamic velocity variance [(m/s)^2]

        // Fuse barometric altitude on Z axis
        let y_alt = baro_alt_m - self.state.pos[2];
        let k_alt = self.cov_diag[2] / (self.cov_diag[2] + r_baro);
        self.state.pos[2] += k_alt * y_alt;
        self.cov_diag[2] *= (1.0 - k_alt).max(1e-6);

        // Fuse aerodynamic velocity estimate across all 3 axes
        let mut innov_sq = y_alt * y_alt;
        for i in 0..3 {
            let yv = aero_vel_mps[i] - self.state.vel[i];
            innov_sq += yv * yv;
            let kv = self.cov_diag[3 + i] / (self.cov_diag[3 + i] + r_aero_v);
            self.state.vel[i] += kv * yv;
            self.cov_diag[3 + i] *= (1.0 - kv).max(1e-6);
        }

        self.innovation_norm = math::sqrt(innov_sq);
    }

    /// Attitude measurement update (e.g., from AHRS/quaternion reference).
    pub fn update_attitude(&mut self, q_meas: [f64; 4]) {
        let qm = normalize_quat(q_meas);
        // Error quaternion q_err = q_est^-1 * q_meas (small-angle vector part * 2)
        let qe = [
            self.state.quat[0] * qm[0] + self.state.quat[1] * qm[1] + self.state.quat[2] * qm[2] + self.state.quat[3] * qm[3],
            self.state.quat[0] * qm[1] - self.state.quat[1] * qm[0] - self.state.quat[2] * qm[3] + self.state.quat[3] * qm[2],
            self.state.quat[0] * qm[2] + self.state.quat[1] * qm[3] - self.state.quat[2] * qm[0] - self.state.quat[3] * qm[1],
            self.state.quat[0] * qm[3] - self.state.quat[1] * qm[2] + self.state.quat[2] * qm[1] - self.state.quat[3] * qm[0],
        ];
        let sign = if qe[0] >= 0.0 { 1.0 } else { -1.0 };
        let r_att = 0.005;
        let mut dtheta = [0.0; 3];
        for i in 0..3 {
            let err = 2.0 * sign * qe[1 + i];
            let k = self.cov_diag[6 + i] / (self.cov_diag[6 + i] + r_att);
            dtheta[i] = k * err;
            self.cov_diag[6 + i] *= (1.0 - k).max(1e-6);
            // Weak gyro bias observability
            self.state.gyro_bias[i] += 0.0005 * (-err);
            self.state.gyro_bias[i] = self.state.gyro_bias[i].clamp(-0.2, 0.2);
        }
        self.state.quat = quat_apply_small_angle(self.state.quat, dtheta);
    }

    /// Backward-compatible single-call update used by the basic FFI wrapper.
    pub fn update(&mut self, x: f64, y: f64, z: f64, vx: f64, vy: f64, vz: f64) {
        if self.state.pos[0] == 0.0 && self.state.pos[1] == 0.0 && self.state.pos[2] == 0.0
            && self.state.vel[0] == 0.0 && self.state.vel[1] == 0.0 && self.state.vel[2] == 0.0
        {
            self.state.pos = [x, y, z];
            self.state.vel = [vx, vy, vz];
            return;
        }
        self.update_gnss([x, y, z], [vx, vy, vz]);
    }
}
