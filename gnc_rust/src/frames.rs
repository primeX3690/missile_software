//! Strict aerospace coordinate frames (Inertial NED & Body FRD) and
//! singularity-free quaternion attitude utilities.
//!
//! Frame conventions enforced across this crate:
//! - Inertial NED: +X North, +Y East, +Z Down, gravity = [0, 0, +9.80665] m/s^2.
//! - Body FRD:     +X Forward (nose), +Y Right (starboard), +Z Down (belly).
//! - Euler ZYX:    roll (phi, +right wing down), pitch (theta, +nose up), yaw (psi, +nose right).
//!
//! Strictly `#![no_std]` compatible with zero heap allocations and explicit
//! zero-division / NaN / Infinity / gimbal-lock guards.

use crate::math;

pub const GRAVITY_MPS2: f64 = 9.80665;
pub const GRAVITY_NED: [f64; 3] = [0.0, 0.0, GRAVITY_MPS2];
pub const GRAVITY_ENU: [f64; 3] = [0.0, 0.0, -GRAVITY_MPS2];
const QUAT_EPS: f64 = 1e-12;
const GIMBAL_SINP_LIMIT: f64 = 0.999999; // ~89.92 deg

#[inline]
pub fn is_finite_vec3(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline]
pub fn is_finite_quat(q: [f64; 4]) -> bool {
    q[0].is_finite() && q[1].is_finite() && q[2].is_finite() && q[3].is_finite()
}

#[inline]
pub fn sanitize_f64(v: f64, fallback: f64) -> f64 {
    if v.is_finite() { v } else { fallback }
}

#[inline]
pub fn clamp_f64(v: f64, lo: f64, hi: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[inline]
pub fn safe_div(num: f64, den: f64, min_abs_den: f64, fallback: f64) -> f64 {
    if !num.is_finite() || !den.is_finite() || den.abs() < min_abs_den {
        return fallback;
    }
    let out = num / den;
    if out.is_finite() { out } else { fallback }
}

/// Convert a 3D vector from ENU (+X East, +Y North, +Z Up) to NED (+X North, +Y East, +Z Down).
#[inline]
pub fn enu_to_ned_vec(v_enu: [f64; 3]) -> [f64; 3] {
    if !is_finite_vec3(v_enu) {
        return [0.0, 0.0, 0.0];
    }
    [v_enu[1], v_enu[0], -v_enu[2]]
}

/// Convert a 3D vector from NED (+X North, +Y East, +Z Down) to ENU (+X East, +Y North, +Z Up).
/// Note: the transformation is an involution (its own inverse).
#[inline]
pub fn ned_to_enu_vec(v_ned: [f64; 3]) -> [f64; 3] {
    enu_to_ned_vec(v_ned)
}

/// Normalize a quaternion `[w, x, y, z]`, returning identity on degenerate/NaN/Inf input.
#[inline]
pub fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    if !is_finite_quat(q) {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if !n2.is_finite() || n2 <= QUAT_EPS * QUAT_EPS {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let inv = 1.0 / math::sqrt(n2);
    if !inv.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv]
}

/// Quaternion conjugate (inverse for unit quaternions).
#[inline]
pub fn quat_conj(q: [f64; 4]) -> [f64; 4] {
    let u = quat_normalize(q);
    [u[0], -u[1], -u[2], -u[3]]
}

/// Hamilton product `a * b` for quaternions `[w, x, y, z]`.
#[inline]
pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    if !is_finite_quat(a) || !is_finite_quat(b) {
        return [1.0, 0.0, 0.0, 0.0];
    }
    quat_normalize([
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ])
}

/// Rotate vector `v` by unit quaternion `q` (body -> inertial if `q` is `q_b2i`).
#[inline]
pub fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    if !is_finite_vec3(v) {
        return [0.0, 0.0, 0.0];
    }
    let u = quat_normalize(q);
    let w = u[0];
    let qx = u[1];
    let qy = u[2];
    let qz = u[3];

    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);

    let out = [
        v[0] + w * tx + (qy * tz - qz * ty),
        v[1] + w * ty + (qz * tx - qx * tz),
        v[2] + w * tz + (qx * ty - qy * tx),
    ];
    if is_finite_vec3(out) { out } else { [0.0, 0.0, 0.0] }
}

/// Exact exponential-map quaternion integration for body angular increment `dtheta = omega * dt`.
/// Singularity-free at all attitudes including +/-90 deg vertical pitch.
#[inline]
pub fn quat_integrate_exp(q: [f64; 4], omega_body: [f64; 3], dt: f64) -> [f64; 4] {
    if !is_finite_vec3(omega_body) || !dt.is_finite() || dt <= 0.0 {
        return quat_normalize(q);
    }
    let dx = omega_body[0] * dt;
    let dy = omega_body[1] * dt;
    let dz = omega_body[2] * dt;
    let angle = math::sqrt(dx * dx + dy * dy + dz * dz);
    let dq = if angle < 1e-8 {
        [1.0, 0.5 * dx, 0.5 * dy, 0.5 * dz]
    } else {
        let half = 0.5 * angle;
        let s = math::sin(half) / angle;
        [math::cos(half), dx * s, dy * s, dz * s]
    };
    quat_mul(q, dq)
}

/// Convert ZYX Euler angles (roll, pitch, yaw) [rad] to unit quaternion `[w, x, y, z]`.
/// Strictly follows right-handed NED/FRD sign conventions.
#[inline]
pub fn euler_zyx_to_quat(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
    let r = sanitize_f64(roll, 0.0) * 0.5;
    let p = sanitize_f64(pitch, 0.0) * 0.5;
    let y = sanitize_f64(yaw, 0.0) * 0.5;
    let (sr, cr) = math::sin_cos(r);
    let (sp, cp) = math::sin_cos(p);
    let (sy, cy) = math::sin_cos(y);

    quat_normalize([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])
}

/// Convert unit quaternion `[w, x, y, z]` to ZYX Euler angles `(roll, pitch, yaw)` [rad]
/// with explicit gimbal-lock handling at +/-90 deg vertical pitch.
#[inline]
pub fn quat_to_euler_zyx(q_in: [f64; 4]) -> (f64, f64, f64) {
    let q = quat_normalize(q_in);
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let sinp = 2.0 * (w * y - z * x);

    if sinp >= GIMBAL_SINP_LIMIT {
        // +90 deg nose-up gimbal lock: set roll = 0, absorb twist into yaw
        let yaw = 2.0 * math::atan2(x, w);
        return (0.0, core::f64::consts::FRAC_PI_2, yaw);
    }
    if sinp <= -GIMBAL_SINP_LIMIT {
        // -90 deg nose-down gimbal lock: set roll = 0, absorb twist into yaw
        let yaw = -2.0 * math::atan2(x, w);
        return (0.0, -core::f64::consts::FRAC_PI_2, yaw);
    }

    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = math::atan2(sinr_cosp, cosr_cosp);
    let pitch = math::asin(sinp);
    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = math::atan2(siny_cosp, cosy_cosp);

    (
        sanitize_f64(roll, 0.0),
        sanitize_f64(pitch, 0.0),
        sanitize_f64(yaw, 0.0),
    )
}

/// Safe 3x3 matrix inversion with explicit determinant guard (returns `None` if singular).
pub fn invert_mat3(m: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let out = [
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det,
        ],
    ];
    for row in &out {
        if !is_finite_vec3(*row) {
            return None;
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enu_ned_involution_and_gravity_sign() {
        let v_enu = [10.0, 25.0, 100.0];
        let v_ned = enu_to_ned_vec(v_enu);
        assert_eq!(v_ned, [25.0, 10.0, -100.0]);
        assert_eq!(ned_to_enu_vec(v_ned), v_enu);
        assert!(GRAVITY_NED[2] > 0.0);
        assert!(GRAVITY_ENU[2] < 0.0);
    }

    #[test]
    fn gimbal_lock_90_deg_pitch_is_finite_and_exact() {
        let q_up = euler_zyx_to_quat(0.3, core::f64::consts::FRAC_PI_2, -0.4);
        let (r, p, y) = quat_to_euler_zyx(q_up);
        assert!(r.is_finite() && p.is_finite() && y.is_finite());
        assert!((p - core::f64::consts::FRAC_PI_2).abs() < 1e-6);

        let q_down = euler_zyx_to_quat(-0.2, -core::f64::consts::FRAC_PI_2, 0.5);
        let (r2, p2, y2) = quat_to_euler_zyx(q_down);
        assert!(r2.is_finite() && p2.is_finite() && y2.is_finite());
        assert!((p2 + core::f64::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn nan_inf_and_singular_matrix_guards() {
        assert_eq!(quat_normalize([f64::NAN, 0.0, 0.0, 0.0]), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(quat_normalize([0.0, 0.0, 0.0, 0.0]), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(safe_div(1.0, 0.0, 1e-9, -1.0), -1.0);
        assert!(invert_mat3([[1.0, 0.0, 0.0]; 3]).is_none());
        let inv = invert_mat3([[2.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 5.0]]);
        assert!(inv.is_some());
    }
}
