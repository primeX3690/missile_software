//! Circular Loiter Holding Pattern & Descent Angle Control Guidance (DACG).
//! Strictly `no_std` compatible with zero heap allocations.

use crate::math;
use core::f64::consts::PI;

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum LoiterPhase {
    HoldingOrbit = 0,
    DescentTransition = 1,
    VerticalTerminal = 2,
}

/// Manages a circular holding pattern at constant altitude followed by a smooth
/// Descent Angle Control Guidance (DACG) pitch-over into a vertical 90-degree descent.
#[derive(Clone, Copy, Debug)]
pub struct LoiterPattern {
    center_x: f64,
    center_y: f64,
    loiter_altitude: f64,
    radius: f64,
    angle: f64,
    angular_speed: f64,
    elapsed_loiter_s: f64,
    hold_duration_s: f64,
    transition_duration_s: f64,
    target_descent_angle_rad: f64, // -PI/2 for vertical straight-down descent
    current_pitch_cmd_rad: f64,
    phase: LoiterPhase,
}

impl LoiterPattern {
    pub const fn new(cx: f64, cy: f64, r: f64) -> Self {
        Self {
            center_x: cx,
            center_y: cy,
            loiter_altitude: 500.0,
            radius: if r > 1.0 { r } else { 1.0 },
            angle: 0.0,
            angular_speed: 0.25,
            elapsed_loiter_s: 0.0,
            hold_duration_s: 60.0,
            transition_duration_s: 6.0,
            target_descent_angle_rad: -PI * 0.5, // -90 deg vertical descent
            current_pitch_cmd_rad: 0.0,
            phase: LoiterPhase::HoldingOrbit,
        }
    }

    pub fn configure_profile(
        &mut self,
        loiter_altitude_m: f64,
        hold_duration_s: f64,
        transition_duration_s: f64,
        angular_speed_rad_s: f64,
    ) {
        self.loiter_altitude = loiter_altitude_m;
        self.hold_duration_s = hold_duration_s.max(0.0);
        self.transition_duration_s = transition_duration_s.max(0.5);
        self.angular_speed = angular_speed_rad_s;
    }

    pub fn phase(&self) -> LoiterPhase {
        self.phase
    }

    pub fn current_pitch_command_rad(&self) -> f64 {
        self.current_pitch_cmd_rad
    }

    pub fn compute_loiter_waypoint(&mut self, _current_x: f64, _current_y: f64, dt: f64) -> (f64, f64) {
        if dt > 0.0 {
            self.angle += self.angular_speed * dt;
            if self.angle >= 2.0 * PI {
                self.angle -= 2.0 * PI;
            }
        }
        let target_x = self.center_x + self.radius * math::cos(self.angle);
        let target_y = self.center_y + self.radius * math::sin(self.angle);
        (target_x, target_y)
    }

    /// Compute full DACG guidance reference: (target_pos [x,y,z], desired_pitch_rad, vertical_accel_cmd).
    /// Smoothly blends from level circular orbit (0 deg) through an S-curve cosine profile
    /// into a vertical terminal descent (-90 deg).
    pub fn compute_dacg_reference(
        &mut self,
        current_x: f64,
        current_y: f64,
        current_z: f64,
        current_pitch_rad: f64,
        dt: f64,
    ) -> ([f64; 3], f64, f64) {
        if dt > 0.0 {
            self.elapsed_loiter_s += dt;
        }

        if self.elapsed_loiter_s < self.hold_duration_s {
            self.phase = LoiterPhase::HoldingOrbit;
            let (wx, wy) = self.compute_loiter_waypoint(current_x, current_y, dt);
            let alt_err = self.loiter_altitude - current_z;
            let vz_cmd = clamp_f64(0.8 * alt_err, -15.0, 15.0);
            self.current_pitch_cmd_rad = clamp_f64(vz_cmd * 0.01, -0.15, 0.15);
            return ([wx, wy, self.loiter_altitude], self.current_pitch_cmd_rad, 2.5 * alt_err);
        }

        let t_trans = self.elapsed_loiter_s - self.hold_duration_s;
        if t_trans < self.transition_duration_s {
            self.phase = LoiterPhase::DescentTransition;
            // Smooth raised-cosine blend 0 -> 1 over transition duration
            let u = clamp_f64(t_trans / self.transition_duration_s, 0.0, 1.0);
            let blend = 0.5 * (1.0 - math::cos(PI * u));
            let desired_pitch = blend * self.target_descent_angle_rad;
            self.current_pitch_cmd_rad = desired_pitch;

            let tx = current_x + (self.center_x - current_x) * blend;
            let ty = current_y + (self.center_y - current_y) * blend;
            let tz = self.loiter_altitude * (1.0 - blend);
            let pitch_err = desired_pitch - current_pitch_rad;
            let az_cmd = clamp_f64(-9.80665 * blend + 12.0 * pitch_err, -60.0, 60.0);
            return ([tx, ty, tz], desired_pitch, az_cmd);
        }

        // Vertical terminal descent phase (-90 deg nose-down / recovery corridor)
        self.phase = LoiterPhase::VerticalTerminal;
        self.current_pitch_cmd_rad = self.target_descent_angle_rad;
        let pitch_err = self.target_descent_angle_rad - current_pitch_rad;
        let az_cmd = clamp_f64(18.0 * pitch_err, -80.0, 80.0);
        ([self.center_x, self.center_y, 0.0], self.target_descent_angle_rad, az_cmd)
    }

    /// Check if the vehicle is inside the valid descent corridor for interlock gate (c).
    pub fn is_in_descent_corridor(&self, x: f64, y: f64, z: f64, max_corridor_radius: f64) -> bool {
        let dx = x - self.center_x;
        let dy = y - self.center_y;
        let dist_horiz = math::sqrt(dx * dx + dy * dy);
        dist_horiz <= max_corridor_radius && z >= 0.0 && z <= (self.loiter_altitude + 200.0)
    }
}
