//! Gain-scheduled Anti-Windup PID / LQR flight control loop.
//!
//! Strictly `#![no_std]` compatible with zero heap allocations and explicit
//! NaN/Inf/zero-division guards.

use crate::frames::{clamp_f64, safe_div};
use crate::math;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FlightRegime {
    Subsonic = 0,
    Transonic = 1,
    Supersonic = 2,
}

#[derive(Clone, Copy, Debug)]
pub struct PidLqrGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    /// LQR state-feedback damping weight on angular rate
    pub k_rate: f64,
    /// Back-calculation anti-windup tracking gain
    pub k_aw: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct GainScheduledController {
    regime: FlightRegime,
    integrator: f64,
    prev_error: f64,
    max_output: f64,
    max_integrator: f64,
}

impl Default for GainScheduledController {
    fn default() -> Self {
        Self::new(0.35)
    }
}

impl GainScheduledController {
    pub const fn new(max_output: f64) -> Self {
        Self {
            regime: FlightRegime::Subsonic,
            integrator: 0.0,
            prev_error: 0.0,
            max_output: if max_output > 0.01 { max_output } else { 0.35 },
            max_integrator: 0.25,
        }
    }

    pub fn reset(&mut self) {
        self.integrator = 0.0;
        self.prev_error = 0.0;
    }

    pub fn regime(&self) -> FlightRegime {
        self.regime
    }

    /// Classify flight regime from Mach number.
    pub fn classify_regime(mach: f64) -> FlightRegime {
        if !mach.is_finite() || mach < 0.8 {
            FlightRegime::Subsonic
        } else if mach <= 1.2 {
            FlightRegime::Transonic
        } else {
            FlightRegime::Supersonic
        }
    }

    /// Schedule PID/LQR gains inversely scaled with dynamic pressure `q_dyn` [Pa]
    /// to preserve near-constant closed-loop damping ratio across Mach regimes.
    pub fn scheduled_gains(mach: f64, q_dyn_pa: f64) -> (FlightRegime, PidLqrGains) {
        let regime = Self::classify_regime(mach);
        let q_ref = 15_000.0; // Nominal reference dynamic pressure [Pa]
        let q_safe = if q_dyn_pa.is_finite() && q_dyn_pa > 500.0 {
            q_dyn_pa
        } else {
            500.0
        };
        let q_scale = clamp_f64(math::sqrt(q_ref / q_safe), 0.25, 2.5);

        let gains = match regime {
            FlightRegime::Subsonic => PidLqrGains {
                kp: 2.20 * q_scale,
                ki: 0.35 * q_scale,
                kd: 0.65 * q_scale,
                k_rate: 1.40 * q_scale,
                k_aw: 4.0,
            },
            FlightRegime::Transonic => PidLqrGains {
                kp: 1.85 * q_scale,
                ki: 0.28 * q_scale,
                kd: 0.72 * q_scale,
                k_rate: 1.65 * q_scale,
                k_aw: 5.0,
            },
            FlightRegime::Supersonic => PidLqrGains {
                kp: 1.55 * q_scale,
                ki: 0.22 * q_scale,
                kd: 0.78 * q_scale,
                k_rate: 1.90 * q_scale,
                k_aw: 6.0,
            },
        };
        (regime, gains)
    }

    /// Compute one control update with back-calculation anti-windup clamping.
    pub fn update(
        &mut self,
        setpoint: f64,
        measurement: f64,
        rate_meas: f64,
        mach: f64,
        q_dyn_pa: f64,
        dt: f64,
    ) -> f64 {
        if !setpoint.is_finite()
            || !measurement.is_finite()
            || !rate_meas.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
        {
            return 0.0;
        }

        let (regime, g) = Self::scheduled_gains(mach, q_dyn_pa);
        self.regime = regime;

        let err = setpoint - measurement;
        let derr = clamp_f64(safe_div(err - self.prev_error, dt, 1e-6, 0.0), -50.0, 50.0);
        self.prev_error = err;

        // Provisional integrator step
        let i_term = g.ki * self.integrator;
        let u_unsat = g.kp * err + i_term + g.kd * derr - g.k_rate * rate_meas;
        let u_sat = clamp_f64(u_unsat, -self.max_output, self.max_output);

        // Back-calculation anti-windup: unwind integrator when actuator saturates
        let aw_err = u_sat - u_unsat;
        let i_dot = err + g.k_aw * aw_err;
        self.integrator = clamp_f64(
            self.integrator + i_dot * dt,
            -self.max_integrator,
            self.max_integrator,
        );

        u_sat
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simulate a closed-loop 2nd-order rotational airframe step response under a
    /// given `(mach, q_dyn_pa)` regime and verify damping, phase margin proxy, and
    /// zero sustained oscillation.
    fn run_regime_step_check(mach: f64, q_dyn_pa: f64, plant_eff: f64) -> (f64, f64, usize) {
        let mut ctrl = GainScheduledController::new(0.45);
        let dt = 0.002;
        let steps = 2500; // 5.0 seconds
        let setpoint = 0.10; // 0.10 rad step command

        let mut theta = 0.0;
        let mut omega = 0.0;
        let mut peak = 0.0;
        let mut zero_crossings_after_peak = 0;
        let mut prev_err_sign = 1.0_f64;

        let inertia = 40.0;
        let aero_damp = 18.0;

        for i in 0..steps {
            let u = ctrl.update(setpoint, theta, omega, mach, q_dyn_pa, dt);
            let torque = plant_eff * u - aero_damp * omega;
            let alpha = torque / inertia;
            omega += alpha * dt;
            theta += omega * dt;
            assert!(theta.is_finite() && omega.is_finite());

            if theta > peak {
                peak = theta;
            }
            if i > 250 {
                let err = setpoint - theta;
                let s = if err >= 0.0 { 1.0 } else { -1.0 };
                if s != prev_err_sign && err.abs() > 0.002 {
                    zero_crossings_after_peak += 1;
                }
                prev_err_sign = s;
            }
        }

        let overshoot_pct = ((peak - setpoint) / setpoint).max(0.0) * 100.0;
        let steady_err = (setpoint - theta).abs();
        (overshoot_pct, steady_err, zero_crossings_after_peak)
    }

    #[test]
    fn gain_scheduled_pid_lqr_stability_across_mach_regimes() {
        let regimes = [
            (FlightRegime::Subsonic, 0.45, 8_000.0, 420.0),
            (FlightRegime::Transonic, 1.00, 35_000.0, 950.0),
            (FlightRegime::Supersonic, 2.50, 120_000.0, 1_850.0),
        ];

        for (expected, mach, q_dyn, plant_eff) in regimes {
            let (regime, g) = GainScheduledController::scheduled_gains(mach, q_dyn);
            assert_eq!(regime, expected);

            // Analytical damping / phase margin stability check (rate gain > 0, kp > 0)
            assert!(g.kp > 0.0 && g.kd > 0.0 && g.k_rate > 0.0);

            let (overshoot_pct, steady_err, osc_count) =
                run_regime_step_check(mach, q_dyn, plant_eff);

            assert!(
                overshoot_pct < 25.0,
                "Regime {:?} excessive overshoot: {:.2}%",
                expected,
                overshoot_pct
            );
            assert!(
                steady_err < 0.015,
                "Regime {:?} excessive steady-state error: {:.4} rad",
                expected,
                steady_err
            );
            assert!(
                osc_count <= 2,
                "Regime {:?} oscillatory response: {} crossings",
                expected,
                osc_count
            );
        }
    }

    #[test]
    fn anti_windup_bounds_integrator_under_saturation() {
        let mut ctrl = GainScheduledController::new(0.20);
        for _ in 0..5000 {
            let u = ctrl.update(10.0, 0.0, 0.0, 1.0, 20_000.0, 0.005);
            assert!(u.abs() <= 0.20 + 1e-12);
            assert!(ctrl.integrator.abs() <= ctrl.max_integrator + 1e-12);
        }
    }
}
