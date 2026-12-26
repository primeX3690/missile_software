//! Strict Pyrotechnic & Flight Safety State Machine.
//!
//! Lifecycle:
//!   PreLaunchHealth -> Armed3Gate -> RailAscent -> Boost -> StageSepCutoff
//!     -> FreeFlight -> AbortTerminate (reachable from any active state)
//!
//! Strictly `#![no_std]` compatible with zero heap allocations.

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PyroFlightState {
    PreLaunchHealth = 0,
    Armed3Gate = 1,
    RailAscent = 2,
    Boost = 3,
    StageSepCutoff = 4,
    FreeFlight = 5,
    AbortTerminate = 6,
}

#[derive(Clone, Copy, Debug)]
pub struct PyroSafetyInputs {
    pub imu_healthy: bool,
    pub battery_ok: bool,
    pub continuity_ok: bool,
    pub gate_arm_switch: bool,
    pub gate_launch_commit: bool,
    pub gate_range_clear: bool,
    pub accel_mag_mps2: f64,
    pub rail_travel_m: f64,
    pub altitude_m: f64,
    pub downrange_m: f64,
    pub body_rate_mag_rad_s: f64,
    pub motor_burnout: bool,
    pub stage_sep_confirmed: bool,
    pub dt: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct PyroOutputs {
    pub state: PyroFlightState,
    pub engine_cutoff_cmd: bool,
    pub stage_sep_fire: bool,
    pub fts_terminate_fire: bool,
    pub abort_reason_code: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct PyroSafetyMachine {
    state: PyroFlightState,
    off_rail_timer_s: f64,
    stage_sep_timer_s: f64,
    max_altitude_m: f64,
    min_altitude_m: f64,
    max_downrange_m: f64,
    max_body_rate_rad_s: f64,
    abort_reason_code: u8,
}

impl Default for PyroSafetyMachine {
    fn default() -> Self {
        Self::new(15_000.0, -50.0, 20_000.0, 12.0)
    }
}

impl PyroSafetyMachine {
    pub const RAIL_LENGTH_M: f64 = 12.0;
    pub const OFF_RAIL_ACCEL_MPS2: f64 = 35.0;
    pub const OFF_RAIL_HOLD_S: f64 = 0.05;
    pub const STAGE_SEP_DELAY_S: f64 = 0.25;

    pub const fn new(
        max_altitude_m: f64,
        min_altitude_m: f64,
        max_downrange_m: f64,
        max_body_rate_rad_s: f64,
    ) -> Self {
        Self {
            state: PyroFlightState::PreLaunchHealth,
            off_rail_timer_s: 0.0,
            stage_sep_timer_s: 0.0,
            max_altitude_m,
            min_altitude_m,
            max_downrange_m,
            max_body_rate_rad_s,
            abort_reason_code: 0,
        }
    }

    pub fn state(&self) -> PyroFlightState {
        self.state
    }

    pub fn abort_reason(&self) -> u8 {
        self.abort_reason_code
    }

    pub fn evaluate(&mut self, inp: &PyroSafetyInputs) -> PyroOutputs {
        if self.state == PyroFlightState::AbortTerminate {
            return PyroOutputs {
                state: PyroFlightState::AbortTerminate,
                engine_cutoff_cmd: true,
                stage_sep_fire: false,
                fts_terminate_fire: true,
                abort_reason_code: self.abort_reason_code,
            };
        }

        // Loss-of-control / geofence / altitude corridor abort checks in flight
        let in_flight = matches!(
            self.state,
            PyroFlightState::RailAscent
                | PyroFlightState::Boost
                | PyroFlightState::StageSepCutoff
                | PyroFlightState::FreeFlight
        );
        if in_flight {
            if !inp.altitude_m.is_finite()
                || inp.altitude_m > self.max_altitude_m
                || inp.altitude_m < self.min_altitude_m
            {
                self.state = PyroFlightState::AbortTerminate;
                self.abort_reason_code = 1; // Altitude corridor breach
            } else if !inp.downrange_m.is_finite() || inp.downrange_m > self.max_downrange_m {
                self.state = PyroFlightState::AbortTerminate;
                self.abort_reason_code = 2; // Geofence downrange breach
            } else if !inp.body_rate_mag_rad_s.is_finite()
                || inp.body_rate_mag_rad_s > self.max_body_rate_rad_s
            {
                self.state = PyroFlightState::AbortTerminate;
                self.abort_reason_code = 3; // Loss-of-control tumble rate
            } else if !inp.imu_healthy {
                self.state = PyroFlightState::AbortTerminate;
                self.abort_reason_code = 4; // In-flight IMU critical fault
            }
        }

        if self.state == PyroFlightState::AbortTerminate {
            return PyroOutputs {
                state: PyroFlightState::AbortTerminate,
                engine_cutoff_cmd: true,
                stage_sep_fire: false,
                fts_terminate_fire: true,
                abort_reason_code: self.abort_reason_code,
            };
        }

        let mut engine_cutoff_cmd = false;
        let mut stage_sep_fire = false;

        match self.state {
            PyroFlightState::PreLaunchHealth => {
                let health_ok = inp.imu_healthy && inp.battery_ok && inp.continuity_ok;
                let all_3_gates =
                    inp.gate_arm_switch && inp.gate_launch_commit && inp.gate_range_clear;
                if health_ok && all_3_gates {
                    self.state = PyroFlightState::Armed3Gate;
                }
            }
            PyroFlightState::Armed3Gate => {
                if !inp.imu_healthy || !inp.battery_ok || !inp.continuity_ok {
                    self.state = PyroFlightState::PreLaunchHealth;
                } else if inp.accel_mag_mps2.is_finite()
                    && inp.accel_mag_mps2 >= Self::OFF_RAIL_ACCEL_MPS2
                {
                    if inp.dt.is_finite() && inp.dt > 0.0 {
                        self.off_rail_timer_s += inp.dt;
                    }
                    if self.off_rail_timer_s >= Self::OFF_RAIL_HOLD_S {
                        self.state = PyroFlightState::RailAscent;
                    }
                } else {
                    self.off_rail_timer_s = 0.0;
                }
            }
            PyroFlightState::RailAscent => {
                if inp.rail_travel_m.is_finite() && inp.rail_travel_m >= Self::RAIL_LENGTH_M {
                    self.state = PyroFlightState::Boost;
                }
            }
            PyroFlightState::Boost => {
                if inp.motor_burnout {
                    engine_cutoff_cmd = true;
                    self.stage_sep_timer_s = 0.0;
                    self.state = PyroFlightState::StageSepCutoff;
                }
            }
            PyroFlightState::StageSepCutoff => {
                engine_cutoff_cmd = true;
                if inp.dt.is_finite() && inp.dt > 0.0 {
                    self.stage_sep_timer_s += inp.dt;
                }
                if self.stage_sep_timer_s >= Self::STAGE_SEP_DELAY_S {
                    stage_sep_fire = true;
                }
                if inp.stage_sep_confirmed {
                    self.state = PyroFlightState::FreeFlight;
                }
            }
            PyroFlightState::FreeFlight | PyroFlightState::AbortTerminate => {}
        }

        PyroOutputs {
            state: self.state,
            engine_cutoff_cmd,
            stage_sep_fire,
            fts_terminate_fire: false,
            abort_reason_code: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_inputs() -> PyroSafetyInputs {
        PyroSafetyInputs {
            imu_healthy: true,
            battery_ok: true,
            continuity_ok: true,
            gate_arm_switch: true,
            gate_launch_commit: true,
            gate_range_clear: true,
            accel_mag_mps2: 0.0,
            rail_travel_m: 0.0,
            altitude_m: 0.0,
            downrange_m: 0.0,
            body_rate_mag_rad_s: 0.1,
            motor_burnout: false,
            stage_sep_confirmed: false,
            dt: 0.02,
        }
    }

    #[test]
    fn full_nominal_launch_to_stage_separation_sequence() {
        let mut sm = PyroSafetyMachine::default();
        let mut inp = base_inputs();

        // Missing 1 gate must stay in PreLaunchHealth
        inp.gate_range_clear = false;
        assert_eq!(sm.evaluate(&inp).state, PyroFlightState::PreLaunchHealth);

        inp.gate_range_clear = true;
        assert_eq!(sm.evaluate(&inp).state, PyroFlightState::Armed3Gate);

        // Sustained launch acceleration -> RailAscent
        inp.accel_mag_mps2 = 60.0;
        for _ in 0..4 {
            sm.evaluate(&inp);
        }
        assert_eq!(sm.state(), PyroFlightState::RailAscent);

        // Off-rail detection -> Boost
        inp.rail_travel_m = 15.0;
        inp.altitude_m = 20.0;
        assert_eq!(sm.evaluate(&inp).state, PyroFlightState::Boost);

        // Motor burnout -> StageSepCutoff with engine cutoff command
        inp.motor_burnout = true;
        let out = sm.evaluate(&inp);
        assert_eq!(out.state, PyroFlightState::StageSepCutoff);
        assert!(out.engine_cutoff_cmd);

        // Separation delay elapsed -> fires pyro separation charge
        let mut fired = false;
        for _ in 0..20 {
            let o = sm.evaluate(&inp);
            if o.stage_sep_fire {
                fired = true;
            }
        }
        assert!(fired);

        inp.stage_sep_confirmed = true;
        assert_eq!(sm.evaluate(&inp).state, PyroFlightState::FreeFlight);
    }

    #[test]
    fn loss_of_control_triggers_latched_abort() {
        let mut sm = PyroSafetyMachine::default();
        let mut inp = base_inputs();
        sm.evaluate(&inp);
        inp.accel_mag_mps2 = 60.0;
        for _ in 0..4 {
            sm.evaluate(&inp);
        }
        inp.body_rate_mag_rad_s = 25.0; // Excessive tumble rate
        let out = sm.evaluate(&inp);
        assert_eq!(out.state, PyroFlightState::AbortTerminate);
        assert!(out.fts_terminate_fire);
        assert!(out.engine_cutoff_cmd);
        assert_eq!(out.abort_reason_code, 3);

        // Remains latched even if rates drop
        inp.body_rate_mag_rad_s = 0.0;
        assert_eq!(sm.evaluate(&inp).state, PyroFlightState::AbortTerminate);
    }
}
