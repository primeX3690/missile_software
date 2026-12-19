//! 3-Gate Flight Safety Interlock State Machine.
//!
//! State Transitions:
//!   STANDBY -> PRE_ACTIVE -> ACTIVE_TERMINAL -> HALTED
//!
//! Transition to ACTIVE_TERMINAL is permitted ONLY when ALL 3 independent gates
//! pass simultaneously:
//!   (a) Launch boost acceleration profile (> 5G sustained for >= 200ms) verified
//!   (b) Minimum safe separation distance (> 300 m from launch pad) cleared
//!   (c) Vehicle is inside the valid descent corridor with active guidance lock
//!
//! Any critical IMU/EKF fault prior to descent forces immediate, permanent
//! transition to HALTED (software lockout).
//!
//! Strictly `no_std` compatible with zero heap allocations.

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightInterlockState {
    Standby = 0,
    PreActive = 1,
    ActiveTerminal = 2,
    Halted = 3,
}

#[derive(Clone, Copy, Debug)]
pub struct InterlockInputs {
    /// Current total acceleration magnitude [m/s^2]
    pub accel_magnitude_mps2: f64,
    /// Current distance from launch pad [m]
    pub pad_separation_m: f64,
    /// Whether vehicle is inside valid descent corridor
    pub in_descent_corridor: bool,
    /// Whether guidance lock is active
    pub guidance_locked: bool,
    /// Critical IMU or EKF fault flag
    pub critical_fault: bool,
    /// Range safety geofence breach flag
    pub geofence_breach: bool,
    /// Simulation step dt [s]
    pub dt: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct FlightInterlock {
    state: FlightInterlockState,
    boost_timer_s: f64,
    gate_boost_verified: bool,
    gate_separation_cleared: bool,
    gate_corridor_and_lock: bool,
    launch_accel_threshold_mps2: f64,
    boost_hold_duration_s: f64,
    min_separation_m: f64,
}

impl Default for FlightInterlock {
    fn default() -> Self {
        Self::new()
    }
}

impl FlightInterlock {
    pub const G_TO_MPS2: f64 = 9.80665;
    pub const DEFAULT_BOOST_THRESHOLD_G: f64 = 5.0;
    pub const DEFAULT_BOOST_DURATION_S: f64 = 0.200; // 200 ms
    pub const DEFAULT_MIN_SEPARATION_M: f64 = 300.0;

    pub const fn new() -> Self {
        Self {
            state: FlightInterlockState::Standby,
            boost_timer_s: 0.0,
            gate_boost_verified: false,
            gate_separation_cleared: false,
            gate_corridor_and_lock: false,
            launch_accel_threshold_mps2: Self::DEFAULT_BOOST_THRESHOLD_G * Self::G_TO_MPS2,
            boost_hold_duration_s: Self::DEFAULT_BOOST_DURATION_S,
            min_separation_m: Self::DEFAULT_MIN_SEPARATION_M,
        }
    }

    pub fn state(&self) -> FlightInterlockState {
        self.state
    }

    pub fn gate_status(&self) -> (bool, bool, bool) {
        (
            self.gate_boost_verified,
            self.gate_separation_cleared,
            self.gate_corridor_and_lock,
        )
    }

    pub fn boost_timer_s(&self) -> f64 {
        self.boost_timer_s
    }

    /// Force immediate, irreversible software lockout (used by FTS / geofence breach).
    pub fn force_halt(&mut self) {
        self.state = FlightInterlockState::Halted;
    }

    /// Advance the 3-gate safety interlock state machine.
    pub fn evaluate(&mut self, input: &InterlockInputs) -> FlightInterlockState {
        // Permanent software lockout: once HALTED, never leave HALTED.
        if self.state == FlightInterlockState::Halted {
            return FlightInterlockState::Halted;
        }

        // Immediate lockout on any critical fault or geofence breach
        if input.critical_fault || input.geofence_breach {
            self.state = FlightInterlockState::Halted;
            return FlightInterlockState::Halted;
        }

        // Gate (a): Launch boost acceleration > 5G sustained for >= 200 ms
        if !self.gate_boost_verified {
            if input.accel_magnitude_mps2 > self.launch_accel_threshold_mps2 {
                if input.dt > 0.0 {
                    self.boost_timer_s += input.dt;
                }
                if self.boost_timer_s >= self.boost_hold_duration_s {
                    self.gate_boost_verified = true;
                }
            } else {
                // Reset sustain timer if boost dips below 5G before 200 ms
                self.boost_timer_s = 0.0;
            }
        }

        // Gate (b): Safe separation distance > 300 m from launch pad
        self.gate_separation_cleared = input.pad_separation_m > self.min_separation_m;

        // Gate (c): Inside valid descent corridor with active guidance lock
        self.gate_corridor_and_lock = input.in_descent_corridor && input.guidance_locked;

        match self.state {
            FlightInterlockState::Standby => {
                if self.gate_boost_verified {
                    self.state = FlightInterlockState::PreActive;
                }
            }
            FlightInterlockState::PreActive => {
                // Transition to ACTIVE_TERMINAL ONLY when all 3 gates pass simultaneously
                if self.gate_boost_verified
                    && self.gate_separation_cleared
                    && self.gate_corridor_and_lock
                {
                    self.state = FlightInterlockState::ActiveTerminal;
                }
            }
            FlightInterlockState::ActiveTerminal => {
                // Remain active unless fault/geofence triggers HALTED above
            }
            FlightInterlockState::Halted => {}
        }

        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requires_all_three_gates_for_active_terminal() {
        let mut sm = FlightInterlock::new();
        assert_eq!(sm.state(), FlightInterlockState::Standby);

        // 190ms of 6G boost should stay STANDBY
        for _ in 0..19 {
            let s = sm.evaluate(&InterlockInputs {
                accel_magnitude_mps2: 6.0 * 9.80665,
                pad_separation_m: 10.0,
                in_descent_corridor: false,
                guidance_locked: false,
                critical_fault: false,
                geofence_breach: false,
                dt: 0.01,
            });
            assert_eq!(s, FlightInterlockState::Standby);
        }

        // Crossing 200ms transitions STANDBY -> PRE_ACTIVE
        let s = sm.evaluate(&InterlockInputs {
            accel_magnitude_mps2: 6.0 * 9.80665,
            pad_separation_m: 100.0,
            in_descent_corridor: false,
            guidance_locked: false,
            critical_fault: false,
            geofence_breach: false,
            dt: 0.01,
        });
        assert_eq!(s, FlightInterlockState::PreActive);

        // Separation > 300m WITHOUT corridor/lock stays PRE_ACTIVE
        let s = sm.evaluate(&InterlockInputs {
            accel_magnitude_mps2: 9.81,
            pad_separation_m: 350.0,
            in_descent_corridor: false,
            guidance_locked: true,
            critical_fault: false,
            geofence_breach: false,
            dt: 0.01,
        });
        assert_eq!(s, FlightInterlockState::PreActive);

        // All 3 gates true simultaneously -> ACTIVE_TERMINAL
        let s = sm.evaluate(&InterlockInputs {
            accel_magnitude_mps2: 9.81,
            pad_separation_m: 350.0,
            in_descent_corridor: true,
            guidance_locked: true,
            critical_fault: false,
            geofence_breach: false,
            dt: 0.01,
        });
        assert_eq!(s, FlightInterlockState::ActiveTerminal);
    }

    #[test]
    fn critical_fault_causes_permanent_halt() {
        let mut sm = FlightInterlock::new();
        let s = sm.evaluate(&InterlockInputs {
            accel_magnitude_mps2: 7.0 * 9.80665,
            pad_separation_m: 500.0,
            in_descent_corridor: true,
            guidance_locked: true,
            critical_fault: true,
            geofence_breach: false,
            dt: 0.25,
        });
        assert_eq!(s, FlightInterlockState::Halted);

        // Subsequent healthy frames must NEVER unlock HALTED
        let s2 = sm.evaluate(&InterlockInputs {
            accel_magnitude_mps2: 7.0 * 9.80665,
            pad_separation_m: 500.0,
            in_descent_corridor: true,
            guidance_locked: true,
            critical_fault: false,
            geofence_breach: false,
            dt: 0.25,
        });
        assert_eq!(s2, FlightInterlockState::Halted);
    }
}
