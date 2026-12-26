//! Triple Modular Redundancy (TMR) Flight-Computer Wrapper & 2-of-3 Majority Voter.
//!
//! Runs 3 isolated flight-computer lanes (Lane A, Lane B, Lane C) with independent
//! stack-allocated state memory inside the fixed-step control loop with ZERO heap
//! allocation. Detects Single-Event Upsets (SEU / bit-flips) and lane freezes,
//! isolates the faulty lane, and auto-heals/resyncs its state from the healthy
//! consensus lane on the next cycle.
//!
//! Strictly `#![no_std]` compatible.

use crate::guidance::guidance_laws::ProportionalNavigation;
use crate::guidance::loiter_logic::LoiterPattern;
use crate::navigation::kalman_filter::ExtendedKalmanFilter;
use crate::safety::flight_interlock::FlightInterlock;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TmrHealth {
    AllHealthy = 0,
    LaneAFault = 1,
    LaneBFault = 2,
    LaneCFault = 3,
    NoConsensus = 4,
}

#[derive(Clone, Copy, Debug)]
pub struct TmrLaneState {
    pub ekf: ExtendedKalmanFilter,
    pub pn: ProportionalNavigation,
    pub loiter: LoiterPattern,
    pub interlock: FlightInterlock,
    pub cycle_counter: u64,
}

impl TmrLaneState {
    pub const fn new(tx: f64, ty: f64, tz: f64) -> Self {
        Self {
            ekf: ExtendedKalmanFilter::new(),
            pn: ProportionalNavigation::new(tx, ty, tz),
            loiter: LoiterPattern::new(tx, ty, 200.0),
            interlock: FlightInterlock::new(),
            cycle_counter: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TmrVoteInput {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub q: [f64; 4],
}

#[derive(Clone, Copy, Debug)]
pub struct TmrVoteOutput {
    pub delta_pitch: f64,
    pub delta_yaw: f64,
    pub delta_roll: f64,
    pub mode_flag: u8,
    pub health: TmrHealth,
    pub resynced_lane: Option<usize>,
}

/// Deterministic tolerance-bounded 2-out-of-3 median voter for `f64`.
/// Returns `(voted_value, optional_faulty_lane_index)`.
pub fn vote_f64(a: f64, b: f64, c: f64, tol: f64) -> (f64, Option<usize>) {
    let ab = a.is_finite() && b.is_finite() && (a - b).abs() <= tol;
    let bc = b.is_finite() && c.is_finite() && (b - c).abs() <= tol;
    let ac = a.is_finite() && c.is_finite() && (a - c).abs() <= tol;

    if ab && bc && ac {
        // Exact median of 3 healthy lanes
        let med = if (a <= b && b <= c) || (c <= b && b <= a) {
            b
        } else if (b <= a && a <= c) || (c <= a && a <= b) {
            a
        } else {
            c
        };
        (med, None)
    } else if ab {
        (0.5 * (a + b), Some(2)) // Lane C outlier
    } else if ac {
        (0.5 * (a + c), Some(1)) // Lane B outlier
    } else if bc {
        (0.5 * (b + c), Some(0)) // Lane A outlier
    } else {
        // Fallback: prefer first finite value
        if a.is_finite() {
            (a, Some(3))
        } else if b.is_finite() {
            (b, Some(3))
        } else if c.is_finite() {
            (c, Some(3))
        } else {
            (0.0, Some(3))
        }
    }
}

/// Bit-exact 2-out-of-3 majority voter for discrete flags / states.
pub fn vote_u8(a: u8, b: u8, c: u8) -> (u8, Option<usize>) {
    if a == b && b == c {
        (a, None)
    } else if a == b {
        (a, Some(2))
    } else if a == c {
        (a, Some(1))
    } else if b == c {
        (b, Some(0))
    } else {
        (a, Some(3))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TmrFlightComputer {
    pub lanes: [TmrLaneState; 3],
    pub float_tolerance: f64,
    pub total_seu_detections: u64,
    pub total_resyncs: u64,
    pub last_health: TmrHealth,
    /// Optional fault-injection hooks for deterministic verification testing
    inject_freeze: [bool; 3],
    inject_bitflip_pitch: [bool; 3],
}

impl TmrFlightComputer {
    pub const fn new(tx: f64, ty: f64, tz: f64) -> Self {
        let lane = TmrLaneState::new(tx, ty, tz);
        Self {
            lanes: [lane, lane, lane],
            float_tolerance: 1e-4,
            total_seu_detections: 0,
            total_resyncs: 0,
            last_health: TmrHealth::AllHealthy,
            inject_freeze: [false; 3],
            inject_bitflip_pitch: [false; 3],
        }
    }

    pub fn set_target_state(&mut self, pos: [f64; 3], vel: [f64; 3], accel: [f64; 3]) {
        for lane in &mut self.lanes {
            lane.pn.set_target_state(pos, vel, accel);
        }
    }

    pub fn inject_lane_freeze(&mut self, lane_idx: usize, frozen: bool) {
        if lane_idx < 3 {
            self.inject_freeze[lane_idx] = frozen;
        }
    }

    pub fn inject_lane_bitflip(&mut self, lane_idx: usize, active: bool) {
        if lane_idx < 3 {
            self.inject_bitflip_pitch[lane_idx] = active;
        }
    }

    /// Execute one lockstep TMR cycle across Lane A, Lane B, and Lane C, vote outputs,
    /// isolate any disagreeing/frozen lane, and auto-heal it from the healthy pair.
    pub fn step(&mut self, inp: &TmrVoteInput) -> TmrVoteOutput {
        let mut pitch = [0.0; 3];
        let mut yaw = [0.0; 3];
        let mut roll = [0.0; 3];
        let mut mode = [0_u8; 3];
        let mut cycles = [0_u64; 3];

        for i in 0..3 {
            if !self.inject_freeze[i] {
                self.lanes[i].ekf.update(inp.x, inp.y, inp.z, inp.vx, inp.vy, inp.vz);
                self.lanes[i].ekf.update_attitude(inp.q);
                self.lanes[i].cycle_counter = self.lanes[i].cycle_counter.saturating_add(1);
            }
            let st = self.lanes[i].ekf.state();
            let (mut dp, dy, dr) = self.lanes[i].pn.compute_command(
                st.pos[0], st.pos[1], st.pos[2], st.vel[0], st.vel[1], st.vel[2],
            );
            if self.inject_bitflip_pitch[i] {
                // Simulate Single-Event Upset (flip high-order exponent bit)
                dp = f64::from_bits(dp.to_bits() ^ 0x4000_0000_0000_0000);
            }
            pitch[i] = dp;
            yaw[i] = dy;
            roll[i] = dr;
            mode[i] = if self.inject_freeze[i] { 0xFF } else { 1 };
            cycles[i] = self.lanes[i].cycle_counter;
        }

        let (voted_p, fault_p) = vote_f64(pitch[0], pitch[1], pitch[2], self.float_tolerance);
        let (voted_y, fault_y) = vote_f64(yaw[0], yaw[1], yaw[2], self.float_tolerance);
        let (voted_r, fault_r) = vote_f64(roll[0], roll[1], roll[2], self.float_tolerance);
        let (voted_m, fault_m) = vote_u8(mode[0], mode[1], mode[2]);

        // Also catch silent lane freezes via cycle counter disagreement
        let mut fault_cycle = None;
        if cycles[0] == cycles[1] && cycles[2] != cycles[0] {
            fault_cycle = Some(2);
        } else if cycles[0] == cycles[2] && cycles[1] != cycles[0] {
            fault_cycle = Some(1);
        } else if cycles[1] == cycles[2] && cycles[0] != cycles[1] {
            fault_cycle = Some(0);
        }

        let detected = fault_p.or(fault_y).or(fault_r).or(fault_m).or(fault_cycle);

        let (health, resynced_lane) = match detected {
            None => (TmrHealth::AllHealthy, None),
            Some(0) => {
                self.total_seu_detections = self.total_seu_detections.saturating_add(1);
                // Auto-heal Lane A from healthy Lane B
                self.lanes[0] = self.lanes[1];
                self.total_resyncs = self.total_resyncs.saturating_add(1);
                (TmrHealth::LaneAFault, Some(0))
            }
            Some(1) => {
                self.total_seu_detections = self.total_seu_detections.saturating_add(1);
                // Auto-heal Lane B from healthy Lane A
                self.lanes[1] = self.lanes[0];
                self.total_resyncs = self.total_resyncs.saturating_add(1);
                (TmrHealth::LaneBFault, Some(1))
            }
            Some(2) => {
                self.total_seu_detections = self.total_seu_detections.saturating_add(1);
                // Auto-heal Lane C from healthy Lane A
                self.lanes[2] = self.lanes[0];
                self.total_resyncs = self.total_resyncs.saturating_add(1);
                (TmrHealth::LaneCFault, Some(2))
            }
            Some(_) => {
                self.total_seu_detections = self.total_seu_detections.saturating_add(1);
                (TmrHealth::NoConsensus, None)
            }
        };

        self.last_health = health;

        TmrVoteOutput {
            delta_pitch: voted_p,
            delta_yaw: voted_y,
            delta_roll: voted_r,
            mode_flag: voted_m,
            health,
            resynced_lane,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_input(x: f64) -> TmrVoteInput {
        TmrVoteInput {
            x,
            y: 25.0,
            z: 500.0,
            vx: 250.0,
            vy: -5.0,
            vz: 2.0,
            q: [1.0, 0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn tmr_nominal_consensus() {
        let mut tmr = TmrFlightComputer::new(5000.0, 0.0, 100.0);
        let out = tmr.step(&sample_input(100.0));
        assert_eq!(out.health, TmrHealth::AllHealthy);
        assert_eq!(out.resynced_lane, None);
        assert!(out.delta_pitch.is_finite());
        assert_eq!(out.mode_flag, 1);
    }

    #[test]
    fn tmr_survives_seu_bitflip_and_auto_heals() {
        let mut tmr = TmrFlightComputer::new(5000.0, 0.0, 100.0);
        let baseline = tmr.step(&sample_input(100.0));

        // Inject SEU bit-flip in Lane B
        tmr.inject_lane_bitflip(1, true);
        let faulted = tmr.step(&sample_input(110.0));
        assert_eq!(faulted.health, TmrHealth::LaneBFault);
        assert_eq!(faulted.resynced_lane, Some(1));
        assert!(faulted.delta_pitch.is_finite());
        assert!((faulted.delta_pitch - baseline.delta_pitch).abs() < 0.05);
        assert_eq!(tmr.total_seu_detections, 1);
        assert_eq!(tmr.total_resyncs, 1);

        // Clear transient SEU -> next cycle returns cleanly to AllHealthy
        tmr.inject_lane_bitflip(1, false);
        let recovered = tmr.step(&sample_input(120.0));
        assert_eq!(recovered.health, TmrHealth::AllHealthy);
    }

    #[test]
    fn tmr_detects_and_recovers_from_frozen_lane() {
        let mut tmr = TmrFlightComputer::new(5000.0, 0.0, 100.0);
        tmr.step(&sample_input(100.0));

        // Freeze Lane C
        tmr.inject_lane_freeze(2, true);
        let out = tmr.step(&sample_input(200.0));
        assert_eq!(out.health, TmrHealth::LaneCFault);
        assert_eq!(out.resynced_lane, Some(2));
        assert_eq!(out.mode_flag, 1);

        // Unfreeze -> Lane C state is already resynced from Lane A
        tmr.inject_lane_freeze(2, false);
        let healed = tmr.step(&sample_input(220.0));
        assert_eq!(healed.health, TmrHealth::AllHealthy);
    }
}
