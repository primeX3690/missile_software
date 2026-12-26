//! Deterministic Watchdog & Execution Jitter Monitor.
//!
//! Tracks cycle execution time in microseconds, computes min/max/EMA jitter,
//! and triggers a latched safe fallback when any cycle exceeds the real-time
//! deadline or consecutive overruns occur.
//!
//! Strictly `#![no_std]` compatible with zero heap allocations.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WatchdogStatus {
    Nominal = 0,
    WarningOverrun = 1,
    FallbackTriggered = 2,
}

#[derive(Clone, Copy, Debug)]
pub struct WatchdogMonitor {
    deadline_us: u64,
    max_consecutive_overruns: u32,
    consecutive_overruns: u32,
    total_cycles: u64,
    total_overruns: u64,
    min_exec_us: u64,
    max_exec_us: u64,
    avg_exec_us: f64,
    max_jitter_us: u64,
    status: WatchdogStatus,
}

impl Default for WatchdogMonitor {
    fn default() -> Self {
        Self::new(200, 3) // 5kHz default (200 us deadline)
    }
}

impl WatchdogMonitor {
    pub const fn new(deadline_us: u64, max_consecutive_overruns: u32) -> Self {
        Self {
            deadline_us: if deadline_us > 0 { deadline_us } else { 200 },
            max_consecutive_overruns: if max_consecutive_overruns > 0 {
                max_consecutive_overruns
            } else {
                1
            },
            consecutive_overruns: 0,
            total_cycles: 0,
            total_overruns: 0,
            min_exec_us: u64::MAX,
            max_exec_us: 0,
            avg_exec_us: 0.0,
            max_jitter_us: 0,
            status: WatchdogStatus::Nominal,
        }
    }

    /// Record a completed GNC cycle execution duration in microseconds.
    /// Returns the updated `WatchdogStatus`.
    pub fn record_cycle(&mut self, exec_time_us: u64) -> WatchdogStatus {
        if self.status == WatchdogStatus::FallbackTriggered {
            return WatchdogStatus::FallbackTriggered;
        }

        self.total_cycles = self.total_cycles.saturating_add(1);
        if exec_time_us < self.min_exec_us {
            self.min_exec_us = exec_time_us;
        }
        if exec_time_us > self.max_exec_us {
            self.max_exec_us = exec_time_us;
        }
        self.max_jitter_us = self.max_exec_us.saturating_sub(self.min_exec_us);

        let alpha = 0.05;
        let sample = exec_time_us as f64;
        if self.total_cycles == 1 {
            self.avg_exec_us = sample;
        } else {
            self.avg_exec_us = (1.0 - alpha) * self.avg_exec_us + alpha * sample;
        }

        if exec_time_us > self.deadline_us {
            self.total_overruns = self.total_overruns.saturating_add(1);
            self.consecutive_overruns = self.consecutive_overruns.saturating_add(1);
            if self.consecutive_overruns >= self.max_consecutive_overruns {
                self.status = WatchdogStatus::FallbackTriggered;
            } else {
                self.status = WatchdogStatus::WarningOverrun;
            }
        } else {
            self.consecutive_overruns = 0;
            self.status = WatchdogStatus::Nominal;
        }

        self.status
    }

    pub fn is_fallback_active(&self) -> bool {
        self.status == WatchdogStatus::FallbackTriggered
    }

    pub fn status(&self) -> WatchdogStatus {
        self.status
    }

    pub fn max_exec_us(&self) -> u64 {
        self.max_exec_us
    }

    pub fn max_jitter_us(&self) -> u64 {
        self.max_jitter_us
    }

    pub fn total_overruns(&self) -> u64 {
        self.total_overruns
    }

    pub fn avg_exec_us(&self) -> f64 {
        self.avg_exec_us
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watchdog_triggers_fallback_on_deadline_overrun() {
        let mut wd = WatchdogMonitor::new(200, 2);
        assert_eq!(wd.record_cycle(45), WatchdogStatus::Nominal);
        assert_eq!(wd.record_cycle(55), WatchdogStatus::Nominal);
        assert_eq!(wd.max_jitter_us(), 10);

        assert_eq!(wd.record_cycle(250), WatchdogStatus::WarningOverrun);
        assert_eq!(wd.record_cycle(260), WatchdogStatus::FallbackTriggered);
        assert!(wd.is_fallback_active());

        // Remains latched even after healthy cycle
        assert_eq!(wd.record_cycle(20), WatchdogStatus::FallbackTriggered);
    }
}
