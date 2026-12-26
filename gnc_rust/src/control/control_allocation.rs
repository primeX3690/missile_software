//! Reconfigurable 4-fin cruciform Control Allocation with single-fin jam compensation.
//!
//! Strictly `#![no_std]` compatible with zero heap allocations.

use crate::frames::{clamp_f64, invert_mat3};

#[derive(Clone, Copy, Debug)]
pub struct FinAllocationOutput {
    pub fin_deflections_rad: [f64; 4],
    pub reconfigured: bool,
    pub achievable_moment: [f64; 3],
}

/// Cruciform (X-config) 4-fin control allocator mapping desired `[roll, pitch, yaw]`
/// moments to 4 individual fin deflections `[d0, d1, d2, d3]`.
#[derive(Clone, Copy, Debug)]
pub struct ReconfigurableAllocator {
    max_deflection_rad: f64,
    /// Jammed fin mask (`true` = jammed at `jammed_angle_rad[i]`)
    jammed: [bool; 4],
    jammed_angle_rad: [f64; 4],
    /// Control effectiveness matrix B (3x4): rows = [roll, pitch, yaw], cols = fins 0..4
    effectiveness: [[f64; 4]; 3],
}

impl Default for ReconfigurableAllocator {
    fn default() -> Self {
        Self::new(0.35)
    }
}

impl ReconfigurableAllocator {
    pub const fn new(max_deflection_rad: f64) -> Self {
        Self {
            max_deflection_rad: if max_deflection_rad > 0.05 {
                max_deflection_rad
            } else {
                0.35
            },
            jammed: [false; 4],
            jammed_angle_rad: [0.0; 4],
            // Symmetric X-tail configuration
            effectiveness: [
                [0.25, 0.25, 0.25, 0.25],   // Roll
                [0.50, -0.50, -0.50, 0.50], // Pitch
                [0.50, 0.50, -0.50, -0.50], // Yaw
            ],
        }
    }

    pub fn inject_fin_jam(&mut self, fin_index: usize, stuck_angle_rad: f64) {
        if fin_index < 4 {
            self.jammed[fin_index] = true;
            self.jammed_angle_rad[fin_index] = clamp_f64(
                stuck_angle_rad,
                -self.max_deflection_rad,
                self.max_deflection_rad,
            );
        }
    }

    pub fn clear_fin_jams(&mut self) {
        self.jammed = [false; 4];
        self.jammed_angle_rad = [0.0; 4];
    }

    pub fn any_fin_jammed(&self) -> bool {
        self.jammed[0] || self.jammed[1] || self.jammed[2] || self.jammed[3]
    }

    /// Solve least-squares pseudoinverse allocation `u_free = B_f^T (B_f B_f^T + reg*I)^-1 m_rem`
    /// using only healthy fins so remaining surfaces compensate for jammed fin torque.
    pub fn allocate(&self, desired_moment: [f64; 3]) -> FinAllocationOutput {
        let mut out = [0.0; 4];
        let mut m_rem = [
            clamp_f64(desired_moment[0], -2.0, 2.0),
            clamp_f64(desired_moment[1], -2.0, 2.0),
            clamp_f64(desired_moment[2], -2.0, 2.0),
        ];

        let mut reconfigured = false;
        for f in 0..4 {
            if self.jammed[f] {
                reconfigured = true;
                out[f] = self.jammed_angle_rad[f];
                for axis in 0..3 {
                    m_rem[axis] -= self.effectiveness[axis][f] * self.jammed_angle_rad[f];
                }
            }
        }

        // Compute Gram matrix G = B_free * B_free^T + lambda * I
        let reg = 1e-4;
        let mut g = [[reg, 0.0, 0.0], [0.0, reg, 0.0], [0.0, 0.0, reg]];
        for r in 0..3 {
            for c in 0..3 {
                let mut sum = 0.0;
                for f in 0..4 {
                    if !self.jammed[f] {
                        sum += self.effectiveness[r][f] * self.effectiveness[c][f];
                    }
                }
                g[r][c] += sum;
            }
        }

        if let Some(g_inv) = invert_mat3(g) {
            let mut y = [0.0; 3];
            for r in 0..3 {
                y[r] = g_inv[r][0] * m_rem[0] + g_inv[r][1] * m_rem[1] + g_inv[r][2] * m_rem[2];
            }
            for f in 0..4 {
                if !self.jammed[f] {
                    let u = self.effectiveness[0][f] * y[0]
                        + self.effectiveness[1][f] * y[1]
                        + self.effectiveness[2][f] * y[2];
                    out[f] = clamp_f64(u, -self.max_deflection_rad, self.max_deflection_rad);
                }
            }
        }

        let mut achieved = [0.0; 3];
        for axis in 0..3 {
            for f in 0..4 {
                achieved[axis] += self.effectiveness[axis][f] * out[f];
            }
        }

        FinAllocationOutput {
            fin_deflections_rad: out,
            reconfigured,
            achievable_moment: achieved,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compensates_for_single_jammed_fin() {
        let mut alloc = ReconfigurableAllocator::new(0.35);
        let target = [0.0, 0.15, -0.10];

        let nominal = alloc.allocate(target);
        assert!(!nominal.reconfigured);
        assert!((nominal.achievable_moment[1] - target[1]).abs() < 1e-3);
        assert!((nominal.achievable_moment[2] - target[2]).abs() < 1e-3);

        // Jam fin 0 at +0.12 rad
        alloc.inject_fin_jam(0, 0.12);
        let faulted = alloc.allocate(target);
        assert!(faulted.reconfigured);
        assert!((faulted.fin_deflections_rad[0] - 0.12).abs() < 1e-12);
        assert!(
            (faulted.achievable_moment[1] - target[1]).abs() < 1e-2,
            "Pitch compensation failed"
        );
        assert!(
            (faulted.achievable_moment[2] - target[2]).abs() < 1e-2,
            "Yaw compensation failed"
        );
    }
}
