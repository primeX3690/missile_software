# SITL Validation Report — `aero_gnc_sim`

- **Generated:** 2026-12-19 13:34:55 UTC
- **Overall Result:** **PASS**
- **Blackbox Telemetry (`flight_log.bin`):** `1480` frames written, `0` dropped
- **Plots Generated:** `Yes (docs/plots/flight_telemetry_*.png)`

## 1. Unit Test Suite

| Component | Verification | Result |
| --- | --- | --- |
| 6-DoF RK4 Solver | Quaternion norm preservation, full inertia cross-coupling & CG shift | **PASS** |
| CFD Trilinear Aero | Loaded `data/aero_cfd_matrix.dat` & interpolated `(Mach, α, β)` | **PASS** |
| Dynamic Fin-Stall Limiter | Clamped deflection & hinge moment under high dynamic pressure | **PASS** |
| 3-Gate Safety Interlock | `STANDBY → PRE_ACTIVE → ACTIVE_TERMINAL` + permanent `HALTED` lockout | **PASS** |
| 3D Range Geofence / FTS | Cylindrical boundary breach zeroes thrust & latches aero-brake | **PASS** |

## 2. Extreme Aerospace SITL Scenarios

| Test Case | Key Metric | Requirement | Measured Value | Result |
| --- | --- | --- | --- | --- |
| **Test 1 — Moving Beacon Tracking (APN)** | Terminal Miss Distance (CEP) | `< 1.5 m` | `0.7806 m` | **PASS** |
| **Test 2 — Orbit-to-Vertical-Descent (DACG)** | Terminal Pitch Angle / Stability | `85°–90°`, no gimbal lock/stall | `90.00°` (gimbal-free=True, stall-free=True) | **PASS** |
| **Test 3 — Total GNSS Outage (10s + 15 m/s gust)** | Dead-Reckoning CEP | `< 5.0 m` | `2.3406 m` (GNSS lost active=True) | **PASS** |
| **Test 4 — FFI Latency, Determinism & Memory** | Worst-case tick / Heap allocs (10k ticks) | `< 100 µs` / `0 allocs` | max `59.514 µs`, p99 `0.521 µs`, mean `0.326 µs`, allocs `0` | **PASS** |

## 3. Telemetry Artifacts

- Binary flight log: `flight_log.bin` (packed 196-byte SPSC ring buffer frames)
- Trajectory plot: `docs/plots/flight_telemetry_trajectory.png`
- Mach / AoA / Pitch plot: `docs/plots/flight_telemetry_mach_aoa.png`
- Safety State / GNSS / Hinge Moment plot: `docs/plots/flight_telemetry_states.png`
