# rocket_X-main

A hybrid C++17 / Rust / C bare-metal-ready 6-DoF aerospace simulation and flight-software testbed featuring a `#![no_std]`-compatible GNC core, Triple Modular Redundancy (TMR), hardware abstraction codecs, lock-free flight data recording, live UDP dashboard telemetry, and a standalone `research_core` environment library.

## Architecture & Key Capabilities

### 1. Core Aerospace Math & Coordinate Frames
- Strict **Inertial NED** (`+X` North, `+Y` East, `+Z` Down, gravity `[0, 0, +9.80665] m/s^2`) and **Body FRD** frame helpers with explicit ENU↔NED conversion wrappers (`gnc_rust/src/frames.rs`, `include/physics/coordinate_frames.hpp`).
- Singularity-free quaternion attitude math with explicit zero-division, NaN/Infinity, ±90° gimbal-lock, and 3×3 matrix-inversion determinant guards.
- Gain-scheduled Anti-Windup PID/LQR controller (`gnc_rust/src/control/gain_scheduled_pid.rs`) with automated step-response damping and oscillation verification across subsonic, transonic, and supersonic dynamic pressure regimes.

### 2. `#![no_std]` Flight Safety & Watchdog
- `gnc_rust` isolates `std`/`serde`/`tokio` behind the optional `std` feature (`default = ["std"]`), keeping the core control, navigation, guidance, safety, and redundancy modules `#![no_std]` with zero heap allocation inside the fixed-step loop.
- Strict Clippy guardrails (`#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::panic))]`) and MISRA-style C++ warning flags (`-Wall -Wextra -Wpedantic -Wshadow -Wconversion`).
- Deterministic Watchdog & Execution Jitter Monitor in both Rust (`gnc_rust/src/safety/watchdog.rs`) and C (`drivers_c/watchdog_monitor.h/.c`).
- Pyrotechnic & Flight Safety State Machine (`gnc_rust/src/safety/pyro_safety.rs`) covering 3-gate arming interlocks, pre-launch health check, launch-rail acceleration/off-rail detection, stage separation & engine cutoff sequencing, geofence/altitude corridors, and latched loss-of-control abort.

### 3. Triple Modular Redundancy (TMR)
- Stack-allocated 3-lane flight computer wrapper (`gnc_rust/src/redundancy/tmr.rs`) executing Lanes A, B, and C with independent state memory and zero heap allocation.
- Deterministic 2-out-of-3 Majority Voter (bit-exact for discrete flags, tolerance-bounded median for `f64` actuator commands) that detects SEU bit-flips and silent lane freezes, isolates the faulty lane, and auto-heals/resyncs it from the healthy pair.

### 4. Hardware Abstraction Layer (HAL) & HIL Mode
- Zero-allocation C HAL (`drivers_c/hal_comms.h/.c`) providing:
  - UART (RS-422/TTL) framing with CRC-16-CCITT, sequence counters, and timeout detection
  - CAN-FD framing with CRC-32, sequence counters, and timeout detection
  - MIL-STD-1553 word codec (odd parity), ARINC 429 32-bit word codec, MAVLink v2 frame codec, and CCSDS Space Packet codec
- Runtime switch in `hybrid_sim`:
  - `--mode=sim` (default): runs against the C++ 6-DoF physics simulator
  - `--mode=hil`: runs the exact same Rust GNC binary in Hardware-in-the-Loop bench mode
- Non-blocking UDP telemetry stream to `127.0.0.1:8080` remains active in both modes for live monitoring with `dashboard.py`.

### 5. Sim-to-Real Robustness & Navigation Hardening
- C++ realistic plant models (`include/physics/sensor_actuator_models.hpp`, `src/physics/sensor_actuator_models.cpp`):
  - Second-order fin/TVC actuator dynamics with slew-rate limiters, mechanical saturation, and single-fin jam injection
  - Gyro bias random-walk drift and accelerometer vibration noise
  - Zero-allocation 10–20 ms sensor latency ring-buffers
  - Wind-shear disturbances and GPS dropout/spoofing injection hooks
- Rust reconfigurable 4-fin cruciform Control Allocation (`gnc_rust/src/control/control_allocation.rs`) compensating when a single fin jams.
- ES-EKF Mahalanobis innovation gating & IMU spike rejection (`gnc_rust/src/navigation/kalman_filter.rs`) rejecting spoofed GNSS jumps and sensor spikes in favor of inertial dead-reckoning.

### 6. Flight Data Recorder, Parser & Monte Carlo Runner
- Lock-free, zero-allocation SPSC ring-buffer binary Flight Data Recorder (`drivers_c/flight_recorder.h/.c`, `FDR1` format, 1 kHz / 1 ms logging).
- Python log parser and UDP replayer (`tools/flight_log_parser.py`) to export CSV/JSON or replay logs to `dashboard.py` over `127.0.0.1:8080`.
- Automated headless Monte Carlo runner (`tests/monte_carlo_runner.cpp`) running 10,000+ randomized wind, fin-jam, and GPS-spoofing trials with CEP50/CEP95 and stability pass/fail reporting.

## Project Layout

- `src/`, `include/`, `drivers_c/` — C++ simulation core, headers, HAL codecs, watchdog, and binary flight recorder.
- `gnc_rust/` — `#![no_std]`-capable Rust GNC, control, navigation, TMR, and safety crate.
- `tests/` — `sitl_harness.cpp`, `monte_carlo_runner.cpp`, and Python validation scripts.
- `tools/` — `flight_log_parser.py` and `plot_flight_telemetry.py`.
- `dashboard.py` — Streamlit live UDP telemetry dashboard (`127.0.0.1:8080`).
- `ai_brain/` — Python Gym environment and training entry point.
- `data/` — aerodynamic CFD tables and test trajectories.
- `research_core/` — standalone C++ environmental research library and tests.

## Run the Dashboard & Log Replay

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m streamlit run dashboard.py
```

Replay a recorded `FDR1` flight log or export CSV/JSON:

```powershell
python tools/flight_log_parser.py flight_fdr.bin --csv out.csv --json out.json
python tools/flight_log_parser.py flight_fdr.bin --replay --host 127.0.0.1 --port 8080
```

## Verification Commands

1. **Rust GNC unit tests & fuzz checks** (run inside `gnc_rust/`):
   ```bash
   cargo test
   cargo check --no-default-features
   ```

2. **Root C++/Rust build, SITL harness, and 10,000-run Monte Carlo**:
   ```bash
   cmake -S . -B build_wsl -DCMAKE_BUILD_TYPE=Release
   cmake --build build_wsl --parallel 4
   ./build_wsl/hybrid_sim --mode=sim   # or --mode=hil
   ./build_wsl/sitl_harness
   ./build_wsl/monte_carlo_runner --runs=10000
   ```

3. **Standalone `research_core` build and CTest**:
   ```powershell
   cmake -S research_core -B research_core/build -DCMAKE_BUILD_TYPE=Release
   cmake --build research_core/build --config Release
   ctest --test-dir research_core/build -C Release --output-on-failure
   ```
   (On Windows without MSVC/NMake, add `-G "MinGW Makefiles"`.)
