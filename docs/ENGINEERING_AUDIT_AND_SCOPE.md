# Engineering audit and safe change scope

## What the source actually contains

The archive is not classified by filename alone. The inspected code includes a tightly connected control path:

- `src/main.cpp` calls `rust_gnc_init` with fixed target coordinates, calls the Rust update loop, converts returned pitch/yaw/roll values into fin deflections, and writes those values through `pwm_set_actuator_deflections`.
- `gnc_rust/src/guidance/guidance_laws.rs` implements a proportional-navigation-style target-relative command calculation.
- `drivers_c/pwm_actuator.c` exposes physical actuator output functions.
- `include/aerodynamics/fin_efficiency.hpp` and `src/aerodynamics/fin_efficiency.cpp` map deflections into forces and moments.

Together these are more than a mention of missiles: they form an autonomous target-guidance-to-actuator chain. Changes that make this chain compile, run, tune, or deploy would materially improve autonomous weapon capability. Those files are therefore preserved byte-for-byte and are not repaired or integrated into an executable here.

## Original findings (preserved, not silently rewritten)

1. `src/main.cpp`: statements before `main()` refer to undeclared `dt`, `state`, and `atm_data`; the main loop then connects target guidance to fin PWM output.
2. `include/physics/eom_solver.hpp`: contains method declarations without the class/type definitions required to be a usable header.
3. `src/physics/eom_solver.cpp`: method definitions have no includes or visible class/namespace context; the mass/inertia update has no validation, and matrix inversion is unchecked.
4. Root `CMakeLists.txt`: links `pthread` and `m` unconditionally and assumes a Rust static library path; it recursively compiles all source and driver files into the same executable.
5. `include/aerodynamics/aero_lookup.hpp`: uses `std::string` without including `<string>`.
6. `src/network/udp_server.cpp`: ignores socket/bind/send errors, has no receive timeout or shutdown path, and sends a fixed telemetry string regardless of input.
7. `gnc_rust/src/navigation/kalman_filter.rs`: currently copies six values into an array; it is not an EKF (no covariance, prediction, measurement update, or Jacobian).
8. `src/physics/atmosphere_1976.cpp`: supports only 0-20 km and is not a complete US Standard Atmosphere 1976 implementation.
9. `src/physics/wind_turbulence.cpp`: fixed seed and no validation for invalid time steps or turbulence intensity.

## Additive work in `research_core/`

A separate, non-weapon environmental research target has been added. It does not include, link, or call the original guidance, fin, PWM, GNC, or actuator modules.

- A documented 0-20 km simplified standard-atmosphere model with explicit input-range validation.
- A seeded first-order Gauss-Markov wind field with timestep and parameter validation.
- CMake/CTest configuration independent of the original root build.
- Deterministic tests for reference atmosphere values, invalid inputs, reproducible wind sequences, and reset behavior.

## Build boundary

Build only `research_core` using the commands in `scripts/build_research_core.ps1` or the README. Do not use the root CMake target as a validation command: it compiles the original integrated guidance/actuator path, which is intentionally not modified or made operational by this update.

## Verification status

The isolated `research_core` target was configured, compiled, and tested with GNU C++ 14.2 and CMake 3.31.1 in a Linux environment. This is not a Windows build, embedded-board validation, real-time certification, or validation of the original hybrid executable.
