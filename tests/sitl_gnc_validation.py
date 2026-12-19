#!/usr/bin/env python3
"""
Automated headless SITL validation orchestrator for aero_gnc_sim.
Runs the compiled C++/Rust SITL harness, decodes flight_log.bin to generate plots,
and produces docs/SITL_VALIDATION_REPORT.md.
"""

import json
import os
import subprocess
import sys
from datetime import datetime, timezone


def run_cmd(cmd, cwd="."):
    print(f"[RUN] {' '.join(cmd)}")
    proc = subprocess.run(cmd, cwd=cwd, text=True, capture_output=True)
    if proc.stdout:
        print(proc.stdout.strip())
    if proc.stderr:
        print(proc.stderr.strip(), file=sys.stderr)
    return proc.returncode


def write_report(metrics: dict, plot_generated: bool, report_path: str):
    u = metrics["unit_tests"]
    t1 = metrics["test1_apn"]
    t2 = metrics["test2_dacg"]
    t3 = metrics["test3_gnss_outage"]
    t4 = metrics["test4_latency_memory"]
    bb = metrics["blackbox"]

    def badge(ok: bool) -> str:
        return "PASS" if ok else "FAIL"

    overall = all([
        u["rk4_quaternion_ok"], u["aero_trilinear_ok"], u["fin_limiter_ok"],
        u["interlock_3gate_ok"], u["geofence_fts_ok"],
        t1["pass"], t2["pass"], t3["pass"], t4["pass"],
    ])

    now_utc = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    md = f"""# SITL Validation Report — `aero_gnc_sim`

- **Generated:** {now_utc}
- **Overall Result:** **{badge(overall)}**
- **Blackbox Telemetry (`flight_log.bin`):** `{bb['frames_written']}` frames written, `{bb['frames_dropped']}` dropped
- **Plots Generated:** `{"Yes (docs/plots/flight_telemetry_*.png)" if plot_generated else "Skipped (missing matplotlib/numpy)"}`

## 1. Unit Test Suite

| Component | Verification | Result |
| --- | --- | --- |
| 6-DoF RK4 Solver | Quaternion norm preservation, full inertia cross-coupling & CG shift | **{badge(u['rk4_quaternion_ok'])}** |
| CFD Trilinear Aero | Loaded `data/aero_cfd_matrix.dat` & interpolated `(Mach, α, β)` | **{badge(u['aero_trilinear_ok'])}** |
| Dynamic Fin-Stall Limiter | Clamped deflection & hinge moment under high dynamic pressure | **{badge(u['fin_limiter_ok'])}** |
| 3-Gate Safety Interlock | `STANDBY → PRE_ACTIVE → ACTIVE_TERMINAL` + permanent `HALTED` lockout | **{badge(u['interlock_3gate_ok'])}** |
| 3D Range Geofence / FTS | Cylindrical boundary breach zeroes thrust & latches aero-brake | **{badge(u['geofence_fts_ok'])}** |

## 2. Extreme Aerospace SITL Scenarios

| Test Case | Key Metric | Requirement | Measured Value | Result |
| --- | --- | --- | --- | --- |
| **Test 1 — Moving Beacon Tracking (APN)** | Terminal Miss Distance (CEP) | `< 1.5 m` | `{t1['miss_distance_m']:.4f} m` | **{badge(t1['pass'])}** |
| **Test 2 — Orbit-to-Vertical-Descent (DACG)** | Terminal Pitch Angle / Stability | `85°–90°`, no gimbal lock/stall | `{t2['terminal_pitch_deg']:.2f}°` (gimbal-free={t2['gimbal_lock_free']}, stall-free={t2['fin_stall_free']}) | **{badge(t2['pass'])}** |
| **Test 3 — Total GNSS Outage (10s + 15 m/s gust)** | Dead-Reckoning CEP | `< 5.0 m` | `{t3['cep_m']:.4f} m` (GNSS lost active={t3['gnss_lost_activated']}) | **{badge(t3['pass'])}** |
| **Test 4 — FFI Latency, Determinism & Memory** | Worst-case tick / Heap allocs (10k ticks) | `< 100 µs` / `0 allocs` | max `{t4['max_us']:.3f} µs`, p99 `{t4['p99_us']:.3f} µs`, mean `{t4['mean_us']:.3f} µs`, allocs `{t4['heap_allocs']}` | **{badge(t4['pass'])}** |

## 3. Telemetry Artifacts

- Binary flight log: `flight_log.bin` (packed 196-byte SPSC ring buffer frames)
- Trajectory plot: `docs/plots/flight_telemetry_trajectory.png`
- Mach / AoA / Pitch plot: `docs/plots/flight_telemetry_mach_aoa.png`
- Safety State / GNSS / Hinge Moment plot: `docs/plots/flight_telemetry_states.png`
"""
    os.makedirs(os.path.dirname(report_path), exist_ok=True)
    with open(report_path, "w", encoding="utf-8") as f:
        f.write(md)
    print(f"Wrote validation report: {report_path}")


def main():
    harness = os.environ.get("SITL_HARNESS", "./build/sitl_harness")
    if not os.path.exists(harness):
        print(f"ERROR: SITL harness not found at {harness}", file=sys.stderr)
        sys.exit(2)

    rc = run_cmd([harness])
    results_path = "tests/sitl_results.json"
    if not os.path.exists(results_path):
        print(f"ERROR: Missing {results_path}", file=sys.stderr)
        sys.exit(2)

    with open(results_path, "r", encoding="utf-8") as f:
        metrics = json.load(f)

    plot_ok = False
    if os.path.exists("flight_log.bin") and os.path.exists("tools/plot_flight_telemetry.py"):
        plot_rc = run_cmd([sys.executable, "tools/plot_flight_telemetry.py", "--input", "flight_log.bin", "--out-dir", "docs/plots"])
        plot_ok = (plot_rc == 0)

    write_report(metrics, plot_ok, "docs/SITL_VALIDATION_REPORT.md")
    sys.exit(rc)


if __name__ == "__main__":
    main()
