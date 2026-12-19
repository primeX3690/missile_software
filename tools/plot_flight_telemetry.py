#!/usr/bin/env python3
"""
Binary telemetry blackbox decoder and plotter for aero_gnc_sim.
Reads packed 196-byte BlackboxFrame records from flight_log.bin and generates
trajectory, Mach/AoA, hinge-moment, and interlock state transition plots.
"""

import argparse
import math
import os
import struct
import sys

try:
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError as exc:
    print(f"ERROR: Missing Python plotting dependency: {exc}", file=sys.stderr)
    sys.exit(1)

FRAME_FMT = "<24d4B"
FRAME_SIZE = struct.calcsize(FRAME_FMT)
assert FRAME_SIZE == 196, f"Expected 196-byte frame, got {FRAME_SIZE}"

STATE_LABELS = {0: "STANDBY", 1: "PRE_ACTIVE", 2: "ACTIVE_TERMINAL", 3: "HALTED"}


def decode_blackbox(bin_path: str):
    with open(bin_path, "rb") as f:
        raw = f.read()

    n_frames = len(raw) // FRAME_SIZE
    if n_frames == 0:
        raise ValueError(f"No complete {FRAME_SIZE}-byte frames found in {bin_path}")

    data = {
        "t": np.zeros(n_frames),
        "x": np.zeros(n_frames), "y": np.zeros(n_frames), "z": np.zeros(n_frames),
        "vx": np.zeros(n_frames), "vy": np.zeros(n_frames), "vz": np.zeros(n_frames),
        "pitch_deg": np.zeros(n_frames),
        "mach": np.zeros(n_frames),
        "aoa_deg": np.zeros(n_frames),
        "beta_deg": np.zeros(n_frames),
        "hinge_pitch": np.zeros(n_frames),
        "hinge_yaw": np.zeros(n_frames),
        "ekf_innov": np.zeros(n_frames),
        "apn_norm": np.zeros(n_frames),
        "gnss_lost": np.zeros(n_frames, dtype=np.int32),
        "state": np.zeros(n_frames, dtype=np.int32),
        "fts_reason": np.zeros(n_frames, dtype=np.int32),
    }

    for i in range(n_frames):
        vals = struct.unpack_from(FRAME_FMT, raw, i * FRAME_SIZE)
        (
            t, x, y, z, vx, vy, vz,
            qw, qx, qy, qz, _p, _q, _r,
            mach, aoa, beta, _hr, hp, hy,
            innov, ax, ay, az,
            gnss_lost, state, fts_reason, _res
        ) = vals
        sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        data["t"][i] = t
        data["x"][i] = x
        data["y"][i] = y
        data["z"][i] = z
        data["vx"][i] = vx
        data["vy"][i] = vy
        data["vz"][i] = vz
        data["pitch_deg"][i] = math.degrees(math.asin(sinp))
        data["mach"][i] = mach
        data["aoa_deg"][i] = math.degrees(aoa)
        data["beta_deg"][i] = math.degrees(beta)
        data["hinge_pitch"][i] = hp
        data["hinge_yaw"][i] = hy
        data["ekf_innov"][i] = innov
        data["apn_norm"][i] = math.sqrt(ax * ax + ay * ay + az * az)
        data["gnss_lost"][i] = gnss_lost
        data["state"][i] = state
        data["fts_reason"][i] = fts_reason

    return data


def generate_plots(data, out_dir: str, prefix: str = "flight_telemetry"):
    os.makedirs(out_dir, exist_ok=True)
    t = data["t"]

    # 1. 3D Trajectory & Altitude Profile
    fig = plt.figure(figsize=(12, 5))
    ax1 = fig.add_subplot(121, projection="3d")
    ax1.plot(data["x"], data["y"], data["z"], linewidth=1.8, color="#1f77b4")
    ax1.set_title("3D Flight Trajectory")
    ax1.set_xlabel("X Downrange [m]")
    ax1.set_ylabel("Y Crossrange [m]")
    ax1.set_zlabel("Z Altitude [m]")

    ax2 = fig.add_subplot(122)
    ax2.plot(t, data["z"], label="Altitude [m]", color="#2ca02c")
    ax2.set_title("Altitude vs Time")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Altitude [m]")
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    traj_path = os.path.join(out_dir, f"{prefix}_trajectory.png")
    fig.savefig(traj_path, dpi=150)
    plt.close(fig)

    # 2. Mach, AoA, and Pitch Profile
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(t, data["mach"], color="#d62728")
    axes[0].set_ylabel("Mach")
    axes[0].set_title("Mach Number, Angle of Attack, and Pitch Attitude")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, data["aoa_deg"], label="AoA [deg]", color="#9467bd")
    axes[1].plot(t, data["beta_deg"], label="Beta [deg]", color="#8c564b", linestyle="--")
    axes[1].set_ylabel("Angle [deg]")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, data["pitch_deg"], color="#1f77b4")
    axes[2].set_ylabel("Pitch [deg]")
    axes[2].set_xlabel("Time [s]")
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    aero_path = os.path.join(out_dir, f"{prefix}_mach_aoa.png")
    fig.savefig(aero_path, dpi=150)
    plt.close(fig)

    # 3. Interlock State Transitions, GNSS Loss, and Hinge Moments
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].step(t, data["state"], where="post", color="#17becf", linewidth=2)
    axes[0].set_yticks([0, 1, 2, 3])
    axes[0].set_yticklabels([STATE_LABELS[k] for k in (0, 1, 2, 3)])
    axes[0].set_title("Safety Interlock State, GNSS Health & Fin Hinge Moments")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, data["ekf_innov"], label="ES-EKF Innovation [m]", color="#ff7f0e")
    ax1b = axes[1].twinx()
    ax1b.fill_between(t, 0, data["gnss_lost"], alpha=0.2, color="red", label="GNSS Lost")
    ax1b.set_ylim(-0.1, 1.5)
    axes[1].set_ylabel("Innovation [m]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper left")

    axes[2].plot(t, data["hinge_pitch"], label="Pitch Hinge [Nm]")
    axes[2].plot(t, data["hinge_yaw"], label="Yaw Hinge [Nm]", linestyle="--")
    axes[2].set_ylabel("Hinge Moment [Nm]")
    axes[2].set_xlabel("Time [s]")
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    state_path = os.path.join(out_dir, f"{prefix}_states.png")
    fig.savefig(state_path, dpi=150)
    plt.close(fig)

    return [traj_path, aero_path, state_path]


def main():
    parser = argparse.ArgumentParser(description="Decode and plot aero_gnc_sim binary flight telemetry.")
    parser.add_argument("--input", default="flight_log.bin", help="Path to binary flight log")
    parser.add_argument("--out-dir", default="docs/plots", help="Output directory for PNG plots")
    parser.add_argument("--prefix", default="flight_telemetry", help="Filename prefix for plots")
    args = parser.parse_args()

    data = decode_blackbox(args.input)
    paths = generate_plots(data, args.out_dir, args.prefix)
    print(f"Decoded {len(data['t'])} frames from {args.input}")
    for p in paths:
        print(f"Saved plot: {p}")


if __name__ == "__main__":
    main()
