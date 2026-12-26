#!/usr/bin/env python3
"""Parse binary Flight Data Recorder (FDR1) logs to CSV/JSON or replay over UDP."""

import argparse
import csv
import json
import socket
import struct
import time
from pathlib import Path

FDR_MAGIC = 0x46445231
FRAME_FMT = "<IIQ15f4B"
FRAME_SIZE = struct.calcsize(FRAME_FMT)
FIELDS = [
    "seq", "timestamp_us",
    "pos_n", "pos_e", "pos_d",
    "vel_n", "vel_e", "vel_d",
    "raw_ax", "raw_ay", "raw_az",
    "raw_gx", "raw_gy", "raw_gz",
    "cmd_pitch", "cmd_yaw", "cmd_roll",
    "tmr_health", "safety_gates", "interlock_state", "reserved",
]


def read_fdr_frames(path: Path):
    data = path.read_bytes()
    frames = []
    for offset in range(0, len(data) - FRAME_SIZE + 1, FRAME_SIZE):
        unpacked = struct.unpack_from(FRAME_FMT, data, offset)
        if unpacked[0] != FDR_MAGIC:
            continue
        frames.append(dict(zip(FIELDS, unpacked[1:])))
    return frames


def export_csv(frames, out_path: Path):
    with out_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(frames)


def export_json(frames, out_path: Path):
    out_path.write_text(json.dumps(frames, indent=2), encoding="utf-8")


def replay_udp(frames, host: str, port: int, rate_hz: float):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    delay = 1.0 / max(1.0, rate_hz)
    for f in frames:
        payload = json.dumps({
            "timestamp_s": f["timestamp_us"] * 1e-6,
            "position": [f["pos_n"], f["pos_e"], -f["pos_d"]],
            "velocity": [f["vel_n"], f["vel_e"], -f["vel_d"]],
            "cmd": [f["cmd_pitch"], f["cmd_yaw"], f["cmd_roll"]],
            "tmr_health": f["tmr_health"],
            "interlock_state": f["interlock_state"],
        }).encode("utf-8")
        sock.sendto(payload, (host, port))
        time.sleep(delay)
    sock.close()


def main():
    parser = argparse.ArgumentParser(description="FDR1 binary flight log parser & UDP replayer")
    parser.add_argument("input", type=Path, help="Input FDR binary file")
    parser.add_argument("--csv", type=Path, help="Export parsed frames to CSV")
    parser.add_argument("--json", type=Path, help="Export parsed frames to JSON")
    parser.add_argument("--replay", action="store_true", help="Replay telemetry over UDP")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--rate-hz", type=float, default=50.0)
    args = parser.parse_args()

    frames = read_fdr_frames(args.input)
    print(f"Parsed {len(frames)} FDR1 frames from {args.input}")
    if args.csv:
        export_csv(frames, args.csv)
        print(f"Wrote CSV -> {args.csv}")
    if args.json:
        export_json(frames, args.json)
        print(f"Wrote JSON -> {args.json}")
    if args.replay:
        replay_udp(frames, args.host, args.port, args.rate_hz)


if __name__ == "__main__":
    main()
