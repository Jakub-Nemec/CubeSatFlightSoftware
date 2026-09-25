#!/usr/bin/env python3
"""
mission_replay.py — Pretty-print a timestamped event log from CubeSat telemetry CSV.

Events detected:
  - Mode transitions (mode column changes value)
  - Fault events (fault column becomes 1)
  - Detumbling completion (first time |ω| < 0.05 rad/s)
  - EKF convergence (first time attitude error < 5°)

Usage:
    python tools/mission_replay.py [--csv PATH]
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
MODE_NAMES = {0: "DETUMBLING", 1: "SAFE", 2: "COARSE", 3: "FINE"}
OMEGA_DETUMBLE_THRESHOLD = 0.02   # rad/s (ModeThresholds::detumbleExitRate)
ATTITUDE_EKF_THRESHOLD = 5.0      # degrees
# Bit i of the fault_mask column = FaultType value i + 1 (see FaultManager.h)
FAULT_BITS = ["GYRO_FAILURE", "MAG_FAILURE", "SUN_FAILURE", "WHEEL_SATURATED",
              "WHEEL_FAILURE", "WATCHDOG", "STAR_TRACKER_FAILURE"]
DEFAULT_CSV = Path(__file__).resolve().parent.parent / "telemetry" / "telemetry.csv"

# ANSI colour codes (gracefully disabled if stdout is not a TTY)
_USE_COLOUR = sys.stdout.isatty()


def _colour(code: str, text: str) -> str:
    if not _USE_COLOUR:
        return text
    return f"\033[{code}m{text}\033[0m"


def cyan(t: str) -> str:
    return _colour("36", t)


def yellow(t: str) -> str:
    return _colour("33", t)


def red(t: str) -> str:
    return _colour("31", t)


def green(t: str) -> str:
    return _colour("32", t)


def bold(t: str) -> str:
    return _colour("1", t)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def load_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    required = {"timestamp", "ox", "oy", "oz", "qw", "qx", "qy", "qz",
                "qw_est", "qx_est", "qy_est", "qz_est", "mode", "fault"}
    missing = required - set(df.columns)
    if missing:
        sys.exit(f"ERROR: CSV is missing columns: {missing}")
    return df


def decode_fault_mask(mask: int) -> str:
    names = [name for i, name in enumerate(FAULT_BITS) if mask & (1 << i)]
    return ", ".join(names) if names else "none"


def omega_magnitude(df: pd.DataFrame) -> np.ndarray:
    return np.sqrt(df["ox"] ** 2 + df["oy"] ** 2 + df["oz"] ** 2)


def attitude_error_deg(df: pd.DataFrame) -> np.ndarray:
    dot = (
        df["qw"].values * df["qw_est"].values
        + df["qx"].values * df["qx_est"].values
        + df["qy"].values * df["qy_est"].values
        + df["qz"].values * df["qz_est"].values
    )
    dot = np.clip(np.abs(dot), 0.0, 1.0)
    return np.degrees(2.0 * np.arccos(dot))


# ---------------------------------------------------------------------------
# Event collection
# ---------------------------------------------------------------------------

def collect_events(df: pd.DataFrame) -> list[tuple[float, str, str]]:
    """Return list of (timestamp, category, description) tuples sorted by time."""
    events: list[tuple[float, str, str]] = []
    timestamps = df["timestamp"].values
    modes = df["mode"].values
    faults = df["fault"].values
    omega = omega_magnitude(df)
    err = attitude_error_deg(df)

    # --- Mode transitions ---
    for i in range(1, len(df)):
        prev_mode = int(modes[i - 1])
        curr_mode = int(modes[i])
        if curr_mode != prev_mode:
            prev_name = MODE_NAMES.get(prev_mode, f"MODE_{prev_mode}")
            curr_name = MODE_NAMES.get(curr_mode, f"MODE_{curr_mode}")
            events.append((
                float(timestamps[i]),
                "MODE",
                f"Mode transition  {prev_name} → {curr_name}",
            ))

    # --- Fault events (raised and cleared edges) ---
    masks = df["fault_mask"].values if "fault_mask" in df.columns else None
    for i in range(len(df)):
        prev_fault = int(faults[i - 1]) if i > 0 else 0
        curr_fault = int(faults[i])
        if curr_fault == prev_fault:
            continue
        if curr_fault == 1:
            detail = f"  [{decode_fault_mask(int(masks[i]))}]" if masks is not None else ""
            events.append((float(timestamps[i]), "FAULT", f"Fault flag raised{detail}"))
        else:
            events.append((float(timestamps[i]), "FAULT", "Fault cleared"))

    # --- Detumbling completion ---
    detumble_indices = np.where(omega < OMEGA_DETUMBLE_THRESHOLD)[0]
    if len(detumble_indices) > 0:
        idx = int(detumble_indices[0])
        events.append((
            float(timestamps[idx]),
            "DETUMBLE",
            f"Detumbling complete  |ω| = {omega[idx]:.4f} rad/s  (< {OMEGA_DETUMBLE_THRESHOLD} rad/s)",
        ))

    # --- EKF convergence ---
    conv_indices = np.where(err < ATTITUDE_EKF_THRESHOLD)[0]
    if len(conv_indices) > 0:
        idx = int(conv_indices[0])
        events.append((
            float(timestamps[idx]),
            "EKF",
            f"EKF converged  attitude error = {err[idx]:.2f}°  (< {ATTITUDE_EKF_THRESHOLD}°)",
        ))

    events.sort(key=lambda e: e[0])
    return events


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------

CATEGORY_FORMATTERS = {
    "MODE":     lambda desc: yellow(f"[MODE    ]  {desc}"),
    "FAULT":    lambda desc: red(   f"[FAULT   ]  {desc}"),
    "DETUMBLE": lambda desc: green( f"[DETUMBLE]  {desc}"),
    "EKF":      lambda desc: cyan(  f"[EKF     ]  {desc}"),
}


def print_event_log(events: list[tuple[float, str, str]], total_rows: int) -> None:
    print(bold("=" * 72))
    print(bold("  CubeSat Mission Event Replay"))
    print(bold("=" * 72))
    print(f"  Total telemetry rows: {total_rows}\n")

    if not events:
        print("  (no events detected)")
    else:
        for ts, category, desc in events:
            ts_str = cyan(f"t = {ts:10.3f} s")
            formatter = CATEGORY_FORMATTERS.get(category, lambda d: d)
            print(f"  {ts_str}   {formatter(desc)}")

    print(bold("=" * 72))
    print(f"  {len(events)} event(s) logged.")
    print(bold("=" * 72))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description="Replay CubeSat mission events from telemetry.")
    parser.add_argument("--csv", type=Path, default=DEFAULT_CSV, help="Path to telemetry CSV")
    args = parser.parse_args()

    if not args.csv.exists():
        sys.exit(f"ERROR: CSV file not found: {args.csv}")

    df = load_csv(args.csv)
    events = collect_events(df)
    print_event_log(events, total_rows=len(df))


if __name__ == "__main__":
    main()
