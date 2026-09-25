#!/usr/bin/env python3
"""
telemetry_dashboard.py — Interactive 2×3 matplotlib dashboard for CubeSat telemetry.

Subplots:
  [0,0] Orbit altitude (km) over time
  [0,1] Angular velocity components (ωx, ωy, ωz)
  [0,2] Quaternion components (qw, qx, qy, qz)
  [1,0] Gyro bias estimate (bx, by, bz)
  [1,1] Attitude error (degrees)
  [1,2] ADCS mode (step plot)

With --live the dashboard polls the CSV every 2 seconds and redraws when the
file modification time changes.

Usage:
    python tools/telemetry_dashboard.py [--csv PATH] [--live]
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from matplotlib.animation import FuncAnimation

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
DEFAULT_CSV = Path(__file__).resolve().parent.parent / "telemetry" / "telemetry.csv"
REFRESH_INTERVAL_MS = 2000   # milliseconds between live polls
MODE_NAMES = {0: "DETUMBLING", 1: "SAFE", 2: "COARSE", 3: "FINE"}

# Mean Earth radius (km) — used to convert position vector magnitude to altitude
EARTH_RADIUS_KM = 6371.0


# ---------------------------------------------------------------------------
# Data helpers
# ---------------------------------------------------------------------------

def load_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    required = {
        "timestamp",
        "px", "py", "pz",
        "ox", "oy", "oz",
        "qw", "qx", "qy", "qz",
        "qw_est", "qx_est", "qy_est", "qz_est",
        "bx_est", "by_est", "bz_est",
        "mode",
    }
    missing = required - set(df.columns)
    if missing:
        sys.exit(f"ERROR: CSV is missing columns: {missing}")
    return df


def compute_altitude_km(df: pd.DataFrame) -> np.ndarray:
    """Derive altitude (km) from position vector magnitude minus Earth's radius."""
    r_m = np.sqrt(df["px"] ** 2 + df["py"] ** 2 + df["pz"] ** 2)
    # Assume position is in metres; convert to km
    return r_m / 1000.0 - EARTH_RADIUS_KM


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
# Drawing
# ---------------------------------------------------------------------------

def draw_all(axes, df: pd.DataFrame) -> None:
    """Clear and redraw all 6 subplots from df."""
    t = df["timestamp"].values
    t0, t1 = t[0], t[-1]

    for ax in axes.flat:
        ax.cla()

    # --- [0,0] Orbit altitude ---
    ax = axes[0, 0]
    alt = compute_altitude_km(df)
    ax.plot(t, alt, color="royalblue", linewidth=1.2)
    ax.set_title("Orbit Altitude")
    ax.set_ylabel("Altitude (km)")
    ax.set_xlabel("Time (s)")
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t0, t1)

    # --- [0,1] Angular velocity components ---
    ax = axes[0, 1]
    ax.plot(t, df["ox"], linewidth=1.0, label="ωx", color="tab:red")
    ax.plot(t, df["oy"], linewidth=1.0, label="ωy", color="tab:green")
    ax.plot(t, df["oz"], linewidth=1.0, label="ωz", color="tab:blue")
    ax.set_title("Angular Velocity")
    ax.set_ylabel("ω (rad/s)")
    ax.set_xlabel("Time (s)")
    ax.legend(loc="upper right", fontsize=7)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t0, t1)

    # --- [0,2] Quaternion components ---
    ax = axes[0, 2]
    ax.plot(t, df["qw"], linewidth=1.0, label="qw", color="tab:purple")
    ax.plot(t, df["qx"], linewidth=1.0, label="qx", color="tab:red")
    ax.plot(t, df["qy"], linewidth=1.0, label="qy", color="tab:green")
    ax.plot(t, df["qz"], linewidth=1.0, label="qz", color="tab:blue")
    ax.set_title("Quaternion Components")
    ax.set_ylabel("Component value")
    ax.set_xlabel("Time (s)")
    ax.legend(loc="upper right", fontsize=7)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t0, t1)

    # --- [1,0] Gyro bias estimate ---
    ax = axes[1, 0]
    ax.plot(t, df["bx_est"], linewidth=1.0, label="bx", color="tab:red")
    ax.plot(t, df["by_est"], linewidth=1.0, label="by", color="tab:green")
    ax.plot(t, df["bz_est"], linewidth=1.0, label="bz", color="tab:blue")
    ax.set_title("Gyro Bias Estimate")
    ax.set_ylabel("Bias (rad/s)")
    ax.set_xlabel("Time (s)")
    ax.legend(loc="upper right", fontsize=7)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t0, t1)

    # --- [1,1] Attitude error ---
    ax = axes[1, 1]
    err = attitude_error_deg(df)
    ax.plot(t, err, color="darkorange", linewidth=1.2)
    ax.axhline(5.0, color="tomato", linestyle="--", linewidth=0.9, label="5° EKF threshold")
    ax.set_title("Attitude Error")
    ax.set_ylabel("Error (deg)")
    ax.set_xlabel("Time (s)")
    ax.legend(loc="upper right", fontsize=7)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t0, t1)

    # --- [1,2] ADCS mode ---
    ax = axes[1, 2]
    ax.step(t, df["mode"], where="post", color="seagreen", linewidth=1.4)
    ax.set_yticks(list(MODE_NAMES.keys()))
    ax.set_yticklabels([f"{k} {v}" for k, v in MODE_NAMES.items()], fontsize=7)
    ax.set_title("ADCS Mode")
    ax.set_ylabel("Mode")
    ax.set_xlabel("Time (s)")
    ax.grid(True, alpha=0.3, axis="x")
    ax.set_xlim(t0, t1)
    ax.set_ylim(-0.5, max(MODE_NAMES.keys()) + 0.5)


# ---------------------------------------------------------------------------
# Live-refresh wrapper
# ---------------------------------------------------------------------------

class LiveDashboard:
    def __init__(self, csv_path: Path, fig, axes) -> None:
        self.csv_path = csv_path
        self.fig = fig
        self.axes = axes
        self._last_mtime: float = 0.0

    def _mtime(self) -> float:
        try:
            return self.csv_path.stat().st_mtime
        except OSError:
            return 0.0

    def update(self, _frame) -> None:
        mtime = self._mtime()
        if mtime == self._last_mtime:
            return
        self._last_mtime = mtime
        try:
            df = load_csv(self.csv_path)
        except Exception as exc:
            print(f"[live] Could not reload CSV: {exc}", file=sys.stderr)
            return
        draw_all(self.axes, df)
        self.fig.canvas.draw_idle()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive CubeSat telemetry dashboard.")
    parser.add_argument("--csv", type=Path, default=DEFAULT_CSV, help="Path to telemetry CSV")
    parser.add_argument(
        "--live",
        action="store_true",
        help="Enable live refresh — replot whenever the CSV file changes",
    )
    args = parser.parse_args()

    if not args.csv.exists():
        sys.exit(f"ERROR: CSV file not found: {args.csv}")

    df = load_csv(args.csv)

    fig, axes = plt.subplots(2, 3, figsize=(16, 9), constrained_layout=True)
    fig.suptitle("CubeSat ADCS Telemetry Dashboard", fontsize=13, fontweight="bold")

    draw_all(axes, df)

    if args.live:
        print(f"[live] Watching {args.csv} — refresh every {REFRESH_INTERVAL_MS / 1000:.1f} s")
        dashboard = LiveDashboard(args.csv, fig, axes)
        dashboard._last_mtime = args.csv.stat().st_mtime
        _anim = FuncAnimation(
            fig,
            dashboard.update,
            interval=REFRESH_INTERVAL_MS,
            cache_frame_data=False,
        )
        plt.show()
    else:
        plt.show()


if __name__ == "__main__":
    main()
