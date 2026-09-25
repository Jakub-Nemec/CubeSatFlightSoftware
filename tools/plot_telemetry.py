#!/usr/bin/env python3
"""
plot_telemetry.py — Generate a 5-panel diagnostic plot from CubeSat telemetry CSV.

Usage:
    python tools/plot_telemetry.py [--csv PATH] [--out PATH]
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
MODE_LABELS = {0: "DETUMBLING", 1: "SAFE", 2: "COARSE", 3: "FINE"}
DEFAULT_CSV = Path(__file__).resolve().parent.parent / "telemetry" / "telemetry.csv"
DEFAULT_OUT = Path(__file__).resolve().parent.parent / "telemetry" / "telemetry.png"


def load_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    required = {
        "timestamp",
        "ox", "oy", "oz",
        "qw", "qx", "qy", "qz",
        "qw_est", "qx_est", "qy_est", "qz_est",
        "mode",
    }
    missing = required - set(df.columns)
    if missing:
        sys.exit(f"ERROR: CSV is missing columns: {missing}")
    return df


def quaternion_norm(df: pd.DataFrame) -> np.ndarray:
    return np.sqrt(df["qw"] ** 2 + df["qx"] ** 2 + df["qy"] ** 2 + df["qz"] ** 2)


def angular_velocity_magnitude(df: pd.DataFrame) -> np.ndarray:
    return np.sqrt(df["ox"] ** 2 + df["oy"] ** 2 + df["oz"] ** 2)


def attitude_error_deg(df: pd.DataFrame) -> np.ndarray:
    """Angle between true quaternion q and estimated quaternion q_est (degrees)."""
    # q_err = q_est^{-1} * q  → scalar part gives cos(theta/2)
    # For unit quaternions: q_est^{-1} = [qw_est, -qx_est, -qy_est, -qz_est]
    dot = (
        df["qw"].values * df["qw_est"].values
        + df["qx"].values * df["qx_est"].values
        + df["qy"].values * df["qy_est"].values
        + df["qz"].values * df["qz_est"].values
    )
    # Clamp to [-1, 1] to guard against floating-point overshoot
    dot = np.clip(np.abs(dot), 0.0, 1.0)
    angle_rad = 2.0 * np.arccos(dot)
    return np.degrees(angle_rad)


def plot(df: pd.DataFrame, out_path: Path) -> None:
    t = df["timestamp"].values
    omega_mag = angular_velocity_magnitude(df)
    q_norm = quaternion_norm(df)
    err_deg = attitude_error_deg(df)
    mode = df["mode"].values

    # Reaction wheel speeds (may not be present in older CSV files)
    has_wheels = {"rw_x", "rw_y", "rw_z"}.issubset(df.columns)

    n_panels = 5 if has_wheels else 4
    fig, axes = plt.subplots(n_panels, 1, figsize=(12, 4 * n_panels), constrained_layout=True)
    fig.suptitle("CubeSat ADCS Telemetry", fontsize=14, fontweight="bold")

    # --- Panel 1: Angular velocity magnitude ---
    ax = axes[0]
    ax.plot(t, omega_mag, color="steelblue", linewidth=1.2, label="|ω|")
    ax.axhline(0.02, color="tomato", linestyle="--", linewidth=0.9, label="0.02 rad/s detumble threshold")
    ax.set_ylabel("|ω|  (rad/s)")
    ax.set_title("Angular Velocity Magnitude (Detumbling Curve)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t[0], t[-1])

    # --- Panel 2: Quaternion norm ---
    ax = axes[1]
    ax.plot(t, q_norm, color="darkorange", linewidth=1.2)
    ax.axhline(1.0, color="gray", linestyle="--", linewidth=0.8, label="ideal = 1")
    ax.set_ylabel("‖q‖")
    ax.set_title("True Quaternion Norm (should remain ≈ 1)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t[0], t[-1])
    # Tight y-axis around 1 for visibility
    margin = max(0.005, (q_norm.max() - q_norm.min()) * 1.2)
    ax.set_ylim(1.0 - margin, 1.0 + margin)

    # --- Panel 3: Attitude error ---
    ax = axes[2]
    ax.plot(t, err_deg, color="purple", linewidth=1.2, label="Attitude error")
    ax.axhline(5.0, color="tomato", linestyle="--", linewidth=0.9, label="5° EKF threshold")
    ax.set_ylabel("Error (deg)")
    ax.set_title("Attitude Error Between True and Estimated Quaternion")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_xlim(t[0], t[-1])

    # --- Panel 4: Reaction wheel speeds (if available) ---
    if has_wheels:
        ax = axes[3]
        ax.plot(t, df["rw_x"].values, linewidth=1.0, label="Wheel X", color="steelblue")
        ax.plot(t, df["rw_y"].values, linewidth=1.0, label="Wheel Y", color="darkorange")
        ax.plot(t, df["rw_z"].values, linewidth=1.0, label="Wheel Z", color="purple")
        ax.axhline(600.0, color="tomato", linestyle="--", linewidth=0.9, label="±600 rad/s max")
        ax.axhline(-600.0, color="tomato", linestyle="--", linewidth=0.9)
        ax.set_ylabel("Speed (rad/s)")
        ax.set_title("Reaction Wheel Speeds (momentum desaturation active in FINE_POINTING)")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.set_xlim(t[0], t[-1])

    # --- Panel 5 (or 4): ADCS mode step plot ---
    ax = axes[4] if has_wheels else axes[3]
    ax.step(t, mode, where="post", color="seagreen", linewidth=1.5)
    ax.set_yticks(list(MODE_LABELS.keys()))
    ax.set_yticklabels([f"{k} — {v}" for k, v in MODE_LABELS.items()], fontsize=8)
    ax.set_ylabel("Mode")
    ax.set_title("ADCS Mode")
    ax.set_xlabel("Time (s)")
    ax.grid(True, alpha=0.3, axis="x")
    ax.set_xlim(t[0], t[-1])
    ax.set_ylim(-0.5, max(MODE_LABELS.keys()) + 0.5)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot CubeSat telemetry CSV.")
    parser.add_argument("--csv", type=Path, default=DEFAULT_CSV, help="Path to telemetry CSV")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="Output PNG path")
    args = parser.parse_args()

    if not args.csv.exists():
        sys.exit(f"ERROR: CSV file not found: {args.csv}")

    df = load_csv(args.csv)
    plot(df, args.out)


if __name__ == "__main__":
    main()
