#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plot and analyze sim2real joint log CSV.

Input CSV format expected:
time,
<joint>_q,
<joint>_dq,
<joint>_tau_cmd_est,
<joint>_tau_est,
...

Optional:
--limit-yaml config/pm01.yaml
If the YAML contains env_joint_names, torque_limit and safe_ratio, the script will:
1. draw safe/hard torque lines on torque plots;
2. generate torque_safety_summary.csv with exceed statistics.

Example:
python plot/plot_sim2real_joint_log.py \
    log/20260615_1740_k2_real/sim2real_joint_log.csv \
    --limit-yaml /home/ubuntu/Work/policy_deploy/config/k2.yaml \
    --start 54.8 \
    --end 55.8
"""

import argparse
import os
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def parse_args():
    parser = argparse.ArgumentParser(
        description="Plot each robot joint from sim2real_joint_log.csv and summarize torque safety."
    )
    parser.add_argument("csv_path", help="Path to sim2real_joint_log.csv")
    parser.add_argument(
        "--out-dir",
        default=None,
        help="Output directory. Default: <csv_stem>_plots next to the CSV.",
    )
    parser.add_argument(
        "--limit-yaml",
        default=None,
        help="Optional robot YAML containing env_joint_names, torque_limit, safe_ratio.",
    )
    parser.add_argument(
        "--start",
        type=float,
        default=None,
        help="Optional start time in seconds.",
    )
    parser.add_argument(
        "--end",
        type=float,
        default=None,
        help="Optional end time in seconds.",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=150,
        help="Saved figure DPI.",
    )
    parser.add_argument(
        "--no-show-target-lines",
        action="store_true",
        help="Do not draw torque limit lines even if --limit-yaml is provided.",
    )
    return parser.parse_args()


def find_joint_names(columns: List[str]) -> List[str]:
    """Find joints that have all required columns."""
    joints = []
    for col in columns:
        if not col.endswith("_q"):
            continue
        joint = col[:-2]
        required = [
            f"{joint}_q",
            f"{joint}_dq",
            f"{joint}_tau_cmd_est",
            f"{joint}_tau_est",
        ]
        if all(c in columns for c in required):
            joints.append(joint)
    return joints


def load_torque_limits_from_yaml(yaml_path: Optional[str]) -> Tuple[Dict[str, float], Dict[str, float]]:
    """
    Returns:
      hard_limit_by_joint, safe_limit_by_joint

    If YAML is unavailable or incomplete, returns empty dicts.
    """
    if yaml_path is None:
        return {}, {}

    try:
        import yaml
    except ImportError:
        print("[WARN] PyYAML is not installed. Skip torque limit lines.")
        print("       Install with: pip install pyyaml")
        return {}, {}

    yaml_path = Path(yaml_path)
    if not yaml_path.exists():
        print(f"[WARN] limit yaml not found: {yaml_path}")
        return {}, {}

    with open(yaml_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    env_joint_names = cfg.get("env_joint_names", None)
    torque_limit = cfg.get("torque_limit", None)
    safe_ratio = cfg.get("safe_ratio", None)

    if env_joint_names is None or torque_limit is None:
        print("[WARN] YAML does not contain env_joint_names and torque_limit. Skip torque limit lines.")
        return {}, {}

    if safe_ratio is None:
        safe_ratio = [1.0] * len(torque_limit)

    if not (len(env_joint_names) == len(torque_limit) == len(safe_ratio)):
        print(
            "[WARN] YAML length mismatch: "
            f"env_joint_names={len(env_joint_names)}, "
            f"torque_limit={len(torque_limit)}, safe_ratio={len(safe_ratio)}. "
            "Skip torque limit lines."
        )
        return {}, {}

    hard = {name: float(limit) for name, limit in zip(env_joint_names, torque_limit)}
    safe = {
        name: float(limit) * float(ratio)
        for name, limit, ratio in zip(env_joint_names, torque_limit, safe_ratio)
    }
    return hard, safe


def estimate_dt(time: np.ndarray) -> float:
    if len(time) < 2:
        return 0.0
    diffs = np.diff(time)
    diffs = diffs[np.isfinite(diffs)]
    diffs = diffs[diffs > 0]
    if len(diffs) == 0:
        return 0.0
    return float(np.median(diffs))


def count_exceed_episodes(mask: np.ndarray, dt: float) -> Tuple[int, float, float]:
    """
    Returns:
      episode_count, total_duration_s, longest_duration_s
    """
    if len(mask) == 0:
        return 0, 0.0, 0.0

    mask = np.asarray(mask, dtype=bool)
    starts = np.where(mask & np.r_[True, ~mask[:-1]])[0]
    ends = np.where(mask & np.r_[~mask[1:], True])[0]

    durations = (ends - starts + 1) * dt
    episode_count = int(len(starts))
    total_duration = float(durations.sum()) if len(durations) else 0.0
    longest_duration = float(durations.max()) if len(durations) else 0.0
    return episode_count, total_duration, longest_duration


def percentile_abs(x: pd.Series, q: float) -> float:
    values = np.abs(pd.to_numeric(x, errors="coerce").to_numpy(dtype=float))
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return np.nan
    return float(np.percentile(values, q))


def rms(x: pd.Series) -> float:
    values = pd.to_numeric(x, errors="coerce").to_numpy(dtype=float)
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return np.nan
    return float(np.sqrt(np.mean(values * values)))


def make_summary(
    df: pd.DataFrame,
    joints: List[str],
    hard_limit: Dict[str, float],
    safe_limit: Dict[str, float],
) -> pd.DataFrame:
    time = df["time"].to_numpy(dtype=float)
    dt = estimate_dt(time)

    rows = []
    for joint in joints:
        tau_cmd = pd.to_numeric(df[f"{joint}_tau_cmd_est"], errors="coerce")
        tau_motor = pd.to_numeric(df[f"{joint}_tau_est"], errors="coerce")
        dq = pd.to_numeric(df[f"{joint}_dq"], errors="coerce")

        row = {
            "joint": joint,
            "samples": len(df),
            "duration_s": float(time[-1] - time[0]) if len(time) >= 2 else 0.0,
            "dt_median_s": dt,
            "max_abs_dq": percentile_abs(dq, 100),
            "max_abs_tau_cmd_est": percentile_abs(tau_cmd, 100),
            "p95_abs_tau_cmd_est": percentile_abs(tau_cmd, 95),
            "p99_abs_tau_cmd_est": percentile_abs(tau_cmd, 99),
            "p999_abs_tau_cmd_est": percentile_abs(tau_cmd, 99.9),
            "rms_tau_cmd_est": rms(tau_cmd),
            "max_abs_tau_motor_est": percentile_abs(tau_motor, 100),
            "p95_abs_tau_motor_est": percentile_abs(tau_motor, 95),
            "p99_abs_tau_motor_est": percentile_abs(tau_motor, 99),
            "p999_abs_tau_motor_est": percentile_abs(tau_motor, 99.9),
            "rms_tau_motor_est": rms(tau_motor),
        }

        hard = hard_limit.get(joint, np.nan)
        safe = safe_limit.get(joint, np.nan)
        row["hard_limit"] = hard
        row["safe_limit"] = safe

        if np.isfinite(safe) and safe > 0:
            cmd_safe_mask = np.abs(tau_cmd.to_numpy(dtype=float)) > safe
            motor_safe_mask = np.abs(tau_motor.to_numpy(dtype=float)) > safe

            ep, total, longest = count_exceed_episodes(cmd_safe_mask, dt)
            row["cmd_safe_exceed_episodes"] = ep
            row["cmd_safe_exceed_total_s"] = total
            row["cmd_safe_exceed_longest_s"] = longest
            row["cmd_safe_exceed_pct"] = 100.0 * total / max(row["duration_s"], 1e-9)

            ep, total, longest = count_exceed_episodes(motor_safe_mask, dt)
            row["motor_safe_exceed_episodes"] = ep
            row["motor_safe_exceed_total_s"] = total
            row["motor_safe_exceed_longest_s"] = longest
            row["motor_safe_exceed_pct"] = 100.0 * total / max(row["duration_s"], 1e-9)

            row["max_cmd_to_safe_ratio"] = row["max_abs_tau_cmd_est"] / safe
            row["p99_cmd_to_safe_ratio"] = row["p99_abs_tau_cmd_est"] / safe
            row["max_motor_to_safe_ratio"] = row["max_abs_tau_motor_est"] / safe
            row["p99_motor_to_safe_ratio"] = row["p99_abs_tau_motor_est"] / safe

        if np.isfinite(hard) and hard > 0:
            cmd_hard_mask = np.abs(tau_cmd.to_numpy(dtype=float)) > hard
            motor_hard_mask = np.abs(tau_motor.to_numpy(dtype=float)) > hard

            ep, total, longest = count_exceed_episodes(cmd_hard_mask, dt)
            row["cmd_hard_exceed_episodes"] = ep
            row["cmd_hard_exceed_total_s"] = total
            row["cmd_hard_exceed_longest_s"] = longest
            row["cmd_hard_exceed_pct"] = 100.0 * total / max(row["duration_s"], 1e-9)

            ep, total, longest = count_exceed_episodes(motor_hard_mask, dt)
            row["motor_hard_exceed_episodes"] = ep
            row["motor_hard_exceed_total_s"] = total
            row["motor_hard_exceed_longest_s"] = longest
            row["motor_hard_exceed_pct"] = 100.0 * total / max(row["duration_s"], 1e-9)

            row["max_cmd_to_hard_ratio"] = row["max_abs_tau_cmd_est"] / hard
            row["p99_cmd_to_hard_ratio"] = row["p99_abs_tau_cmd_est"] / hard
            row["max_motor_to_hard_ratio"] = row["max_abs_tau_motor_est"] / hard
            row["p99_motor_to_hard_ratio"] = row["p99_abs_tau_motor_est"] / hard

        rows.append(row)

    return pd.DataFrame(rows)


def plot_joint(
    df: pd.DataFrame,
    joint: str,
    out_dir: Path,
    hard_limit: Dict[str, float],
    safe_limit: Dict[str, float],
    dpi: int,
    show_limit_lines: bool,
):
    time = df["time"]

    q = df[f"{joint}_q"]
    dq = df[f"{joint}_dq"]
    tau_cmd = df[f"{joint}_tau_cmd_est"]
    tau_motor = df[f"{joint}_tau_est"]

    # One image per joint, three panels for readable units.
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)

    axes[0].plot(time, q, label="q")
    axes[0].set_ylabel("Position (rad)")
    axes[0].legend(loc="best")
    axes[0].grid(True)

    axes[1].plot(time, dq, label="dq")
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[1].legend(loc="best")
    axes[1].grid(True)

    axes[2].plot(time, tau_cmd, label="tau_cmd_est")
    axes[2].plot(time, tau_motor, label="tau_motor_est")

    if show_limit_lines:
        safe = safe_limit.get(joint, None)
        hard = hard_limit.get(joint, None)

        if safe is not None and np.isfinite(safe):
            axes[2].axhline(safe, linestyle="--", label="+safe")
            axes[2].axhline(-safe, linestyle="--", label="-safe")

        if hard is not None and np.isfinite(hard):
            axes[2].axhline(hard, linestyle=":", label="+hard")
            axes[2].axhline(-hard, linestyle=":", label="-hard")

    axes[2].set_ylabel("Torque (Nm)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best")
    axes[2].grid(True)

    fig.suptitle(joint)
    fig.tight_layout()

    safe_name = joint.replace("/", "_")
    fig.savefig(out_dir / f"{safe_name}.png", dpi=dpi)
    plt.close(fig)


def main():
    args = parse_args()

    csv_path = Path(args.csv_path)
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    out_dir = Path(args.out_dir) if args.out_dir else csv_path.with_suffix("").parent / (csv_path.stem + "_plots")
    out_dir.mkdir(parents=True, exist_ok=True)

    df = pd.read_csv(csv_path)

    if "time" not in df.columns:
        raise RuntimeError("CSV must contain a 'time' column.")

    df["time"] = pd.to_numeric(df["time"], errors="coerce")
    df = df.dropna(subset=["time"]).copy()

    if args.start is not None:
        df = df[df["time"] >= args.start]
    if args.end is not None:
        df = df[df["time"] <= args.end]

    if len(df) == 0:
        raise RuntimeError("No data after time filtering.")

    joints = find_joint_names(list(df.columns))
    if not joints:
        raise RuntimeError("No valid joint columns found. Expected <joint>_q/_dq/_tau_cmd_est/_tau_est.")

    hard_limit, safe_limit = load_torque_limits_from_yaml(args.limit_yaml)
    show_limit_lines = (not args.no_show_target_lines) and bool(hard_limit or safe_limit)

    for joint in joints:
        plot_joint(df, joint, out_dir, hard_limit, safe_limit, args.dpi, show_limit_lines)

    summary = make_summary(df, joints, hard_limit, safe_limit)
    summary_path = out_dir / "torque_safety_summary.csv"
    summary.to_csv(summary_path, index=False)

    # Also print a concise ranking to help quick review.
    print(f"Input: {csv_path}")
    print(f"Samples: {len(df)}")
    print(f"Joints: {len(joints)}")
    print(f"Saved plots to: {out_dir}")
    print(f"Saved summary to: {summary_path}")

    cols = ["joint", "max_abs_tau_motor_est", "p99_abs_tau_motor_est", "max_abs_tau_cmd_est", "p99_abs_tau_cmd_est"]
    if "max_motor_to_safe_ratio" in summary.columns:
        cols += ["max_motor_to_safe_ratio", "p99_motor_to_safe_ratio"]
    print("\nTop joints by max_abs_tau_motor_est:")
    print(summary.sort_values("max_abs_tau_motor_est", ascending=False)[cols].head(10).to_string(index=False))


if __name__ == "__main__":
    main()
