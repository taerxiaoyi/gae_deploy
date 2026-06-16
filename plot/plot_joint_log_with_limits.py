#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plot and analyze robot joint logs from sim2mujoco_joint_log.csv or sim2real_joint_log.csv.

Supported CSV columns:
  time,
  <joint>_q,
  <joint>_dq,
  optional <joint>_q_target,
  <joint>_tau_cmd_est,
  <joint>_tau_est,
  ...

YAML fields used when --limit-yaml is provided:
  env_joint_names
  lower_limit
  upper_limit
  velocity_limit
  torque_limit
  safe_ratio
  optional kps / kds, only used when --infer-q-target-if-missing is enabled

Per-joint figure:
  1. position: q in blue, optional q_target as dashed line, with lower/upper joint limits in red
  2. velocity: dq in blue, with +/- velocity_limit in red
  3. torque: tau_est in blue, tau_cmd_est as dashed line, with +/- torque_limit in red and +/- torque_limit*safe_ratio as safety lines

Style rule:
  - Actual robot/simulation feedback: q, dq, tau_est are blue solid lines.
  - Action/command values: q_target and tau_cmd_est are dashed lines.
  - Hard limits from YAML lower_limit / upper_limit / velocity_limit / torque_limit are red.
  - safe_ratio safety torque lines are kept as orange safety lines.

Example:
#1
python plot/plot_joint_log_with_limits.py \
      log/20260616_1111_k2_real/sim2real_joint_log.csv \
      --limit-yaml config/k2.yaml

#2    
python plot/plot_joint_log_with_limits.py \
    log/20260616_1111_k2_real/sim2real_joint_log.csv \
    --limit-yaml config/k2.yaml \
    --start 15 \
    --end 20 \
    --out-dir log/20260616_1111_k2_real/plots_10_40 \
    --dpi 400

python plot_joint_log_with_limits.py \
    log/20260615_1740_k2_mujoco/sim2mujoco_joint_log.csv \
    --limit-yaml config/k2.yaml \
    --start 10 \
    --end 20 \
    --out-dir log/20260616_1111_k2_real/plots_10_20 \
    --dpi 200 \
    --font-size 14
"""

import argparse
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.ticker import AutoMinorLocator

# Plot style convention:
#   actual feedback values: blue solid
#   action/command values: orange dashed
#   hard limits: red dashed
#   safe torque limits: orange dash-dot
ACTUAL_COLOR = "tab:blue"
COMMAND_COLOR = "C1"
LIMIT_COLOR = "red"
SAFE_COLOR = "orange"


def set_one_row_legend(ax, fontsize: Optional[int] = None):
    """Draw each subplot legend in one row with multiple columns."""
    handles, labels = ax.get_legend_handles_labels()
    if not handles:
        return

    kwargs = dict(
        handles=handles,
        labels=labels,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=len(handles),
        frameon=True,
        borderaxespad=0.2,
        columnspacing=1.0,
        handlelength=2.5,
    )
    if fontsize is not None:
        kwargs["fontsize"] = fontsize
    ax.legend(**kwargs)


def apply_axis_ticks_and_grid(ax):
    """Enable clear major/minor ticks and grids on one subplot."""
    ax.minorticks_on()

    # AutoMinorLocator gives several minor ticks between neighboring major ticks.
    # It is safe here because all three panels use ordinary linear axes.
    ax.xaxis.set_minor_locator(AutoMinorLocator())
    ax.yaxis.set_minor_locator(AutoMinorLocator())

    ax.tick_params(axis="both", which="major", length=7, width=1.1, direction="inout")
    ax.tick_params(axis="both", which="minor", length=3.5, width=0.8, direction="in")

    # 关键：sharex=True 时，上面子图默认隐藏 x 轴刻度数字。
    # 这里强制每个子图都显示 x 轴刻度数字。
    ax.tick_params(axis="x", which="both", labelbottom=True)

    ax.grid(True, which="major", linestyle="-", linewidth=0.65, alpha=0.38)
    ax.grid(True, which="minor", linestyle=":", linewidth=0.45, alpha=0.28)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Plot q/dq/q_target/torque from robot joint log CSV and draw YAML position/velocity/torque limits."
    )
    parser.add_argument("csv_path", help="Path to sim2real_joint_log.csv or sim2mujoco_joint_log.csv")
    parser.add_argument(
        "--out-dir",
        default=None,
        help="Output directory. Default: <csv_stem>_plots next to the CSV.",
    )
    parser.add_argument(
        "--limit-yaml",
        default=None,
        help="Robot YAML containing env_joint_names, lower_limit, upper_limit, velocity_limit, torque_limit, safe_ratio.",
    )
    parser.add_argument("--start", type=float, default=None, help="Optional start time in seconds.")
    parser.add_argument("--end", type=float, default=None, help="Optional end time in seconds.")
    parser.add_argument("--dpi", type=int, default=200, help="Saved figure DPI.")
    parser.add_argument(
        "--font-size",
        type=int,
        default=16,
        help="Base font size for labels and text. Default: 13.",
    )
    parser.add_argument(
        "--tick-font-size",
        type=int,
        default=None,
        help="Tick label font size. Default: same as --font-size.",
    )
    parser.add_argument(
        "--legend-font-size",
        type=int,
        default=None,
        help="Legend font size. Default: --font-size - 1.",
    )
    parser.add_argument(
        "--title-font-size",
        type=int,
        default=None,
        help="Figure title font size. Default: --font-size + 2.",
    )
    parser.add_argument(
        "--no-show-limit-lines",
        action="store_true",
        help="Do not draw lower/upper/velocity/torque limit lines.",
    )
    parser.add_argument(
        "--no-show-safe-lines",
        action="store_true",
        help="Do not draw torque safe lines from torque_limit * safe_ratio.",
    )
    parser.add_argument(
        "--infer-q-target-if-missing",
        action="store_true",
        help=(
            "If <joint>_q_target is missing, infer q_target from "
            "tau_cmd_est = kp*(q_target-q)+kd*(target_vel-dq). "
            "This is only an estimate, not a real logged action."
        ),
    )
    parser.add_argument(
        "--target-vel",
        type=float,
        default=0.0,
        help="Target velocity used only for q_target inference. Default: 0.0.",
    )
    parser.add_argument(
        "--only-joints",
        nargs="*",
        default=None,
        help="Optional list of joint names to plot. Default: all detected joints.",
    )
    return parser.parse_args()


def find_joint_names(columns: List[str]) -> List[str]:
    """Find joints that have q/dq/tau_cmd_est/tau_est. q_target is optional."""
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


def _to_float_list(value, name: str) -> Optional[List[float]]:
    if value is None:
        return None
    if not isinstance(value, list):
        print(f"[WARN] YAML field {name} is not a list. Ignore it.")
        return None
    try:
        return [float(x) for x in value]
    except Exception as exc:
        print(f"[WARN] YAML field {name} cannot be converted to float list: {exc}. Ignore it.")
        return None


def _map_by_joint(joint_names: List[str], values: Optional[List[float]], field_name: str) -> Dict[str, float]:
    if values is None:
        return {}
    if len(joint_names) != len(values):
        print(
            f"[WARN] YAML length mismatch for {field_name}: "
            f"env_joint_names={len(joint_names)}, {field_name}={len(values)}. Ignore {field_name}."
        )
        return {}
    return {name: float(v) for name, v in zip(joint_names, values)}


def load_limits_from_yaml(yaml_path: Optional[str]) -> Dict[str, Dict[str, float]]:
    """
    Returns dict of limit maps:
      lower, upper, velocity, torque, safe_torque, kp, kd
    """
    empty = {
        "lower": {},
        "upper": {},
        "velocity": {},
        "torque": {},
        "safe_torque": {},
        "kp": {},
        "kd": {},
    }

    if yaml_path is None:
        return empty

    try:
        import yaml
    except ImportError:
        print("[WARN] PyYAML is not installed. Skip YAML limits. Install with: pip install pyyaml")
        return empty

    yaml_path = Path(yaml_path)
    if not yaml_path.exists():
        print(f"[WARN] limit yaml not found: {yaml_path}")
        return empty

    with open(yaml_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}

    joint_names = cfg.get("env_joint_names", None)
    if not isinstance(joint_names, list):
        print("[WARN] YAML does not contain valid env_joint_names. Skip YAML limits.")
        return empty

    lower = _to_float_list(cfg.get("lower_limit"), "lower_limit")
    upper = _to_float_list(cfg.get("upper_limit"), "upper_limit")
    velocity = _to_float_list(cfg.get("velocity_limit"), "velocity_limit")
    torque = _to_float_list(cfg.get("torque_limit"), "torque_limit")
    safe_ratio = _to_float_list(cfg.get("safe_ratio"), "safe_ratio")
    kps = _to_float_list(cfg.get("kps"), "kps")
    kds = _to_float_list(cfg.get("kds"), "kds")

    limits = {
        "lower": _map_by_joint(joint_names, lower, "lower_limit"),
        "upper": _map_by_joint(joint_names, upper, "upper_limit"),
        "velocity": _map_by_joint(joint_names, velocity, "velocity_limit"),
        "torque": _map_by_joint(joint_names, torque, "torque_limit"),
        "kp": _map_by_joint(joint_names, kps, "kps"),
        "kd": _map_by_joint(joint_names, kds, "kds"),
        "safe_torque": {},
    }

    if torque is not None:
        if safe_ratio is None:
            safe_ratio = [1.0] * len(torque)
        if len(joint_names) == len(torque) == len(safe_ratio):
            limits["safe_torque"] = {
                name: float(t) * float(r)
                for name, t, r in zip(joint_names, torque, safe_ratio)
            }
        else:
            print(
                "[WARN] YAML length mismatch for safe torque: "
                f"env_joint_names={len(joint_names)}, torque_limit={len(torque)}, safe_ratio={len(safe_ratio)}. "
                "Skip safe torque lines."
            )

    return limits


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
    """Returns episode_count, total_duration_s, longest_duration_s."""
    if len(mask) == 0:
        return 0, 0.0, 0.0

    mask = np.asarray(mask, dtype=bool)
    starts = np.where(mask & np.r_[True, ~mask[:-1]])[0]
    ends = np.where(mask & np.r_[~mask[1:], True])[0]
    durations = (ends - starts + 1) * dt

    return (
        int(len(starts)),
        float(durations.sum()) if len(durations) else 0.0,
        float(durations.max()) if len(durations) else 0.0,
    )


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


def maybe_infer_q_target(
    df: pd.DataFrame,
    joint: str,
    limits: Dict[str, Dict[str, float]],
    target_vel: float,
) -> Optional[pd.Series]:
    kp = limits["kp"].get(joint)
    kd = limits["kd"].get(joint)
    if kp is None or kd is None or not np.isfinite(kp) or abs(kp) < 1e-9:
        return None

    q = pd.to_numeric(df[f"{joint}_q"], errors="coerce")
    dq = pd.to_numeric(df[f"{joint}_dq"], errors="coerce")
    tau_cmd = pd.to_numeric(df[f"{joint}_tau_cmd_est"], errors="coerce")

    # tau = kp * (q_target - q) + kd * (target_vel - dq)
    # q_target = q + (tau - kd * (target_vel - dq)) / kp
    return q + (tau_cmd - kd * (target_vel - dq)) / kp


def _limit_value(limits: Dict[str, Dict[str, float]], key: str, joint: str) -> float:
    value = limits.get(key, {}).get(joint, np.nan)
    try:
        return float(value)
    except Exception:
        return np.nan


def make_summary(
    df: pd.DataFrame,
    joints: List[str],
    limits: Dict[str, Dict[str, float]],
) -> pd.DataFrame:
    time = df["time"].to_numpy(dtype=float)
    dt = estimate_dt(time)
    duration_s = float(time[-1] - time[0]) if len(time) >= 2 else 0.0

    rows = []
    for joint in joints:
        q = pd.to_numeric(df[f"{joint}_q"], errors="coerce")
        dq = pd.to_numeric(df[f"{joint}_dq"], errors="coerce")
        tau_cmd = pd.to_numeric(df[f"{joint}_tau_cmd_est"], errors="coerce")
        tau_est = pd.to_numeric(df[f"{joint}_tau_est"], errors="coerce")

        lower = _limit_value(limits, "lower", joint)
        upper = _limit_value(limits, "upper", joint)
        vel_lim = _limit_value(limits, "velocity", joint)
        torque_lim = _limit_value(limits, "torque", joint)
        safe_torque_lim = _limit_value(limits, "safe_torque", joint)

        row = {
            "joint": joint,
            "samples": len(df),
            "duration_s": duration_s,
            "dt_median_s": dt,
            "has_q_target": f"{joint}_q_target" in df.columns,
            "lower_limit": lower,
            "upper_limit": upper,
            "velocity_limit": vel_lim,
            "torque_limit": torque_lim,
            "safe_torque_limit": safe_torque_lim,
            "min_q": float(np.nanmin(q.to_numpy(dtype=float))),
            "max_q": float(np.nanmax(q.to_numpy(dtype=float))),
            "max_abs_dq": percentile_abs(dq, 100),
            "p99_abs_dq": percentile_abs(dq, 99),
            "max_abs_tau_cmd_est": percentile_abs(tau_cmd, 100),
            "p99_abs_tau_cmd_est": percentile_abs(tau_cmd, 99),
            "rms_tau_cmd_est": rms(tau_cmd),
            "max_abs_tau_est": percentile_abs(tau_est, 100),
            "p99_abs_tau_est": percentile_abs(tau_est, 99),
            "rms_tau_est": rms(tau_est),
        }

        q_values = q.to_numpy(dtype=float)
        dq_values = dq.to_numpy(dtype=float)
        tau_cmd_values = tau_cmd.to_numpy(dtype=float)
        tau_est_values = tau_est.to_numpy(dtype=float)

        if np.isfinite(lower):
            ep, total, longest = count_exceed_episodes(q_values < lower, dt)
            row["q_lower_exceed_episodes"] = ep
            row["q_lower_exceed_total_s"] = total
            row["q_lower_exceed_longest_s"] = longest
            row["min_q_margin_to_lower"] = row["min_q"] - lower

        if np.isfinite(upper):
            ep, total, longest = count_exceed_episodes(q_values > upper, dt)
            row["q_upper_exceed_episodes"] = ep
            row["q_upper_exceed_total_s"] = total
            row["q_upper_exceed_longest_s"] = longest
            row["max_q_margin_to_upper"] = upper - row["max_q"]

        if np.isfinite(vel_lim) and vel_lim > 0:
            ep, total, longest = count_exceed_episodes(np.abs(dq_values) > vel_lim, dt)
            row["dq_limit_exceed_episodes"] = ep
            row["dq_limit_exceed_total_s"] = total
            row["dq_limit_exceed_longest_s"] = longest
            row["max_dq_to_limit_ratio"] = row["max_abs_dq"] / vel_lim

        if np.isfinite(safe_torque_lim) and safe_torque_lim > 0:
            ep, total, longest = count_exceed_episodes(np.abs(tau_cmd_values) > safe_torque_lim, dt)
            row["cmd_safe_exceed_episodes"] = ep
            row["cmd_safe_exceed_total_s"] = total
            row["cmd_safe_exceed_longest_s"] = longest
            row["max_cmd_to_safe_ratio"] = row["max_abs_tau_cmd_est"] / safe_torque_lim

            ep, total, longest = count_exceed_episodes(np.abs(tau_est_values) > safe_torque_lim, dt)
            row["est_safe_exceed_episodes"] = ep
            row["est_safe_exceed_total_s"] = total
            row["est_safe_exceed_longest_s"] = longest
            row["max_est_to_safe_ratio"] = row["max_abs_tau_est"] / safe_torque_lim

        if np.isfinite(torque_lim) and torque_lim > 0:
            ep, total, longest = count_exceed_episodes(np.abs(tau_cmd_values) > torque_lim, dt)
            row["cmd_torque_limit_exceed_episodes"] = ep
            row["cmd_torque_limit_exceed_total_s"] = total
            row["cmd_torque_limit_exceed_longest_s"] = longest
            row["max_cmd_to_torque_limit_ratio"] = row["max_abs_tau_cmd_est"] / torque_lim

            ep, total, longest = count_exceed_episodes(np.abs(tau_est_values) > torque_lim, dt)
            row["est_torque_limit_exceed_episodes"] = ep
            row["est_torque_limit_exceed_total_s"] = total
            row["est_torque_limit_exceed_longest_s"] = longest
            row["max_est_to_torque_limit_ratio"] = row["max_abs_tau_est"] / torque_lim

        rows.append(row)

    return pd.DataFrame(rows)


def plot_joint(
    df: pd.DataFrame,
    joint: str,
    out_dir: Path,
    limits: Dict[str, Dict[str, float]],
    dpi: int,
    show_limit_lines: bool,
    show_safe_lines: bool,
    infer_q_target_if_missing: bool,
    target_vel: float,
):
    time = df["time"]

    q = pd.to_numeric(df[f"{joint}_q"], errors="coerce")
    dq = pd.to_numeric(df[f"{joint}_dq"], errors="coerce")
    tau_cmd = pd.to_numeric(df[f"{joint}_tau_cmd_est"], errors="coerce")
    tau_est = pd.to_numeric(df[f"{joint}_tau_est"], errors="coerce")

    # A slightly larger figure keeps one-row legends readable.
    fig, axes = plt.subplots(3, 1, figsize=(16, 12.5), sharex=True)

    # Position panel:
    #   q is actual feedback -> blue solid
    #   q_target is commanded action position -> dashed
    axes[0].plot(time, q, color=ACTUAL_COLOR, linewidth=1.4, label="q_actual")

    q_target_col = f"{joint}_q_target"
    if q_target_col in df.columns:
        q_target = pd.to_numeric(df[q_target_col], errors="coerce")
        axes[0].plot(
            time,
            q_target,
            color=COMMAND_COLOR,
            linestyle="--",
            linewidth=1.2,
            label="q_target_action",
        )
    elif infer_q_target_if_missing:
        q_target_inferred = maybe_infer_q_target(df, joint, limits, target_vel)
        if q_target_inferred is not None:
            axes[0].plot(
                time,
                q_target_inferred,
                color=COMMAND_COLOR,
                linestyle="--",
                linewidth=1.2,
                label="q_target_inferred",
            )

    if show_limit_lines:
        lower = _limit_value(limits, "lower", joint)
        upper = _limit_value(limits, "upper", joint)
        if np.isfinite(lower):
            axes[0].axhline(
                lower,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="lower_limit",
            )
        if np.isfinite(upper):
            axes[0].axhline(
                upper,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="upper_limit",
            )

    axes[0].set_ylabel("Position (rad)")
    apply_axis_ticks_and_grid(axes[0])
    set_one_row_legend(axes[0])

    # Velocity panel:
    #   dq is actual feedback -> blue solid
    axes[1].plot(time, dq, color=ACTUAL_COLOR, linewidth=1.4, label="dq_actual")

    if show_limit_lines:
        vel_lim = _limit_value(limits, "velocity", joint)
        if np.isfinite(vel_lim):
            axes[1].axhline(
                vel_lim,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="+velocity_limit",
            )
            axes[1].axhline(
                -vel_lim,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="-velocity_limit",
            )

    axes[1].set_ylabel("Velocity (rad/s)")
    apply_axis_ticks_and_grid(axes[1])
    set_one_row_legend(axes[1])

    # Torque panel:
    #   tau_est is actual/applied torque -> blue solid
    #   tau_cmd_est is computed command torque -> dashed
    axes[2].plot(
        time,
        tau_est,
        color=ACTUAL_COLOR,
        linewidth=1.4,
        label="tau_est_actual",
    )
    axes[2].plot(
        time,
        tau_cmd,
        color=COMMAND_COLOR,
        linestyle="--",
        linewidth=1.2,
        label="tau_cmd_est_calc",
    )

    if show_safe_lines:
        safe = _limit_value(limits, "safe_torque", joint)
        if np.isfinite(safe):
            axes[2].axhline(
                safe,
                color=SAFE_COLOR,
                linestyle="-.",
                linewidth=1.2,
                label="+safe_torque",
            )
            axes[2].axhline(
                -safe,
                color=SAFE_COLOR,
                linestyle="-.",
                linewidth=1.2,
                label="-safe_torque",
            )

    if show_limit_lines:
        torque_lim = _limit_value(limits, "torque", joint)
        if np.isfinite(torque_lim):
            axes[2].axhline(
                torque_lim,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="+torque_limit",
            )
            axes[2].axhline(
                -torque_lim,
                color=LIMIT_COLOR,
                linestyle="--",
                linewidth=1.3,
                label="-torque_limit",
            )

    axes[2].set_ylabel("Torque (Nm)")
    axes[2].set_xlabel("Time (s)")
    apply_axis_ticks_and_grid(axes[2])
    set_one_row_legend(axes[2])

    fig.suptitle(joint, y=0.995)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.975], h_pad=1.5)

    safe_name = joint.replace("/", "_")
    fig.savefig(out_dir / f"{safe_name}.png", dpi=dpi)
    plt.close(fig)

def main():
    args = parse_args()

    tick_font_size = args.tick_font_size if args.tick_font_size is not None else args.font_size
    legend_font_size = args.legend_font_size if args.legend_font_size is not None else max(args.font_size - 1, 8)
    title_font_size = args.title_font_size if args.title_font_size is not None else args.font_size + 2

    plt.rcParams.update({
        "font.size": args.font_size,
        "axes.labelsize": args.font_size,
        "xtick.labelsize": tick_font_size,
        "ytick.labelsize": tick_font_size,
        "legend.fontsize": legend_font_size,
        "figure.titlesize": title_font_size,
        "axes.unicode_minus": False,
    })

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

    if args.only_joints is not None and len(args.only_joints) > 0:
        wanted = set(args.only_joints)
        missing = [j for j in args.only_joints if j not in joints]
        joints = [j for j in joints if j in wanted]
        if missing:
            print(f"[WARN] Requested joints not found in CSV and skipped: {missing}")
        if not joints:
            raise RuntimeError("No requested joints are available in the CSV.")

    limits = load_limits_from_yaml(args.limit_yaml)

    q_target_count = sum(1 for j in joints if f"{j}_q_target" in df.columns)
    if q_target_count == 0:
        print("[WARN] No <joint>_q_target columns found in this CSV.")
        if args.infer_q_target_if_missing:
            print("[INFO] Will infer q_target where kps/kds are available in YAML.")
        else:
            print("[INFO] Position plots will only show q. Use --infer-q-target-if-missing for estimated q_target.")
    elif q_target_count < len(joints):
        print(f"[WARN] Only {q_target_count}/{len(joints)} joints have q_target columns.")

    show_limit_lines = not args.no_show_limit_lines
    show_safe_lines = (not args.no_show_safe_lines) and bool(limits.get("safe_torque"))

    for joint in joints:
        plot_joint(
            df=df,
            joint=joint,
            out_dir=out_dir,
            limits=limits,
            dpi=args.dpi,
            show_limit_lines=show_limit_lines,
            show_safe_lines=show_safe_lines,
            infer_q_target_if_missing=args.infer_q_target_if_missing,
            target_vel=args.target_vel,
        )

    summary = make_summary(df, joints, limits)
    summary_path = out_dir / "joint_limit_summary.csv"
    summary.to_csv(summary_path, index=False)

    # Backward-compatible name for your old workflow.
    torque_summary_path = out_dir / "torque_safety_summary.csv"
    summary.to_csv(torque_summary_path, index=False)

    print(f"Input: {csv_path}")
    print(f"Samples: {len(df)}")
    print(f"Time range: {float(df['time'].iloc[0]):.6f} -> {float(df['time'].iloc[-1]):.6f} s")
    print(f"Joints: {len(joints)}")
    print(f"Joints with q_target: {q_target_count}/{len(joints)}")
    print(f"Saved plots to: {out_dir}")
    print(f"Saved summary to: {summary_path}")
    print(f"Saved torque-compatible summary to: {torque_summary_path}")

    # Print quick diagnostics.
    display_cols = [
        "joint",
        "max_abs_dq",
        "velocity_limit",
        "max_dq_to_limit_ratio",
        "max_abs_tau_est",
        "torque_limit",
        "max_est_to_torque_limit_ratio",
    ]
    display_cols = [c for c in display_cols if c in summary.columns]

    if display_cols:
        print("\nTop joints by max_abs_tau_est:")
        print(
            summary.sort_values("max_abs_tau_est", ascending=False)[display_cols]
            .head(10)
            .to_string(index=False)
        )

    if "cmd_torque_limit_exceed_total_s" in summary.columns:
        exceeded = summary[
            (summary.get("cmd_torque_limit_exceed_total_s", 0) > 0)
            | (summary.get("est_torque_limit_exceed_total_s", 0) > 0)
        ]
        if len(exceeded) > 0:
            print("\n[WARN] Joints exceeding hard torque_limit:")
            cols = [
                "joint",
                "cmd_torque_limit_exceed_total_s",
                "est_torque_limit_exceed_total_s",
                "max_cmd_to_torque_limit_ratio",
                "max_est_to_torque_limit_ratio",
            ]
            cols = [c for c in cols if c in exceeded.columns]
            print(exceeded[cols].to_string(index=False))


if __name__ == "__main__":
    main()