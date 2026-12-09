#!/usr/bin/env python3

import argparse
import csv
import os
import re
import sys
from datetime import datetime

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from matplotlib.ticker import MaxNLocator
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

RECORD_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "record_data")
CHANNELS = ("pred", "real", "target")

IEEE_FULL_WIDTH_IN = 7.16
INK = "#262626"
TEXT_MUTED = "#6B6B6B"
REF_COLOR = "#6B6B6B"
GRID_COLOR = "#E5E5E5"
ACCENT = "#D1495B"
PRIMARY_BLUE = "#0077BB"
BASELINE_COOLS = ("#3E5C7A", "#1F3448", "#8BA4BC", "#AEBFCF")
SCI_PALETTE = ("#0077BB", "#EE7733", "#009988", "#EE3377", "#33BBEE", "#CC3311")
REDUNDANT_DASHES = ("-", (0, (4, 1.5)), (0, (1.2, 1.2)), (0, (5, 1.4, 1.2, 1.4)))

CHANNEL_STYLES = {
    "pred": {"color": PRIMARY_BLUE, "linestyle": "-", "linewidth": 1.25, "zorder": 3},
    "real": {"color": ACCENT, "linestyle": (0, (1.2, 1.0)), "linewidth": 1.3, "zorder": 4},
    "target": {"color": "#222222", "linestyle": "-", "linewidth": 1.15, "zorder": 3},
}

MIN_POS_HALF_SPAN_M = 0.005
MIN_ORI_HALF_SPAN_DEG = 0.5


def apply_sci_style() -> None:
    mpl.rcdefaults()
    mpl.rcParams.update(
        {
            "font.size": 8.0,
            "font.family": "serif",
            "font.serif": [
                "Times New Roman",
                "STIX Two Text",
                "STIXGeneral",
                "Times",
                "DejaVu Serif",
            ],
            "mathtext.fontset": "stix",
            "axes.unicode_minus": True,
            "axes.labelsize": 8.0,
            "axes.titlesize": 8.0,
            "axes.titleweight": "normal",
            "axes.titlelocation": "left",
            "axes.titlepad": 4.0,
            "axes.labelpad": 2.5,
            "xtick.labelsize": 7.0,
            "ytick.labelsize": 7.0,
            "legend.fontsize": 7.0,
            "text.color": INK,
            "axes.labelcolor": INK,
            "axes.edgecolor": INK,
            "xtick.color": INK,
            "ytick.color": INK,
            "axes.linewidth": 0.6,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.axisbelow": True,
            "axes.grid": True,
            "axes.grid.axis": "y",
            "grid.color": GRID_COLOR,
            "grid.linewidth": 0.45,
            "grid.linestyle": "-",
            "axes.xmargin": 0.015,
            "axes.ymargin": 0.08,
            "axes.formatter.use_mathtext": True,
            "axes.formatter.limits": (-4, 4),
            "xtick.direction": "out",
            "ytick.direction": "out",
            "xtick.major.size": 2.8,
            "ytick.major.size": 2.8,
            "xtick.major.width": 0.6,
            "ytick.major.width": 0.6,
            "xtick.major.pad": 2.2,
            "ytick.major.pad": 2.2,
            "lines.linewidth": 1.15,
            "lines.solid_capstyle": "round",
            "lines.dash_capstyle": "round",
            "legend.frameon": False,
            "legend.handlelength": 1.8,
            "legend.handletextpad": 0.5,
            "legend.columnspacing": 1.2,
            "figure.dpi": 150,
            "savefig.dpi": 600,
            "savefig.facecolor": "white",
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "svg.fonttype": "none",
        }
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot bimanual coupling relative pose and its deviation over time"
    )
    parser.add_argument(
        "sessions",
        nargs="*",
        help="One session dir or multiple session dirs (overlay comparison)",
    )
    parser.add_argument(
        "--channel",
        choices=CHANNELS,
        default="pred",
        help="Channel to plot (default: pred)",
    )
    parser.add_argument(
        "--all-channels",
        action="store_true",
        help="In single-session mode, overlay both pred and real against reference",
    )
    parser.add_argument(
        "--ref-frames",
        type=int,
        default=1,
        help="Initial frames averaged when falling back to start-frame reference (default: 1)",
    )
    parser.add_argument(
        "--ss-window",
        type=float,
        default=1.0,
        help="Trailing steady-state window in seconds for summary stats (default: 1.0)",
    )
    parser.add_argument(
        "--out-dir",
        type=str,
        default=None,
        help="Output directory for PDF and 600-dpi PNG plots",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Save plots without opening interactive windows",
    )
    return parser.parse_args()


def load_pose_csv(path: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    timestamps = []
    positions = []
    quaternions = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            t = float(row["timestamp_sec"]) + float(row["timestamp_nanosec"]) * 1e-9
            timestamps.append(t)
            positions.append(
                [
                    float(row["position_x"]),
                    float(row["position_y"]),
                    float(row["position_z"]),
                ]
            )
            quaternions.append(
                [
                    float(row["orientation_x"]),
                    float(row["orientation_y"]),
                    float(row["orientation_z"]),
                    float(row["orientation_w"]),
                ]
            )
    t_arr = np.asarray(timestamps, dtype=float)
    p_arr = np.asarray(positions, dtype=float)
    q_arr = np.asarray(quaternions, dtype=float)
    q_arr /= np.linalg.norm(q_arr, axis=1, keepdims=True)
    order = np.argsort(t_arr, kind="stable")
    t_arr = t_arr[order]
    p_arr = p_arr[order]
    q_arr = q_arr[order]
    keep = np.concatenate(([True], np.diff(t_arr) > 0.0))
    return t_arr[keep], p_arr[keep], q_arr[keep]


def align_dual_arm(
    t_left: np.ndarray,
    p_left: np.ndarray,
    q_left: np.ndarray,
    t_right: np.ndarray,
    p_right: np.ndarray,
    q_right: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    t0 = max(t_left[0], t_right[0])
    t1 = min(t_left[-1], t_right[-1])
    if t1 <= t0:
        raise ValueError("Left and right trajectories have no overlapping time interval")
    mask = (t_left >= t0) & (t_left <= t1)
    t = t_left[mask]
    pl = p_left[mask]
    ql = q_left[mask]
    pr = np.column_stack([np.interp(t, t_right, p_right[:, axis]) for axis in range(3)])
    slerp = Slerp(t_right, Rotation.from_quat(q_right))
    qr = slerp(t).as_quat()
    return t, pl, ql, pr, qr


def compute_relative_trajectory(
    left_csv: str, right_csv: str
) -> tuple[np.ndarray, Rotation, Rotation, np.ndarray, np.ndarray, Rotation, np.ndarray]:
    tl, pl, ql = load_pose_csv(left_csv)
    tr, pr, qr = load_pose_csv(right_csv)
    t, pl, ql, pr, qr = align_dual_arm(tl, pl, ql, tr, pr, qr)
    rot_l = Rotation.from_quat(ql)
    rot_r = Rotation.from_quat(qr)
    rel_pos_m = rot_l.inv().apply(pr - pl)
    rel_dist_m = np.linalg.norm(pr - pl, axis=1)
    rel_rot = rot_l.inv() * rot_r
    rel_rpy_deg = np.degrees(np.unwrap(rel_rot.as_euler("xyz", degrees=False), axis=0))
    return t, rot_l, rot_r, rel_pos_m, rel_dist_m, rel_rot, rel_rpy_deg


def align_angle_branch(angles_deg: np.ndarray, ref_deg: np.ndarray) -> np.ndarray:
    shift = np.round((ref_deg[0] - angles_deg[0]) / 360.0) * 360.0
    return angles_deg + shift


def compute_coupling_series(
    left_csv: str,
    right_csv: str,
    ref_frames: int,
    ss_window: float,
    target_left_csv: str | None = None,
    target_right_csv: str | None = None,
) -> dict:
    t, rot_l, rot_r, rel_pos_m, rel_dist_m, rel_rot, rel_rpy_deg = (
        compute_relative_trajectory(left_csv, right_csv)
    )

    if (
        target_left_csv
        and target_right_csv
        and os.path.isfile(target_left_csv)
        and os.path.isfile(target_right_csv)
    ):
        t_ref, _, _, ref_pos_raw, ref_dist_raw, ref_rot_raw, ref_rpy_raw = (
            compute_relative_trajectory(target_left_csv, target_right_csv)
        )
        t_clamped = np.clip(t, t_ref[0], t_ref[-1])
        ref_pos_m = np.column_stack(
            [np.interp(t_clamped, t_ref, ref_pos_raw[:, axis]) for axis in range(3)]
        )
        ref_dist_m = np.interp(t_clamped, t_ref, ref_dist_raw)
        ref_rot = Slerp(t_ref, ref_rot_raw)(t_clamped)
        ref_rpy_deg = np.column_stack(
            [np.interp(t_clamped, t_ref, ref_rpy_raw[:, axis]) for axis in range(3)]
        )
        rel_rpy_deg = align_angle_branch(rel_rpy_deg, ref_rpy_deg)
        ref_label = "Target ref"
    else:
        n_ref = max(1, min(ref_frames, len(t)))
        p0 = np.mean(rel_pos_m[:n_ref], axis=0)
        d0 = float(np.mean(rel_dist_m[:n_ref]))
        r0 = rel_rot[:n_ref].mean() if n_ref > 1 else rel_rot[0]
        rpy0 = np.mean(rel_rpy_deg[:n_ref], axis=0)
        ref_pos_m = np.broadcast_to(p0, rel_pos_m.shape).copy()
        ref_dist_m = np.full_like(rel_dist_m, d0)
        ref_rot = Rotation.from_quat(np.broadcast_to(r0.as_quat(), (len(t), 4)))
        ref_rpy_deg = np.broadcast_to(rpy0, rel_rpy_deg.shape).copy()
        ref_label = "Locked ref"

    pos_err_local_mm = (rel_pos_m - ref_pos_m) * 1000.0
    pos_err_norm_mm = np.linalg.norm(pos_err_local_mm, axis=1)
    dist_drift_mm = (rel_dist_m - ref_dist_m) * 1000.0
    rpy_err_deg = rel_rpy_deg - ref_rpy_deg

    ori_err_rot = (rot_l * ref_rot).inv() * rot_r
    ori_err_norm_deg = np.degrees(np.linalg.norm(ori_err_rot.as_rotvec(), axis=1))

    elapsed = t - t[0]
    ss_mask = elapsed >= max(0.0, elapsed[-1] - ss_window)

    return {
        "t": elapsed,
        "ref_label": ref_label,
        "rel_pos_m": rel_pos_m,
        "rel_dist_m": rel_dist_m,
        "rel_rpy_deg": rel_rpy_deg,
        "ref_pos_m": ref_pos_m,
        "ref_dist_m": ref_dist_m,
        "ref_rpy_deg": ref_rpy_deg,
        "pos_err_local_mm": pos_err_local_mm,
        "pos_err_norm_mm": pos_err_norm_mm,
        "dist_drift_mm": dist_drift_mm,
        "rpy_err_deg": rpy_err_deg,
        "ori_err_norm_deg": ori_err_norm_deg,
        "stats": {
            "duration_s": float(elapsed[-1]),
            "samples": int(len(elapsed)),
            "p_rel_ref_m": ref_pos_m[0],
            "dist_ref_m": float(ref_dist_m[0]),
            "rpy_ref_deg": ref_rpy_deg[0],
            "dist_drift_max_mm": float(np.max(np.abs(dist_drift_mm))),
            "dist_drift_end_mm": float(dist_drift_mm[-1]),
            "pos_rmse_mm": float(np.sqrt(np.mean(pos_err_norm_mm**2))),
            "pos_axis_rmse_mm": np.sqrt(np.mean(pos_err_local_mm**2, axis=0)),
            "pos_max_mm": float(np.max(pos_err_norm_mm)),
            "pos_ss_mm": float(np.mean(pos_err_norm_mm[ss_mask])),
            "pos_end_mm": float(pos_err_norm_mm[-1]),
            "ori_rmse_deg": float(np.sqrt(np.mean(ori_err_norm_deg**2))),
            "rpy_axis_rmse_deg": np.sqrt(np.mean(rpy_err_deg**2, axis=0)),
            "ori_max_deg": float(np.max(ori_err_norm_deg)),
            "ori_ss_deg": float(np.mean(ori_err_norm_deg[ss_mask])),
            "ori_end_deg": float(ori_err_norm_deg[-1]),
        },
    }


def resolve_session_path(raw: str) -> str:
    if os.path.isdir(raw):
        return os.path.abspath(raw)
    candidate = os.path.join(RECORD_ROOT, raw)
    if os.path.isdir(candidate):
        return os.path.abspath(candidate)
    raise FileNotFoundError(f"Session directory not found: {raw}")


def select_sessions_interactive() -> list[str]:
    if not os.path.isdir(RECORD_ROOT):
        raise FileNotFoundError(f"record_data directory not found: {RECORD_ROOT}")
    sessions = sorted(
        (d for d in os.listdir(RECORD_ROOT) if os.path.isdir(os.path.join(RECORD_ROOT, d))),
        reverse=True,
    )
    if not sessions:
        raise FileNotFoundError(f"No session directories in {RECORD_ROOT}")

    print("\nAvailable sessions under record_data:")
    for idx, name in enumerate(sessions, start=1):
        print(f"  {idx}. {name}")
    while True:
        raw = input("Select 1 session or multiple comma-separated (e.g. 1,2): ").strip()
        tokens = [tok.strip() for tok in raw.split(",") if tok.strip()]
        if tokens and all(tok.isdigit() and 1 <= int(tok) <= len(sessions) for tok in tokens):
            return [os.path.join(RECORD_ROOT, sessions[int(tok) - 1]) for tok in tokens]
        print("Invalid selection, try again.")


def shorten_session_labels(session_dirs: list[str]) -> list[str]:
    names = [os.path.basename(d) for d in session_dirs]
    if len(names) < 2:
        return names
    stripped = [re.sub(r"^\d{8}_\d{6}_", "", n) for n in names]
    if all(stripped) and len(set(stripped)) == len(stripped):
        return [s.replace("_", " ") for s in stripped]
    return names


def build_emphasis_styles(count: int) -> list[dict]:
    baseline_dashes = ((0, (4.5, 1.4)), (0, (1.2, 1.2)), (0, (5, 1.4, 1.2, 1.4)), "-")
    if count <= 5:
        n_base = count - 1
        styles = []
        for idx in range(n_base):
            color = BASELINE_COOLS[min(idx, len(BASELINE_COOLS) - 1)]
            styles.append(
                {
                    "color": color,
                    "linestyle": baseline_dashes[idx % len(baseline_dashes)],
                    "linewidth": 1.05,
                    "zorder": 3 + idx,
                }
            )
        styles.append(
            {
                "color": ACCENT,
                "linestyle": "-",
                "linewidth": 1.3,
                "zorder": 3 + count,
            }
        )
        return styles
    return [
        {
            "color": SCI_PALETTE[idx % len(SCI_PALETTE)],
            "linestyle": REDUNDANT_DASHES[idx % len(REDUNDANT_DASHES)],
            "linewidth": 1.1,
            "zorder": 3 + idx,
        }
        for idx in range(count)
    ]


def apply_min_y_span(ax: plt.Axes, center: float, min_half_span: float) -> None:
    lo, hi = ax.get_ylim()
    half = max(min_half_span, abs(lo - center), abs(hi - center))
    ax.set_ylim(center - half, center + half)
    ax.ticklabel_format(axis="y", style="plain", useOffset=False)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=4))


def style_deviation_axis(ax: plt.Axes, zero_line: bool = True) -> None:
    if zero_line:
        ax.axhline(0.0, color=REF_COLOR, linestyle="--", linewidth=0.7, zorder=1)
    lo, hi = ax.get_ylim()
    span = hi - lo
    if span > 0.0:
        ax.set_ylim(lo, hi + 0.18 * span)
    ax.ticklabel_format(axis="y", style="plain", useOffset=False)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=4))


def add_rmse_annotation(
    ax: plt.Axes,
    values: list[tuple[str, float]],
    unit: str,
    decimals: int = 3,
) -> None:
    if len(values) == 1:
        text = f"RMSE: {values[0][1]:.{decimals}f} {unit}"
    else:
        parts = [f"{label} {val:.{decimals}f}" for label, val in values]
        text = f"RMSE ({unit}): " + " | ".join(parts)
    ax.text(
        0.985,
        0.96,
        text,
        transform=ax.transAxes,
        ha="right",
        va="top",
        fontsize=6.5,
        color=INK,
        bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.78, "pad": 1.2},
        zorder=6,
    )


def format_ref_caption(series: dict) -> str:
    p0 = series["ref_pos_m"][0]
    r0 = series["ref_rpy_deg"][0]
    d0 = float(series["ref_dist_m"][0])
    return (
        f"{series['ref_label']} $T_{{L\\to R}}$: "
        f"$p_0=({p0[0]:+.3f},\\,{p0[1]:+.3f},\\,{p0[2]:+.3f})$ m, "
        f"$d_0={d0:.3f}$ m, "
        f"$\\mathrm{{RPY}}_0=({r0[0]:+.2f},\\,{r0[1]:+.2f},\\,{r0[2]:+.2f})^\\circ$"
    )


def print_summary(series_entries: list[tuple[str, dict, dict]]) -> None:
    print("\n" + "=" * 104)
    print("Bimanual Coupling Summary")
    first = series_entries[0][1]
    s0 = first["stats"]
    p0 = s0["p_rel_ref_m"]
    r0 = s0["rpy_ref_deg"]
    print(
        f"{first['ref_label']} T_L->R: pos=({p0[0]:+.4f}, {p0[1]:+.4f}, {p0[2]:+.4f}) m, "
        f"dist={s0['dist_ref_m']:.4f} m, rpy=({r0[0]:+.2f}, {r0[1]:+.2f}, {r0[2]:+.2f}) deg"
    )
    print("=" * 104)
    for label, series, _style in series_entries:
        s = series["stats"]
        p = s["p_rel_ref_m"]
        r = s["rpy_ref_deg"]
        print(
            f"{label:28s} | dur={s['duration_s']:5.2f}s (n={s['samples']:4d}) | "
            f"ref=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f})m d0={s['dist_ref_m']:.4f}m "
            f"rpy=({r[0]:+.2f},{r[1]:+.2f},{r[2]:+.2f})deg"
        )
        p_axis = s["pos_axis_rmse_mm"]
        r_axis = s["rpy_axis_rmse_deg"]
        print(
            f"{'':28s} | RelPos RMSE={s['pos_rmse_mm']:6.3f}mm "
            f"(dX={p_axis[0]:.3f}, dY={p_axis[1]:.3f}, dZ={p_axis[2]:.3f}) "
            f"Max={s['pos_max_mm']:6.3f}mm SS={s['pos_ss_mm']:6.3f}mm End={s['pos_end_mm']:6.3f}mm"
        )
        print(
            f"{'':28s} | RelOri RMSE={s['ori_rmse_deg']:6.3f}deg "
            f"(dR={r_axis[0]:.3f}, dP={r_axis[1]:.3f}, dY={r_axis[2]:.3f}) "
            f"Max={s['ori_max_deg']:6.3f}deg SS={s['ori_ss_deg']:6.3f}deg End={s['ori_end_deg']:6.3f}deg"
        )
    if len(series_entries) >= 2:
        base_label, base_series, _ = series_entries[0]
        bs = base_series["stats"]
        bp = bs["pos_axis_rmse_mm"]
        br = bs["rpy_axis_rmse_deg"]
        print("-" * 104)
        for label, series, _ in series_entries[1:]:
            s = series["stats"]
            dp = s["pos_axis_rmse_mm"] - bp
            dr = s["rpy_axis_rmse_deg"] - br
            print(
                f"Delta RMSE ({label} - {base_label}): "
                f"Pos(mm) dX={dp[0]:+.3f} dY={dp[1]:+.3f} dZ={dp[2]:+.3f} Norm={s['pos_rmse_mm'] - bs['pos_rmse_mm']:+.3f} | "
                f"Ori(deg) dR={dr[0]:+.3f} dP={dr[1]:+.3f} dY={dr[2]:+.3f} Norm={s['ori_rmse_deg'] - bs['ori_rmse_deg']:+.3f}"
            )


def save_dual_format(fig: plt.Figure, stem: str) -> tuple[str, str]:
    pdf_path = f"{stem}.pdf"
    png_path = f"{stem}.png"
    fig.savefig(pdf_path, facecolor="white")
    fig.savefig(png_path, dpi=600, facecolor="white")
    return pdf_path, png_path


def attach_responsive_fonts(fig: plt.Figure) -> None:
    base_w, base_h = fig.get_size_inches()
    state = {"scale": 1.0}

    def on_resize(_event) -> None:
        w, h = fig.get_size_inches()
        scale = max(0.85, min(2.5, min(w / base_w, h / base_h)))
        if abs(scale - state["scale"]) < 0.02:
            return
        state["scale"] = scale
        label_pt = 8.0 * scale
        small_pt = 7.0 * scale
        note_pt = 6.5 * scale
        for ax in fig.axes:
            ax.title.set_fontsize(label_pt)
            ax.xaxis.label.set_fontsize(label_pt)
            ax.yaxis.label.set_fontsize(label_pt)
            ax.tick_params(axis="both", labelsize=small_pt)
            for txt in ax.texts:
                txt.set_fontsize(note_pt)
        for leg in fig.legends:
            for txt in leg.get_texts():
                txt.set_fontsize(small_pt)
        for txt in fig.texts:
            txt.set_fontsize(small_pt)
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect("resize_event", on_resize)


def add_top_legend_and_ref(
    fig: plt.Figure,
    anchor_ax: plt.Axes,
    ref_series: dict,
    mode_tag: str,
) -> None:
    handles, labels = anchor_ax.get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.992),
        ncol=min(4, len(labels)),
        frameon=False,
    )
    fig.text(
        0.5,
        0.946,
        f"{format_ref_caption(ref_series)}   |   {mode_tag}",
        ha="center",
        va="top",
        fontsize=7.0,
        color=TEXT_MUTED,
    )


def plot_position_figure(
    series_entries: list[tuple[str, dict, dict]],
    mode_tag: str,
    out_stem: str,
) -> tuple[plt.Figure, tuple[str, str]]:
    fig, axes = plt.subplots(
        4, 2, figsize=(IEEE_FULL_WIDTH_IN, 5.2), sharex=True
    )
    ref_series = series_entries[0][1]
    t_ref = ref_series["t"]
    p_ref = ref_series["ref_pos_m"]
    d_ref = ref_series["ref_dist_m"]
    ref_label = ref_series["ref_label"]
    axis_labels = ("x", "y", "z")

    for row, axis_name in enumerate(axis_labels):
        ax_val = axes[row, 0]
        ax_err = axes[row, 1]
        ax_val.plot(
            t_ref,
            p_ref[:, row],
            color=REF_COLOR,
            linestyle="--",
            linewidth=0.85,
            zorder=2,
            label=ref_label,
        )
        for label, series, style in series_entries:
            t = series["t"]
            ax_val.plot(t, series["rel_pos_m"][:, row], label=label, **style)
            ax_err.plot(t, series["pos_err_local_mm"][:, row], label=label, **style)
        apply_min_y_span(ax_val, float(np.mean(p_ref[:, row])), MIN_POS_HALF_SPAN_M)
        style_deviation_axis(ax_err, zero_line=True)
        add_rmse_annotation(
            ax_err,
            [(label, float(series["stats"]["pos_axis_rmse_mm"][row])) for label, series, _ in series_entries],
            "mm",
        )
        ax_val.set_ylabel(f"$p_{{{axis_name}}}$ (m)")
        ax_err.set_ylabel(f"$\\Delta {axis_name}$ (mm)")

    ax_dist_val = axes[3, 0]
    ax_norm_err = axes[3, 1]
    ax_dist_val.plot(
        t_ref,
        d_ref,
        color=REF_COLOR,
        linestyle="--",
        linewidth=0.85,
        zorder=2,
        label=ref_label,
    )
    for label, series, style in series_entries:
        t = series["t"]
        ax_dist_val.plot(t, series["rel_dist_m"], label=label, **style)
        ax_norm_err.plot(t, series["pos_err_norm_mm"], label=label, **style)
    apply_min_y_span(ax_dist_val, float(np.mean(d_ref)), MIN_POS_HALF_SPAN_M)
    ax_norm_err.set_ylim(bottom=0.0)
    style_deviation_axis(ax_norm_err, zero_line=False)
    add_rmse_annotation(
        ax_norm_err,
        [(label, float(series["stats"]["pos_rmse_mm"])) for label, series, _ in series_entries],
        "mm",
    )
    ax_dist_val.set_ylabel("$d$ (m)")
    ax_norm_err.set_ylabel(r"$\Vert e_{\mathrm{pos}}\Vert$ (mm)")
    ax_dist_val.set_xlabel("Time (s)")
    ax_norm_err.set_xlabel("Time (s)")

    axes[0, 0].set_title(r"$\mathbf{(a)}$ Relative position $p_{L\to R}$ vs. ref")
    axes[0, 1].set_title(r"$\mathbf{(b)}$ Position deviation (actual $-$ ref)")

    add_top_legend_and_ref(fig, axes[0, 0], ref_series, mode_tag)
    fig.subplots_adjust(left=0.105, right=0.985, bottom=0.075, top=0.885, wspace=0.25, hspace=0.16)
    paths = save_dual_format(fig, out_stem)
    return fig, paths


def plot_orientation_figure(
    series_entries: list[tuple[str, dict, dict]],
    mode_tag: str,
    out_stem: str,
) -> tuple[plt.Figure, tuple[str, str]]:
    fig = plt.figure(figsize=(IEEE_FULL_WIDTH_IN, 5.45))
    outer = GridSpec(
        2,
        1,
        figure=fig,
        height_ratios=[3.0, 1.15],
        left=0.105,
        right=0.985,
        bottom=0.07,
        top=0.885,
        hspace=0.34,
    )
    top_gs = outer[0].subgridspec(3, 2, wspace=0.25, hspace=0.16)
    axes_val = [fig.add_subplot(top_gs[0, 0])]
    axes_err = [fig.add_subplot(top_gs[0, 1])]
    for row in range(1, 3):
        axes_val.append(fig.add_subplot(top_gs[row, 0], sharex=axes_val[0]))
        axes_err.append(fig.add_subplot(top_gs[row, 1], sharex=axes_err[0]))
    ax_norm = fig.add_subplot(outer[1])

    ref_series = series_entries[0][1]
    t_ref = ref_series["t"]
    rpy_ref = ref_series["ref_rpy_deg"]
    ref_label = ref_series["ref_label"]
    angle_names = ("Roll", "Pitch", "Yaw")

    for row, angle_name in enumerate(angle_names):
        ax_val = axes_val[row]
        ax_err = axes_err[row]
        ax_val.plot(
            t_ref,
            rpy_ref[:, row],
            color=REF_COLOR,
            linestyle="--",
            linewidth=0.85,
            zorder=2,
            label=ref_label,
        )
        for label, series, style in series_entries:
            t = series["t"]
            ax_val.plot(t, series["rel_rpy_deg"][:, row], label=label, **style)
            ax_err.plot(t, series["rpy_err_deg"][:, row], label=label, **style)
        apply_min_y_span(ax_val, float(np.mean(rpy_ref[:, row])), MIN_ORI_HALF_SPAN_DEG)
        style_deviation_axis(ax_err, zero_line=True)
        add_rmse_annotation(
            ax_err,
            [(label, float(series["stats"]["rpy_axis_rmse_deg"][row])) for label, series, _ in series_entries],
            "deg",
        )
        ax_val.set_ylabel(f"{angle_name} (deg)")
        ax_err.set_ylabel(f"$\\Delta${angle_name} (deg)")
        if row < 2:
            ax_val.tick_params(labelbottom=False)
            ax_err.tick_params(labelbottom=False)

    axes_val[2].set_xlabel("Time (s)")
    axes_err[2].set_xlabel("Time (s)")

    for label, series, style in series_entries:
        ax_norm.plot(series["t"], series["ori_err_norm_deg"], label=label, **style)
    ax_norm.set_ylim(bottom=0.0)
    style_deviation_axis(ax_norm, zero_line=False)
    add_rmse_annotation(
        ax_norm,
        [(label, float(series["stats"]["ori_rmse_deg"])) for label, series, _ in series_entries],
        "deg",
    )
    ax_norm.set_title(r"$\mathbf{(c)}$ Total relative orientation error angle")
    ax_norm.set_xlabel("Time (s)")
    ax_norm.set_ylabel(r"$\Vert e_{\mathrm{ori}}\Vert$ (deg)")

    axes_val[0].set_title(r"$\mathbf{(a)}$ Relative orientation $\mathrm{RPY}_{L\to R}$ vs. ref")
    axes_err[0].set_title(r"$\mathbf{(b)}$ Orientation deviation (actual $-$ ref)")

    add_top_legend_and_ref(fig, axes_val[0], ref_series, mode_tag)
    paths = save_dual_format(fig, out_stem)
    return fig, paths


def load_channel_series(
    session_dir: str, channel: str, ref_frames: int, ss_window: float
) -> dict:
    left_csv = os.path.join(session_dir, f"{channel}_left.csv")
    right_csv = os.path.join(session_dir, f"{channel}_right.csv")
    if not (os.path.isfile(left_csv) and os.path.isfile(right_csv)):
        raise FileNotFoundError(
            f"Missing {channel}_left.csv or {channel}_right.csv in {session_dir}"
        )
    target_left = os.path.join(session_dir, "target_left.csv") if channel != "target" else None
    target_right = os.path.join(session_dir, "target_right.csv") if channel != "target" else None
    return compute_coupling_series(
        left_csv, right_csv, ref_frames, ss_window, target_left, target_right
    )


def load_single_session_entries(
    session_dir: str,
    channel: str,
    all_channels: bool,
    ref_frames: int,
    ss_window: float,
) -> list[tuple[str, dict, dict]]:
    selected = ("pred", "real") if all_channels else (channel,)
    entries = []
    for ch in selected:
        left_csv = os.path.join(session_dir, f"{ch}_left.csv")
        right_csv = os.path.join(session_dir, f"{ch}_right.csv")
        if os.path.isfile(left_csv) and os.path.isfile(right_csv):
            series = load_channel_series(session_dir, ch, ref_frames, ss_window)
            entries.append((ch, series, CHANNEL_STYLES[ch]))
    if not entries:
        raise FileNotFoundError(
            f"Missing paired left/right CSVs for {', '.join(selected)} in {session_dir}"
        )
    return entries


def load_multi_session_entries(
    session_dirs: list[str], channel: str, ref_frames: int, ss_window: float
) -> list[tuple[str, dict, dict]]:
    labels = shorten_session_labels(session_dirs)
    styles = build_emphasis_styles(len(session_dirs))
    entries = []
    for session_dir, label, style in zip(session_dirs, labels, styles):
        series = load_channel_series(session_dir, channel, ref_frames, ss_window)
        entries.append((label, series, style))
    return entries


def main() -> int:
    args = parse_args()
    if args.no_show:
        plt.switch_backend("Agg")
    apply_sci_style()

    if args.sessions:
        session_dirs = [resolve_session_path(raw) for raw in args.sessions]
    else:
        session_dirs = select_sessions_interactive()

    if len(session_dirs) == 1:
        session_dir = session_dirs[0]
        entries = load_single_session_entries(
            session_dir, args.channel, args.all_channels, args.ref_frames, args.ss_window
        )
        out_dir = os.path.abspath(args.out_dir) if args.out_dir else session_dir
        mode_tag = os.path.basename(session_dir)
    else:
        entries = load_multi_session_entries(
            session_dirs, args.channel, args.ref_frames, args.ss_window
        )
        if args.out_dir:
            out_dir = os.path.abspath(args.out_dir)
        else:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            out_dir = os.path.join(RECORD_ROOT, f"coupling_compare_{stamp}")
        mode_tag = f"channel: {args.channel}"

    os.makedirs(out_dir, exist_ok=True)
    print_summary(entries)

    fig_pos, pos_paths = plot_position_figure(
        entries, mode_tag, os.path.join(out_dir, "bimanual_coupling_position")
    )
    fig_ori, ori_paths = plot_orientation_figure(
        entries, mode_tag, os.path.join(out_dir, "bimanual_coupling_orientation")
    )
    print(
        "\nSaved plots (IEEE full-width, vector PDF + 600-dpi PNG):\n"
        f"  [7.16 x 5.20 in] {pos_paths[0]}\n"
        f"  [7.16 x 5.20 in] {pos_paths[1]}\n"
        f"  [7.16 x 5.45 in] {ori_paths[0]}\n"
        f"  [7.16 x 5.45 in] {ori_paths[1]}"
    )

    if args.no_show:
        plt.close(fig_pos)
        plt.close(fig_ori)
    else:
        attach_responsive_fonts(fig_pos)
        attach_responsive_fonts(fig_ori)
        plt.show()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nInterrupted by user")
        sys.exit(1)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
