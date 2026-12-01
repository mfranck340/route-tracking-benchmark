#!/usr/bin/env python3
"""Render README figures from the released logs; no simulator screenshots are fabricated."""
from pathlib import Path
import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/ddmpc-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "assets"
SERIES = [
    ("LQR", "LQR", "#37c4a0"),
    ("MPC_STANDARD", "NMPC", "#ecad54"),
    ("MPC_ADAPTIVE", "Adaptive NMPC", "#60a5fa"),
    ("DeePC", "DeePC", "#d491e8"),
]
BG, FG, MUTED, GRID = "#101b2c", "#edf2f7", "#a8b7cb", "#304158"


def load_runs():
    runs = {}
    for key, _, _ in SERIES:
        path = ROOT / "dataset" / "exp_velocity" / f"log_route16_{key}_3.5_10.0.csv"
        runs[key] = pd.read_csv(path)
    return runs


def style_axes(ax):
    ax.set_facecolor(BG)
    ax.tick_params(colors=MUTED, labelsize=9, length=0, pad=8)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.grid(color=GRID, alpha=0.55, linewidth=0.6)
    ax.set_axisbelow(True)


def overview(runs):
    fig = plt.figure(figsize=(14, 8), facecolor=BG)
    grid = fig.add_gridspec(2, 2, width_ratios=(0.9, 1.65), left=0.07, right=0.96, bottom=0.13, top=0.76, hspace=0.4, wspace=0.28)
    route = fig.add_subplot(grid[:, 0])
    speed, error = fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, 1])
    for ax in (route, speed, error):
        style_axes(ax)
    fig.text(0.07, 0.94, "IEEE ITSC 2026  /  ACCEPTED PAPER", color=MUTED, fontsize=11, weight="bold")
    fig.text(0.07, 0.865, "From model-based to data-driven", color=FG, fontsize=30, weight="bold")
    fig.text(0.07, 0.812, "Four controllers. Recorded CARLA trajectories. One route-tracking benchmark.", color=MUTED, fontsize=13)
    reference = runs["LQR"]
    route.plot(reference.x_ref, reference.y_ref, color=MUTED, lw=4, alpha=0.4)
    for key, label, color in SERIES:
        df = runs[key]
        route.plot(df.x, df.y, color=color, lw=1.1, alpha=0.9)
        speed.plot(df.t_sim, df.v_ref, color=MUTED, lw=0.7, alpha=0.3, ls="--")
        speed.plot(df.t_sim, df.v_3d, color=color, lw=1.15, label=label)
        error.plot(df.t_sim, df.cte, color=color, lw=0.9, alpha=0.95)
    route.scatter([reference.x.iloc[0]], [reference.y.iloc[0]], s=40, color=FG, zorder=5)
    route.set_aspect("equal", adjustable="datalim")
    route.invert_yaxis()
    route.set(xlabel="CARLA x [m]", ylabel="CARLA y [m]")
    route.set_title("TOWN03 / ROUTE 16", loc="left", color=FG, fontsize=11, pad=14, weight="bold")
    speed.set(ylabel="Speed [m/s]", xlim=(0, 270), ylim=(-0.5, 12))
    speed.set_title("VELOCITY RESPONSE", loc="left", color=FG, fontsize=11, pad=12, weight="bold")
    error.set(xlabel="Simulation time [s]", ylabel="Cross-track error [m]", xlim=(0, 270))
    error.set_title("LATERAL TRACKING", loc="left", color=FG, fontsize=11, pad=12, weight="bold")
    handles = [Line2D([0], [0], color=c, lw=3, label=l) for _, l, c in SERIES]
    handles += [Line2D([0], [0], color=MUTED, lw=1, ls="--", label="Speed references")]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.52, 0.045), ncol=5, frameon=False, labelcolor=FG, fontsize=10, handlelength=2)
    fig.text(0.07, 0.025, "Released logs · 3.5–10 m/s profile · Individual recorded runs; no resimulation or synthetic measurements", fontsize=9, color=MUTED)
    fig.savefig(OUT / "benchmark-overview.png", dpi=140, facecolor=BG, metadata={"Software": "Matplotlib", "Description": "Plot of released CARLA route-16 simulation logs"})
    plt.close(fig)


def replay(runs):
    fig, axes = plt.subplots(1, 4, figsize=(12, 5.2), facecolor=BG)
    fig.subplots_adjust(left=0.035, right=0.98, bottom=0.14, top=0.77, wspace=0.12)
    fig.text(0.04, 0.93, "ROUTE TRACKING IN CARLA", color=FG, fontsize=20, weight="bold")
    fig.text(0.04, 0.865, "Town03 · Route 16 · 3.5–10 m/s · Replay of the released logs", color=MUTED, fontsize=11)
    clock = fig.text(0.96, 0.93, "", ha="right", color=FG, fontsize=14)
    artists = []
    xs = np.concatenate([d.x.values for d in runs.values()])
    ys = np.concatenate([d.y.values for d in runs.values()])
    for ax, (key, label, color) in zip(axes, SERIES):
        style_axes(ax)
        df = runs[key]
        ax.plot(df.x_ref, df.y_ref, color=MUTED, lw=2.2, alpha=0.28)
        ax.set_xlim(xs.min() - 15, xs.max() + 15)
        ax.set_ylim(ys.max() + 15, ys.min() - 15)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(label, color=color, fontsize=12, weight="bold", pad=15)
        trail, = ax.plot([], [], color=color, lw=1.8)
        dot, = ax.plot([], [], marker="o", color=color, markersize=6, markeredgecolor=BG, markeredgewidth=1)
        info = ax.text(0.02, -0.07, "", transform=ax.transAxes, color=MUTED, fontsize=10)
        artists.append((df, trail, dot, info))
    fig.text(0.04, 0.055, "Synchronized by simulation time · Time-compressed playback · Positions in CARLA map coordinates", color=MUTED, fontsize=9)
    end = max(d.t_sim.iloc[-1] for d in runs.values())
    times = np.r_[np.linspace(0, end, 150), np.full(10, end)]

    def update(t):
        clock.set_text(f"t = {t:05.1f} s")
        changed = [clock]
        for df, trail, dot, info in artists:
            i = min(max(int(np.searchsorted(df.t_sim.values, t, side="right")) - 1, 0), len(df) - 1)
            stride = max(1, i // 600)
            trail.set_data(df.x.iloc[:i + 1:stride], df.y.iloc[:i + 1:stride])
            dot.set_data([df.x.iloc[i]], [df.y.iloc[i]])
            info.set_text("Recorded run ended" if t >= df.t_sim.iloc[-1] else f"v = {df.v_3d.iloc[i]:.1f} m/s")
            changed.extend((trail, dot, info))
        return changed

    animation = FuncAnimation(fig, update, frames=times, blit=False)
    animation.save(OUT / "route-tracking.gif", writer=PillowWriter(fps=12), dpi=90)
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    logs = load_runs()
    overview(logs)
    replay(logs)
    print("Rendered assets/benchmark-overview.png and assets/route-tracking.gif from the released logs")
