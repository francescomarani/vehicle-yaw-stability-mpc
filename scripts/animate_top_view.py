"""Animate the swerve at 100 km/h seen from above: no control against MPC.

Usage: python scripts/animate_top_view.py [out.gif]     (default media/top_view.gif)
"""

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from histories import ROOT, load_runs
from matplotlib.collections import LineCollection
from matplotlib.patches import FancyBboxPatch, Polygon, Rectangle
from matplotlib.transforms import Affine2D
from PIL import Image

SPEED_KMH = 100
T_START, T_END = 10.2, 14.9  # the swerve starts at 10 s
FPS = 12
SLOW_MOTION = 0.5  # playback speed
VIEW_M = 56.0  # road length in view [m]
Y_RANGE = (-13.0, 15.0)  # road width in view [m]
LANE = 3.5  # [m]
LENGTH, WIDTH = 4.8, 1.9  # drawn car [m]
CASES = (("Off", "No control", "#d1495b"), ("MPC", "MPC", "#00a0b0"))


def heading(run) -> np.ndarray:
    """Heading angle [rad] from the yaw rate, checked against the saved path."""
    dt = np.diff(run.time, prepend=run.time[0])
    psi = np.cumsum(run.yaw_rate * dt)
    vx = run.long_velocity * np.cos(psi) - run.lat_velocity * np.sin(psi)
    vy = run.long_velocity * np.sin(psi) + run.lat_velocity * np.cos(psi)
    drift = np.hypot(np.cumsum(vx * dt) - run.x_distance, np.cumsum(vy * dt) - run.y_distance)
    if drift.max() > 1.0:
        raise ValueError(f"heading and saved position differ by {drift.max():.1f} m")
    return psi


def draw_car(axis, colour: str) -> list:
    """Car shape centred on the origin, pointing along +x. Returns its patches."""
    half_l, half_w = LENGTH / 2, WIDTH / 2
    wheels = [
        Rectangle((x - 0.42, y - 0.17), 0.84, 0.34, color="#111111", zorder=3)
        for x in (-1.45, 1.45)
        for y in (-half_w, half_w)
    ]
    body = FancyBboxPatch(
        (-half_l + 0.35, -half_w + 0.35),
        LENGTH - 0.7,
        WIDTH - 0.7,
        boxstyle="round,pad=0.35",
        fc=colour,
        ec="white",
        lw=1.2,
        zorder=4,
    )
    windscreen = Polygon(
        [(0.35, -0.72), (1.05, -0.58), (1.05, 0.58), (0.35, 0.72)], color="#1d2a3a", zorder=5
    )
    rear_window = Polygon(
        [(-1.55, -0.6), (-1.05, -0.68), (-1.05, 0.68), (-1.55, 0.6)], color="#1d2a3a", zorder=5
    )
    lights = [
        Rectangle((half_l - 0.22, y), 0.18, 0.36, color="#fff3b0", zorder=5) for y in (-0.68, 0.32)
    ]
    patches = [*wheels, body, windscreen, rear_window, *lights]
    for patch in patches:
        axis.add_patch(patch)
    return patches


def draw_road(axis) -> None:
    edges = (-3.5 * LANE, 3.5 * LANE)
    axis.set_facecolor("#5d7052")  # grass
    axis.axhspan(*edges, color="#3b3f46", zorder=0)
    for y in np.arange(edges[0] + LANE, edges[1] - 1, LANE):
        # one segment per dash, so the markings scroll with the camera
        dashes = [[(x, y), (x + 3.0, y)] for x in np.arange(200.0, 450.0, 8.0)]
        axis.add_collection(LineCollection(dashes, colors="#d9d9d9", linewidths=1.6, zorder=1))
    for y in edges:
        axis.axhline(y, color="white", lw=2.5, zorder=1)


def main(out) -> None:
    runs = load_runs("controller_comparison.mat")
    cases = [
        (runs[key, SPEED_KMH], heading(runs[key, SPEED_KMH]), name, colour)
        for key, name, colour in CASES
    ]

    width_px = 800
    panel_px = round(width_px * (Y_RANGE[1] - Y_RANGE[0]) / VIEW_M)
    header_px, gap_px = 46, 6
    height_px = header_px + 2 * panel_px + gap_px
    fig = plt.figure(figsize=(width_px / 100, height_px / 100), dpi=100, facecolor="#16191f")
    fig.text(
        0.015,
        1 - 23 / height_px,
        f"Sine-with-dwell swerve at {SPEED_KMH} km/h",
        color="white",
        fontsize=14,
        weight="bold",
        va="center",
    )
    clock = fig.text(
        0.985, 1 - 23 / height_px, "", color="#c9ced6", fontsize=12, ha="right", va="center"
    )

    panels = []
    for row, (run, psi, name, colour) in enumerate(cases):
        bottom = (1 - row) * (panel_px + gap_px) / height_px
        axis = fig.add_axes((0, bottom, 1, panel_px / height_px))
        axis.set_xticks([])
        axis.set_yticks([])
        axis.spines[:].set_visible(False)
        draw_road(axis)
        (trail,) = axis.plot([], [], color=colour, lw=3, alpha=0.85, zorder=2)
        box = {"facecolor": "#16191f", "edgecolor": "none", "pad": 5, "alpha": 0.85}
        axis.text(
            0.015,
            0.93,
            name,
            transform=axis.transAxes,
            color=colour,
            fontsize=17,
            weight="bold",
            va="top",
            bbox=box,
            zorder=6,
        )
        info = axis.text(
            0.985,
            0.93,
            "",
            transform=axis.transAxes,
            color="white",
            fontsize=12,
            va="top",
            ha="right",
            family="monospace",
            bbox=box,
            zorder=6,
        )
        panels.append((axis, trail, draw_car(axis, colour), info, run, psi))

    reference = cases[-1][0]  # the camera follows the MPC car
    steps = np.arange(T_START, T_END, SLOW_MOTION / FPS)
    frames = []
    for now in steps:
        i = np.searchsorted(reference.time, now)
        left = reference.x_distance[i] - 0.45 * VIEW_M
        for axis, trail, car, info, run, psi in panels:
            i = np.searchsorted(run.time, now)
            start = np.searchsorted(run.time, 9.0)
            x, y = run.x_distance[i], run.y_distance[i]
            trail.set_data(run.x_distance[start:i], run.y_distance[start:i])
            move = Affine2D().rotate(psi[i]).translate(x, y) + axis.transData
            for patch in car:
                patch.set_transform(move)
            speed = 3.6 * np.hypot(run.long_velocity[i], run.lat_velocity[i])
            # sideslip: angle between where the car points and where it moves
            slip = np.degrees(np.arctan2(run.lat_velocity[i], run.long_velocity[i]))
            info.set_text(f"{speed:3.0f} km/h   sideslip {abs(slip):3.0f}°")
            axis.set_xlim(left, left + VIEW_M)
            axis.set_ylim(Y_RANGE)
        clock.set_text(f"{now - 10:.1f} s after the swerve starts · half speed")
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))

    palette = frames[len(frames) // 2].quantize(colors=96, method=Image.Quantize.MEDIANCUT)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    durations = [round(1000 / FPS)] * len(frames)
    durations[-1] = 1800  # hold the end before looping
    frames[0].save(
        out, save_all=True, append_images=frames[1:], duration=durations, loop=0, optimize=True
    )
    print(f"wrote {out} ({len(frames)} frames)")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ROOT / "media" / "top_view.gif")
