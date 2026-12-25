"""Draw the result figures in results/ from the saved simulation histories.

Usage: python scripts/plot_results.py
"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from histories import ROOT, load_runs

WINDOW = (9.5, 14.5)  # time shown; the swerve starts at 10 s

STYLE = {
    "font.size": 11,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "lines.linewidth": 1.8,
    "figure.facecolor": "white",
    "savefig.facecolor": "white",
}
RED, ORANGE, VIOLET, TEAL = "#d1495b", "#e69f00", "#7b5fc9", "#00798c"


def figures(speed: int) -> dict[str, tuple[str, list]]:
    """The curves of every figure at one speed: name -> (title, [(label, run, style)])."""
    main = load_runs("controller_comparison.mat")
    np10 = load_runs("mpc_horizon_np10.mat")
    np60 = load_runs("mpc_horizon_np60.mat")
    mismatch = load_runs("mpc_model_mismatch.mat")
    cautious = load_runs("mpc_tuning.mat", "extremeResults")
    aggressive = load_runs("mpc_tuning.mat", "np30RetunedResults")
    mpc = main["MPC", speed]
    return {
        "controllers": (
            "Controller comparison",
            [
                ("No control", main["Off", speed], (RED, "-")),
                ("PD", main["PD", speed], (ORANGE, "-")),
                ("LQR", main["LQR", speed], (VIOLET, "-")),
                ("MPC", mpc, (TEAL, "-")),
            ],
        ),
        "mpc_tuning": (
            "MPC weight tuning",
            [
                ("Chosen", mpc, (TEAL, "-")),
                ("Stability first", cautious["MPC", speed], (ORANGE, "-")),
                ("Tracking first", aggressive["MPC", speed], (VIOLET, "--")),
            ],
        ),
        "mpc_horizon": (
            "MPC prediction horizon",
            [
                ("10 steps", np10["MPC", speed], (ORANGE, "-")),
                ("30 steps", mpc, (TEAL, "-")),
                ("60 steps", np60["MPC", speed], (VIOLET, "--")),
            ],
        ),
        "mpc_model_mismatch": (
            "MPC with a wrong prediction model",
            [
                ("Correct model", mismatch["MPC nominal", speed], (TEAL, "-")),
                ("Mass +20 %", mismatch["MPC mass +20%", speed], (ORANGE, "--")),
                ("Tyre stiffness -20 %", mismatch["MPC stiffness -20%", speed], (VIOLET, ":")),
            ],
        ),
    }


def plot(title: str, curves: list, path) -> None:
    """Yaw rate, yaw-rate error, sideslip and yaw moment against time."""
    fig, axes = plt.subplots(4, 1, figsize=(9, 9), sharex=True, layout="constrained")
    for label, run, (colour, line) in curves:
        shown = (run.time >= WINDOW[0]) & (run.time <= WINDOW[1])
        t = run.time[shown]
        signals = (
            run.yaw_rate,
            run.yaw_rate_ref - run.yaw_rate,
            np.degrees(run.beta),
            run.add_yaw_moment / 1000,
        )
        for axis, signal in zip(axes, signals, strict=True):
            axis.plot(t, signal[shown], color=colour, ls=line, label=label)
    run = curves[0][1]
    shown = (run.time >= WINDOW[0]) & (run.time <= WINDOW[1])
    axes[0].plot(run.time[shown], run.yaw_rate_ref[shown], "k--", lw=1.2, label="Reference")

    labels = ("Yaw rate [rad/s]", "Yaw-rate error [rad/s]", "Sideslip [deg]", "Yaw moment [kNm]")
    for axis, label in zip(axes, labels, strict=True):
        axis.set_ylabel(label)
        axis.axvline(10, color="0.6", lw=1, ls=":")
    if np.abs(np.degrees(curves[0][1].beta)).max() > 45:  # a spin would flatten the rest
        axes[2].set_ylim(-35, 45)
        axes[2].text(14.45, 42, "the spinning car leaves the axis", ha="right", va="top", color=RED)
    axes[-1].set_xlim(WINDOW)
    axes[-1].set_xlabel("Time [s]")
    fig.suptitle(title, fontsize=14)
    fig.legend(
        *axes[0].get_legend_handles_labels(), loc="outside lower center", ncol=5, frameon=False
    )
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main() -> None:
    plt.rcParams.update(STYLE)
    for speed in (60, 100):
        for name, (title, curves) in figures(speed).items():
            path = ROOT / "results" / f"{name}_{speed}kmh.png"
            plot(f"{title} at {speed} km/h", curves, path)
            print(f"wrote {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
