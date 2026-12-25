"""Read the simulation histories saved by the MATLAB studies."""

from pathlib import Path
from typing import Any

from scipy.io import loadmat

ROOT = Path(__file__).resolve().parent.parent
HISTORIES = ROOT / "results" / "histories"


def load_runs(file_name: str, variable: str = "results") -> dict[tuple[str, int], Any]:
    """Time histories of one study, keyed by (case name, speed in km/h).

    Each value has one array per logged signal: time [s], yaw_rate [rad/s],
    x_distance [m], beta [rad], add_yaw_moment [Nm] and so on.
    """
    mat = loadmat(HISTORIES / file_name, squeeze_me=True, struct_as_record=False)
    runs = {}
    for run in mat[variable]:
        # one older history calls the case "variant"
        case = getattr(run, "case", None) or run.variant
        runs[case.name, int(run.speed_kmh)] = run.data
    return runs
