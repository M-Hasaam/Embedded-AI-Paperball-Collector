"""Where things live under Dashboard/.

    dashboard.py      the program you run
    helpers/          the modules dashboard.py imports
    data/             everything the program writes: the car's address, the servo memory, the logs (not kept in git)
    calibration/      every calibration, as JSON: the camera distances, the grab spot, the floor level, the path settings, the car's
                      size, its speed, ... (kept in git; see its README)
    moves/            the recorded moves (JSON), made in the Moves window
    tests/            the automatic tests

The simulation (`dashboard.py --sim`) keeps its files in data/sim/, so that nothing it does touches the real car's settings: also
the calibration files it writes. That is decided here, when the program starts, because other modules fix their file names as they
are imported.
"""
import sys
from pathlib import Path

DASHBOARD_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = DASHBOARD_DIR.parent
SIMULATION = "--sim" in sys.argv
DATA_DIR = DASHBOARD_DIR / "data" / "sim" if SIMULATION else DASHBOARD_DIR / "data"
MOVES_DIR = DASHBOARD_DIR / "moves"
CALIBRATION_DIR = DASHBOARD_DIR / "calibration"
MODEL_PATH = REPO_DIR / "Training" / "paper_ball_detector" / "roboflow-paperball-v2.2.onnx"


_sim_arena = None


def _simulated_arena():
    """The arena folder of a simulation started from the real dashboard's Path map: a temporary copy, made once, of that arena
    (LITTERVISION_ARENA names it). What the run changes (goal, drop point, markers, search points) goes with the copy when the
    simulation closes: the arena it was made from stays as it was. A simulation started the usual way keeps data/sim/arena."""
    global _sim_arena
    if _sim_arena is None:
        import atexit
        import os
        import shutil
        import tempfile
        source = Path(os.environ.get("LITTERVISION_ARENA") or DATA_DIR / "arena")
        folder = Path(tempfile.mkdtemp(prefix="littervision-arena-"))
        if source.is_dir():
            shutil.copytree(source, folder, dirs_exist_ok=True)
        atexit.register(shutil.rmtree, folder, True)
        _sim_arena = folder
    return _sim_arena


def data_file(name):
    """A path inside data/, making the folder first if it is not there yet."""
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    if SIMULATION and name == "arena":
        import os
        if os.environ.get("LITTERVISION_ARENA"):        # started from the Path map's "Run simulation in this arena"
            return _simulated_arena()
    return DATA_DIR / name


def calibration_file(name):
    """A calibration file the program writes: in calibration/, or in the simulation's own data/sim/ so that it never changes the
    real car's."""
    if SIMULATION:
        return data_file(name)
    CALIBRATION_DIR.mkdir(parents=True, exist_ok=True)
    return CALIBRATION_DIR / name


def constants_file(name):
    """A calibrated number the program only reads: always in calibration/, also in the simulation."""
    return CALIBRATION_DIR / name
