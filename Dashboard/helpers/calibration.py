"""The calibrated numbers that live in JSON files in Dashboard/calibration/ (see its README). Each loader gives the old default for a
file that is missing, unreadable or odd, so a missing file changes nothing."""
import json
import math
from pathlib import Path

from helpers.paths import constants_file

SPEED_AT_100_CM_S = 30.0                  # the car's speed at 100% until the Test drive says otherwise
RAILS = (1.0, 0.951)                      # the servo supply display scale: arm, gripper (meter voltage / voltage shown)
APPROACH = {"size_cm_px": 3000.0, "turn_short_deg": 1.0, "camera_margin_cm": 5.0, "look_range_cm": 100.0}
# how fast the car moves and how long it waits: name -> (default, above, below)
MOTION = {"drive_speed_pct": (100, 19, 101), "turn_speed_pct": (90, 19, 101), "confirm_turn_speed_pct": (40, 19, 101),
          "turn_quiet_s": (0.15, 0.0, 5.0), "turn_settle_s": (0.2, 0.0, 5.0), "drive_settle_s": (0.25, 0.0, 5.0),
          "camera_settle_s": (0.25, 0.0, 5.0), "no_ball_s": (1.5, 0.3, 30.0), "goal_wait_s": (10.0, 0.0, 600.0),
          "goal_waits": (6, -1, 100)}
VIEW = (55.0, 18.0)                       # the camera's view angle (degrees) and how far ahead of the turning point it sits (cm)


def _read(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _number(data, name, default, low, high):
    """data[name] as a number when it is one between low and high (not including them), else the default."""
    try:
        value = float(data[name])
    except (KeyError, TypeError, ValueError):
        return default
    return value if math.isfinite(value) and low < value < high else default


def load_speed(path, default=SPEED_AT_100_CM_S):
    return _number(_read(path), "cm_per_s_100", default, 0.0, 1000.0)


def save_speed(path, cm_per_s, cm_per_s_50=None):
    """The speed at 100%, and at 50% when measured (else what the file had is kept)."""
    data = {**_read(path), "cm_per_s_100": round(float(cm_per_s), 2)}
    if cm_per_s_50 is not None:
        data["cm_per_s_50"] = round(float(cm_per_s_50), 2)
    Path(path).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def load_rails(path=None):
    data = _read(constants_file("servo_rails.json") if path is None else path)
    return tuple(_number(data, name, default, 0.5, 2.0) for name, default in zip(("arm", "gripper"), RAILS))


def load_approach(path=None):
    data = _read(constants_file("approach.json") if path is None else path)
    return {"size_cm_px": _number(data, "size_cm_px", APPROACH["size_cm_px"], 100.0, 100000.0),
            "turn_short_deg": _number(data, "turn_short_deg", APPROACH["turn_short_deg"], 0.0, 10.0),
            "camera_margin_cm": _number(data, "camera_margin_cm", APPROACH["camera_margin_cm"], 0.0, 50.0),
            "look_range_cm": _number(data, "look_range_cm", APPROACH["look_range_cm"], 30.0, 400.0)}


# how the floor is searched, set by "Edit search": name -> (default, lowest, highest). The two switches are True/False
SEARCH_NUMBERS = {"look_range_cm": (None, 30.0, 400.0), "skip_seen_cm": (70.0, 20.0, 200.0)}      # (None: approach.json's)
SEARCH_SWITCHES = {"standing_only": False, "never_skip": False}


def load_search(path):
    data = _read(path)
    values = {}
    for name, (default, low, high) in SEARCH_NUMBERS.items():
        default = load_approach()[name] if default is None else default
        value = _number(data, name, None, -math.inf, math.inf)
        values[name] = value if value is not None and low <= value <= high else default
    for name, default in SEARCH_SWITCHES.items():
        values[name] = data[name] if isinstance(data.get(name), bool) else default
    return values


def save_search(path, values):
    Path(path).write_text(json.dumps(values, indent=2) + "\n", encoding="utf-8")


def load_motion(path=None):
    data = _read(constants_file("motion.json") if path is None else path)
    values = {name: _number(data, name, float(default), low, high) for name, (default, low, high) in MOTION.items()}
    for name in values:
        if name.endswith("_pct") or name == "goal_waits":
            values[name] = int(values[name])
    return values


def save_motion(path, values):
    Path(path).write_text(json.dumps(values, indent=2) + "\n", encoding="utf-8")


def load_goal(*paths):
    """The goal area as (x, y, radius) from the first of these files that holds one: the one the program writes, then the one kept in
    git. {"on": false} says there is none. None when no file says anything (no goal)."""
    for path in paths:
        data = _read(path)
        if not data:
            continue
        if data.get("on") is False:
            return None
        x, y = _number(data, "x", None, -1e6, 1e6), _number(data, "y", None, -1e6, 1e6)
        radius = _number(data, "radius", None, 1.0, 1000.0)
        if None not in (x, y, radius):
            return (x, y, radius)
    return None


def save_goal(path, goal):
    """Keep the goal (x, y, radius), or None for no goal, as the one the program starts with."""
    data = {"on": False} if goal is None else {"on": True, "x": round(goal[0], 1), "y": round(goal[1], 1), "radius": round(goal[2], 1)}
    Path(path).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def load_view(path=None):
    """(view angle, camera ahead) from car_dims.json: the picture's angles and where the camera is."""
    data = _read(constants_file("car_dims.json") if path is None else path)
    return (_number(data, "fov", VIEW[0], 10.0, 170.0), _number(data, "camera", VIEW[1], 0.0, 200.0))
