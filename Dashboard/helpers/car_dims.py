"""Where the car's parts are, in cm from the point it turns about (the middle of its body). The simulation draws the car with these,
and releasing into the goal area depends on them. All can be changed in the simulation's path map."""
import json
from dataclasses import asdict, dataclass, fields
from pathlib import Path

from helpers.paths import calibration_file

DIMS_FILE = calibration_file("car_dims.json")


@dataclass(frozen=True)
class CarDims:
    length: float = 34.0              # the body with the arm all closed
    width: float = 16.0
    ultrasonic: float = 14.0          # the distance sensor, ahead
    camera: float = 18.0              # the camera, ahead
    fov: float = 55.0                 # the camera's horizontal view, degrees
    camera_range: float = 150.0       # how far ahead the pretend camera makes out a ball
    gripper_sensor: float = 22.0      # the gripper's distance sensor with the arm reached down (8 cm past the ultrasonic, measured)
    claw: float = 21.0                # where the jaws pick up and drop with the arm reached down (an estimate)


def load_dims(path):
    """The saved dimensions; the defaults when there is no file or it cannot be understood."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        values = {f.name: float(data[f.name]) for f in fields(CarDims) if f.name in data}
    except (OSError, ValueError, TypeError, KeyError):
        return CarDims()
    if not all(0 < v < 1000 for v in values.values()):
        return CarDims()
    return CarDims(**values)


def save_dims(path, dims):
    Path(path).write_text(json.dumps(asdict(dims), indent=2) + "\n", encoding="utf-8")
