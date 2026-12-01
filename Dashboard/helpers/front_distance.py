"""How far away the thing in front is. With the arm raised the ultrasonic sensor says it. With the arm reached down the
ultrasonic sees the arm itself (a constant 2-3 cm), so the sensor in the gripper says it instead: it sits 8 cm farther forward.
No screen or Bluetooth code, so tests drive it by hand."""
from typing import NamedTuple, Optional

GRIPPER_AHEAD_CM = 8.0       # the gripper sensor is this far ahead of the ultrasonic with the arm reached down (measured)
ARM_REACHED_SHOULDER = 140   # a shoulder angle from here on = the arm is reached down, in front of the ultrasonic


class Front(NamedTuple):
    cm: Optional[float]      # distance from the ultrasonic sensor's place; None = nothing ahead (or no reading at all)
    source: str              # "ultrasonic" or "gripper"
    holding: bool = False    # the gripper sensor sees something in the jaws: not an obstacle


def front_distance(shoulder, ultrasonic_cm, tof_mm, tof_fresh, near_mm):
    """shoulder: its angle. ultrasonic_cm: None = no echo. tof_mm: None = nothing in range; tof_fresh: the gripper sensor is
    reporting. near_mm: a gripper reading this close or closer is something in the jaws."""
    if shoulder < ARM_REACHED_SHOULDER or not tof_fresh:
        return Front(ultrasonic_cm, "ultrasonic")
    if tof_mm is None:
        return Front(None, "gripper")
    if tof_mm <= near_mm:
        return Front(None, "gripper", holding=True)
    return Front(tof_mm / 10.0 + GRIPPER_AHEAD_CM, "gripper")
