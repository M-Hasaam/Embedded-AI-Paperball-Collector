"""Finds what stands on the arena floor, by comparing its top view with a top view of the same floor empty.
No screen or Bluetooth code.

The two photos need not be from exactly the same place: each is flattened by its own corners. A ceiling light's
reflection does move with the camera, so a change that is only glare coming or going is not counted.

A top view is only true at floor level: something tall is drawn stretched away from the camera, so its rectangle
reaches further than the floor it stands on."""
from dataclasses import dataclass

import cv2
import numpy as np

PX_PER_CM = 3.0
CHANGED = 35            # grey levels (or colour distance) that make a pixel different from the empty floor
GLARE_ABOVE = 18        # this much lighter than the usual floor is a reflection
EDGE_CM = 4.0           # the tape and what is just outside the rectangle are left out
LINE_CM = 1.8           # changes thinner than this are tile joints that did not line up
JOIN_CM = 5.0           # gaps up to this inside one thing are closed
LEAST_CM2 = 50.0        # smaller than this is not an obstacle


@dataclass
class Obstacle:
    centre_cm: tuple        # (x, y): x right from the near left corner, y away from the camera
    size_cm: tuple          # (longer side, shorter side)
    corners_cm: list        # the 4 corners of the rectangle, same coordinates
    corners_px: np.ndarray  # the same 4 corners in the top view


def change_mask(empty_view, view, px_per_cm=PX_PER_CM):
    """White where the top view differs from the empty floor."""
    def lab(picture):
        return cv2.cvtColor(cv2.GaussianBlur(picture, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    before, after = lab(empty_view), lab(view)
    floor = np.median(after[:, :, 0])
    after[:, :, 0] -= floor - np.median(before[:, :, 0])      # the camera's exposure may differ between the two
    light, was_light = after[:, :, 0], before[:, :, 0]
    colour = np.linalg.norm(after[:, :, 1:] - before[:, :, 1:], axis=2)
    different = (np.abs(light - was_light) > CHANGED) | (colour > CHANGED)
    plain = np.median(before[:, :, 0])
    glare_now = light > plain + GLARE_ABOVE
    # where a reflection was and floor is now, only the old picture is odd
    glare_gone = (was_light > plain + GLARE_ABOVE) & (np.abs(light - plain) <= CHANGED)
    mask = (different & ~glare_now & ~glare_gone).astype(np.uint8) * 255

    def kernel(cm):
        side = max(3, round(cm * px_per_cm) | 1)
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (side, side))

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel(LINE_CM))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel(JOIN_CM))
    edge = round(EDGE_CM * px_per_cm)
    mask[:edge], mask[-edge:], mask[:, :edge], mask[:, -edge:] = 0, 0, 0, 0
    return mask


def find_obstacles(empty_view, view, px_per_cm=PX_PER_CM):
    """The obstacles in a top view, biggest first, each as its smallest rectangle."""
    mask = change_mask(empty_view, view, px_per_cm)
    blobs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    length_cm = view.shape[0] / px_per_cm
    found = []
    for blob in sorted(blobs, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(blob) < LEAST_CM2 * px_per_cm ** 2:
            continue
        (cx, cy), (w, h), angle = cv2.minAreaRect(blob)
        corners = cv2.boxPoints(((cx, cy), (w, h), angle))
        found.append(Obstacle(
            centre_cm=(cx / px_per_cm, length_cm - cy / px_per_cm),
            size_cm=(max(w, h) / px_per_cm, min(w, h) / px_per_cm),
            corners_cm=[(x / px_per_cm, length_cm - y / px_per_cm) for x, y in corners.tolist()],
            corners_px=corners))
    return found


def draw(found, view, things, photo):
    """Copies of the photo and the top view with a numbered red rectangle on each obstacle. `found` is the photo's Arena."""
    view, photo = view.copy(), photo.copy()
    for number, thing in enumerate(things, 1):
        in_photo = np.array([found.to_picture(p) for p in thing.corners_cm]).round().astype(np.int32)
        for picture, corners in ((view, thing.corners_px.round().astype(np.int32)), (photo, in_photo)):
            cv2.polylines(picture, [corners], True, (0, 0, 255), 3)
            cv2.putText(picture, str(number), tuple((corners.min(axis=0) - (0, 6)).tolist()),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return photo, view
