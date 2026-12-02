"""Cuts the marked floor rectangle out of a photo.

    python Dashboard/arena_extract.py photo.jpg
    python Dashboard/arena_extract.py photo.jpg --method aruco
    python Dashboard/arena_extract.py --make-markers
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from helpers import arena

FINDERS = {"tape": arena.find_tape_corners, "aruco": arena.find_aruco_corners}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("photo", nargs="?")
    parser.add_argument("--method", choices=FINDERS, default="tape")
    parser.add_argument("--width-cm", type=float, default=180.0, help="the near and far edges")
    parser.add_argument("--length-cm", type=float, default=300.0, help="the left and right edges")
    parser.add_argument("--out", default=str(Path(__file__).parent / "data" / "arena"))
    parser.add_argument("--make-markers", action="store_true", help="write the 4 ArUco markers to print")
    args = parser.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    if args.make_markers:
        for marker_id, name in zip(arena.MARKER_IDS, ("far_left", "far_right", "near_right", "near_left")):
            cv2.imwrite(str(out / f"marker_{marker_id}_{name}.png"), arena.marker_image(marker_id))
        print(f"4 markers written to {out}")
        return 0
    if not args.photo:
        parser.error("give a photo, or --make-markers")

    # imread cannot open paths with non-English letters on Windows
    image = cv2.imdecode(np.fromfile(args.photo, np.uint8), cv2.IMREAD_COLOR) if Path(args.photo).is_file() else None
    if image is None:
        print(f"cannot read {args.photo}")
        return 1
    try:
        corners = FINDERS[args.method](image)
    except arena.ArenaNotFound as why:
        print(why)
        return 1
    found = arena.Arena(corners, args.width_cm, args.length_cm)

    outlined = image.copy()
    points = found.corners.round().astype(np.int32)
    cv2.polylines(outlined, [points], True, (0, 255, 0), 3)
    for name, point in zip(("FL", "FR", "NR", "NL"), points):
        cv2.circle(outlined, tuple(point), 7, (0, 0, 255), -1)
        cv2.putText(outlined, name, tuple(point + (8, -8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imwrite(str(out / "outlined.png"), outlined)
    cv2.imwrite(str(out / "top_view.png"), found.top_view(image))
    (out / "arena.json").write_text(json.dumps(
        {"method": args.method, "width_cm": args.width_cm, "length_cm": args.length_cm,
         "corners_px_far_left_far_right_near_right_near_left": found.corners.round(1).tolist()}, indent=2))
    print(f"corners (FL, FR, NR, NL): {found.corners.round().astype(int).tolist()}")
    print(f"wrote outlined.png, top_view.png, arena.json to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
