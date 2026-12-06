"""Cuts the marked floor rectangle out of a photo.

    python Dashboard/arena_extract.py photo.jpg
    python Dashboard/arena_extract.py with_obstacles.jpg --empty empty_floor.jpg
    python Dashboard/arena_extract.py with_obstacles.jpg --empty empty_floor.jpg --spacing 30
    python Dashboard/arena_extract.py photo.jpg --method aruco
    python Dashboard/arena_extract.py photo.jpg --method red          (red tape, any floor; also orange, yellow, green, blue, purple)
    python Dashboard/arena_extract.py photo.jpg --corners 330,448 652,447 874,1218 108,1208   (picked by hand, any order)
    python Dashboard/arena_extract.py --make-markers
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from helpers import arena, arena_graph, arena_obstacles

FINDERS = {"tape": arena.find_tape_corners, "any": arena.find_any_corners, "aruco": arena.find_aruco_corners,
           **{colour: (lambda image, colour=colour: arena.find_colour_corners(image, colour)) for colour in arena.COLOURS}}


def picked(texts):
    """Corners given as x,y words, ordered. arena.ArenaNotFound when they are not 4 places of a rectangle."""
    try:
        return arena.corners_from_points([[float(n) for n in text.split(",")] for text in texts])
    except ValueError:
        raise arena.ArenaNotFound("a corner is written x,y with numbers, like 330,448") from None


def read(path):
    # imread cannot open paths with non-English letters on Windows
    return cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR) if Path(path).is_file() else None


def mark_obstacles(found, empty_view, image, out, settings):
    """Writes the photo and the top view with a red rectangle on each obstacle, and obstacles.json."""
    view = found.top_view(image, arena_obstacles.PX_PER_CM)
    things = arena_obstacles.find_obstacles(empty_view, view)
    for number, thing in enumerate(things, 1):
        print(f"obstacle {number}: centre x {thing.centre_cm[0]:.0f} y {thing.centre_cm[1]:.0f} cm, "
              f"size {thing.size_cm[0]:.0f} x {thing.size_cm[1]:.0f} cm")
    photo, view = arena_obstacles.draw(found, view, things, image)
    cv2.imwrite(str(out / "obstacles_top_view.png"), view)
    cv2.imwrite(str(out / "obstacles_photo.png"), photo)
    (out / "obstacles.json").write_text(json.dumps(
        [{"centre_cm": np.round(t.centre_cm, 1).tolist(), "size_cm": np.round(t.size_cm, 1).tolist(),
          "corners_cm": np.round(t.corners_cm, 1).tolist()} for t in things], indent=2))
    print(f"{len(things)} obstacles; wrote obstacles_top_view.png, obstacles_photo.png, obstacles.json to {out}")

    corners = [t.corners_cm for t in things]
    graph = arena_graph.build_graph(found.width_cm, found.length_cm, corners, **settings)
    cv2.imwrite(str(out / "graph_top_view.png"), arena_graph.draw(view, graph, arena_obstacles.PX_PER_CM))
    (out / "graph.json").write_text(json.dumps(
        arena_graph.export(graph, found.width_cm, found.length_cm, settings, corners)))
    print(f"graph: {len(graph.nodes)} nodes ({sum(graph.turns)} to turn on), {len(graph.edges)} edges, "
          f"{len(graph.blocked)} places left out; "
          f"wrote graph_top_view.png, graph.json")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("photo", nargs="?")
    parser.add_argument("--empty", help="a photo of the same floor with nothing on it: marks the obstacles")
    parser.add_argument("--spacing", type=float, default=arena_graph.SPACING_CM, help="cm between graph nodes")
    parser.add_argument("--car-length", type=float, default=arena_graph.CAR_LENGTH_CM)
    parser.add_argument("--car-width", type=float, default=arena_graph.CAR_WIDTH_CM)
    parser.add_argument("--spare", type=float, default=arena_graph.SPARE_CM, help="cm kept free all round the car")
    parser.add_argument("--outside", type=float, default=arena_graph.OUTSIDE_CM,
                        help="cm of free floor round the tape that the car may stick out into (0: walls)")
    parser.add_argument("--directions", type=int, choices=sorted(arena_graph.STEPS), default=8,
                        help="neighbours each node is joined to: 4 leaves out the diagonals")
    parser.add_argument("--method", choices=FINDERS, default="tape",
                        help="tape: dark tape; red, orange, yellow, green, blue, purple: coloured tape on any floor; "
                             "any: a coloured tape, else dark; aruco: printed markers")
    parser.add_argument("--corners", nargs=4, metavar="X,Y", help="the 4 corners in the photo, picked by hand (any order)")
    parser.add_argument("--empty-corners", nargs=4, metavar="X,Y", help="the same for the empty floor photo")
    parser.add_argument("--width-cm", type=float, default=180.0, help="the near and far edges")
    parser.add_argument("--length-cm", type=float, default=300.0, help="the left and right edges")
    parser.add_argument("--out", default=str(Path(__file__).parent / "data" / "arena"))
    parser.add_argument("--make-markers", action="store_true", help="write the 4 ArUco markers to print")
    args = parser.parse_args(argv)
    settings = {"spacing": args.spacing, "car_length": args.car_length, "car_width": args.car_width,
                "spare": args.spare, "directions": args.directions, "outside": args.outside}
    if not (args.spacing >= arena_graph.LEAST_SPACING_CM and args.car_length > 0 and args.car_width > 0
            and args.spare >= 0 and args.outside >= 0):
        parser.error(f"--spacing must be at least {arena_graph.LEAST_SPACING_CM:.0f}, the car's sizes above 0, "
                     "--spare and --outside not negative")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    if args.make_markers:
        for marker_id, name in zip(arena.MARKER_IDS, ("far_left", "far_right", "near_right", "near_left")):
            cv2.imwrite(str(out / f"marker_{marker_id}_{name}.png"), arena.marker_image(marker_id))
        print(f"4 markers written to {out}")
        return 0
    if not args.photo:
        parser.error("give a photo, or --make-markers")

    image = read(args.photo)
    if image is None:
        print(f"cannot read {args.photo}")
        return 1
    try:
        corners = picked(args.corners) if args.corners else FINDERS[args.method](image)
    except arena.ArenaNotFound as why:
        print(why)
        return 1
    found = arena.Arena(corners, args.width_cm, args.length_cm)
    empty_view = None
    if args.empty:
        empty = read(args.empty)
        if empty is None:
            print(f"cannot read {args.empty}")
            return 1
        try:
            bare = arena.Arena(picked(args.empty_corners) if args.empty_corners else FINDERS[args.method](empty),
                               args.width_cm, args.length_cm)
        except arena.ArenaNotFound as why:
            print(f"empty floor photo: {why}")
            return 1
        empty_view = bare.top_view(empty, arena_obstacles.PX_PER_CM)

    outlined = image.copy()
    points = found.corners.round().astype(np.int32)
    cv2.polylines(outlined, [points], True, (0, 255, 0), 3)
    for name, point in zip(("FL", "FR", "NR", "NL"), points):
        cv2.circle(outlined, tuple(point), 7, (0, 0, 255), -1)
        cv2.putText(outlined, name, tuple(point + (8, -8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imwrite(str(out / "outlined.png"), outlined)
    cv2.imwrite(str(out / "top_view.png"), found.top_view(image))
    (out / "arena.json").write_text(json.dumps(
        {"method": "picked" if args.corners else args.method, "width_cm": args.width_cm, "length_cm": args.length_cm,
         "corners_px_far_left_far_right_near_right_near_left": found.corners.round(1).tolist()}, indent=2))
    print(f"corners (FL, FR, NR, NL): {found.corners.round().astype(int).tolist()}")
    print(f"wrote outlined.png, top_view.png, arena.json to {out}")
    if empty_view is not None:
        mark_obstacles(found, empty_view, image, out, settings)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
