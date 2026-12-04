"""The ArUco markers for the sides of the goal box (and two spares), all on one A4 page, to be printed at 100% (no "fit to page").
IDs 10-15 (the arena's corner markers use 0-3). usage: make_pdf.py [out.pdf]"""
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DPI = 300
MARKER_CM, FACE_CM = 8.0, 9.6
IDS = {10: "side A (to the start)", 11: "side B",
       12: "side C", 13: "side D",
       14: "spare", 15: "spare"}
DICTIONARY = cv2.aruco.DICT_4X4_50


def px(cm):
    return round(cm / 2.54 * DPI)


def pages():
    font = ImageFont.truetype("arial.ttf", px(0.3))
    sheet = Image.new("L", (px(21.0), px(29.7)), 255)
    draw = ImageDraw.Draw(sheet)
    gap = 0.15
    for place, marker_id in enumerate(IDS):
        left = px((21.0 - 2 * FACE_CM - gap) / 2 + (place % 2) * (FACE_CM + gap))
        top = px((29.7 - 3 * FACE_CM - 2 * gap) / 2 + (place // 2) * (FACE_CM + gap))
        draw.rectangle([left, top, left + px(FACE_CM), top + px(FACE_CM)], outline=170, width=3)           # cut here
        marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICTIONARY), marker_id, px(MARKER_CM))
        edge = (px(FACE_CM) - px(MARKER_CM)) // 2
        sheet.paste(Image.fromarray(marker), (left + edge, top + edge))
        draw.text((left + px(0.12), top + px(FACE_CM) - px(0.42)), str(marker_id), fill=90, font=font)   # tiny, in the corner
    return [sheet]


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "docs/aruco/goal_markers_A4.pdf"
    sheets = pages()
    sheets[0].save(out, "PDF", resolution=DPI, save_all=True, append_images=sheets[1:])
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARY))
    for number, sheet in enumerate(sheets, 1):
        _, ids, _ = detector.detectMarkers(np.array(sheet))
        print("page", number, "-> detected", None if ids is None else sorted(ids.ravel().tolist()))
    sheets[0].resize((620, 877)).save(sys.argv[2]) if len(sys.argv) > 2 else None
    print("saved", out)
