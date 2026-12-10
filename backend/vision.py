"""Find yellow 25 mm cubes and the bin tag in a camera frame. Nothing here moves the robot.

Run on a saved frame: venv/bin/python vision.py frame.jpg overlay.jpg
"""
import sys

import cv2
import numpy as np

TAG_MM = 64  # AprilTag 36h11 id 0 on the bin floor, see models/cube-bin.py
CUBE_MM = 25
YELLOW = (np.array([20, 25, 130]), np.array([40, 255, 255]))  # HSV
_tags = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))


def find_tag(img):
  """Corners of the bin tag (4x2 px) or None."""
  corners, ids, _ = _tags.detectMarkers(img)
  for c, i in zip(corners, ids.ravel() if ids is not None else []):
    if i == 0:
      return c[0]


def px_per_mm(tag):
  return float(np.linalg.norm(tag - np.roll(tag, 1, axis=0), axis=1).mean()) / TAG_MM


def find_cubes(img, cube_px):
  """[{center, size, angle, box}] in pixels; cube_px is the expected side of a cube in this view."""
  # overexposed cube tops are almost white (S 35-100), so the S floor is low and shape does the rest
  mask = cv2.inRange(cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV), *YELLOW)
  mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))  # bridges the printed arrow
  found = []
  for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
    hull = cv2.convexHull(c)
    area = cv2.contourArea(hull)
    (center, (w, h), angle) = cv2.minAreaRect(hull)
    # a tilted view adds a visible side face, so one cube may look up to 1.7 sides long
    if not 0.6 * cube_px**2 < area < 2.2 * cube_px**2 or max(w, h) > 1.7 * cube_px or min(w, h) < 0.65 * cube_px:
      continue
    if cv2.contourArea(c) < 0.8 * area or area < 0.75 * w * h:
      continue
    found.append({"center": center, "size": (w, h), "angle": angle % 90, "box": cv2.boxPoints((center, (w, h), angle))})
  return found


def analyse(img):
  tag = find_tag(img)
  if tag is None:
    return None, []
  return tag, find_cubes(img, CUBE_MM * px_per_mm(tag))


def overlay(img, tag, cubes):
  out = img.copy()
  if tag is not None:
    cv2.polylines(out, [tag.astype(int)], True, (255, 0, 255), 4)
  for n, c in enumerate(cubes, 1):
    cv2.polylines(out, [c["box"].astype(int)], True, (0, 255, 0), 3)
    x, y = map(int, c["center"])
    cv2.circle(out, (x, y), 4, (0, 0, 255), -1)
    cv2.putText(out, f"{n} {c['angle']:.0f}", (x + 32, y - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
  return out


if __name__ == "__main__":
  frame = cv2.imread(sys.argv[1])
  t, cs = analyse(frame)
  print("tag", None if t is None else t.tolist(), "cubes", len(cs))
  for c in cs:
    print([round(v) for v in c["center"]], [round(v) for v in c["size"]], round(c["angle"]))
  cv2.imwrite(sys.argv[2], overlay(frame, t, cs))
