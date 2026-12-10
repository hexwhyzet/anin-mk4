"""Cuts recorded episodes into one-cube pieces and marks the cube each one took, for training a policy told which to take.

  backend/venv/bin/python backend/segments.py datasets/demo

An episode collects several cubes, returning to the base pose (where it started) between them. A piece runs from leaving
the base to coming back. The cube taken is the yellow that the top camera saw on the table at the start of the piece and
no longer at its end, outside the box. A cube that only jumped (gone here, there now nearby) is not it. When that still
leaves a choice, the fingertips at the moment the gripper closed decide, mapped to the image by a homography fitted on
the sure pieces. A piece that took nothing (a slip: the gripper never closed, or nothing left the table) is kept in the list as "failed"
and gets no mask.

Writes into the dataset folder:
  segments.json      [{episode, piece, t0, t1 (s from the episode's first message), keep: [[from, to], ...] (standing
                     cut out), status, mask, pixel, ...}]
  masks/<episode>_<piece>.png   white = the cube taken, the size of the top camera's frames
  review/<episode>.jpg          per piece: before (cube outlined), after, mask; for checking by eye
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from mcap_ros2.reader import read_ros2_messages

import teleop

TOP = "/cam2/image/compressed"  # the camera looking down at the table
BASE_TOL = 0.5  # deg: at the base pose
STILL = 0.3  # s without telemetry: the arm stands (the firmware sends angles only while moving)
EDGE = 0.15  # s of standing kept where standing is cut out
SETTLE = 0.8  # s after a gripper command never cut: the arm waits there for the fingers, the policy must too
AREA = (250, 5000)  # px: a cube's yellow at 640x480
FAR = 150  # px: the far edge of the table, where a cube comes out smaller than AREA allows
JUMP = 160  # px: a cube gone here and one there within this jumped (a slip pushed one 118 px)
BOX = 5000  # px: yellow this big is the box with the cubes already in it
BRIGHT = 140  # grey level: a cube on the wrist camera's frame from Home
WRIST_AREA = (100, 1500)  # px: a cube on the wrist camera's frame from Home, 768x480


def yellow(img):
  m = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (15, 80, 80), (40, 255, 255))
  return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))  # the black arrows on the faces


def bright(img):
  """Pale cubes on the dark table, as the wrist camera sees them from Home (its white balance washes the yellow out)."""
  m = np.uint8(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) > BRIGHT) * 255
  return cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def blobs(m, min_area=AREA[0]):
  n, lab, stats, cent = cv2.connectedComponentsWithStats(m)
  return [(lab == i, stats[i, cv2.CC_STAT_AREA], cent[i]) for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]


def cube_at(img, x, y, near=40, mask=yellow, area=AREA):
  """The cube clicked at (x, y, 0..1) on a top camera frame: (outline [[x, y], ...], centre [x, y]), both 0..1, or None.
  The blob under the point, else the nearest within `near` px; the box and touching cubes are too big to be one.
  The wrist camera's frame from Home: mask=bright, area=WRIST_AREA."""
  h, w = img.shape[:2]
  p = (x * w, y * h)
  cubes = [b for b in blobs(mask(img), area[0]) if b[1] <= area[1]]
  inside = [b for b in cubes if 0 <= p[0] < w and 0 <= p[1] < h and b[0][int(p[1]), int(p[0])]]
  close = sorted((math.dist(b[2], p), i) for i, b in enumerate(cubes) if math.dist(b[2], p) < near)
  hit = inside[0] if inside else cubes[close[0][1]] if close else None
  if hit is None:
    return None
  cnt = max(cv2.findContours(hit[0].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
  return [[float(px / w), float(py / h)] for px, py in cnt[:, 0]], [float(hit[2][0] / w), float(hit[2][1] / h)]


def covered(img, outline):
  """How much of the outlined area (0..1 coordinates) is yellow: ~1 the cube is still there, ~0 it is gone."""
  h, w = img.shape[:2]
  area = cv2.fillPoly(np.zeros((h, w), np.uint8), [np.int32(np.round(np.array(outline) * [w, h]))], 255) > 0
  return float((yellow(img)[area] > 0).mean()) if area.any() else 0.0


def changes(before, after):
  """Cube-sized yellow gone and come between two frames, outside the box: (gone, come) lists of (mask, area, centre)."""
  yb, ya = yellow(before), yellow(after)
  box = np.zeros_like(yb)
  for mask, area, _ in blobs(yb) + blobs(ya):
    if area > BOX:
      box[mask] = 255
  box = cv2.dilate(box, np.ones((25, 25), np.uint8))
  grow = lambda m: cv2.dilate(m, np.ones((7, 7), np.uint8))
  tidy = lambda m: cv2.morphologyEx(m & ~box, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
  cube = lambda b: FAR <= b[1] <= AREA[1]
  return [b for b in blobs(tidy(yb & ~grow(ya)), FAR) if cube(b)], [b for b in blobs(tidy(ya & ~grow(yb)), FAR) if cube(b)], yb


def taken(gone, come):
  """The gone blobs that did not just jump: no cube came within JUMP of them."""
  return [g for g in gone if all(math.dist(g[2], c[2]) > JUMP for c in come)]


def read(path):
  """Joint angles, gripper commands (both s from the first message) and the top camera's frame times."""
  joints, grip, frames, t0 = [], [], [], None
  for m in read_ros2_messages(str(path), topics=["/joint_states", "/gripper", TOP]):
    t0 = t0 or m.log_time_ns
    t = (m.log_time_ns - t0) / 1e9
    if m.channel.topic == "/joint_states":
      joints.append((t, [math.degrees(p) for p in m.ros_msg.position]))
    elif m.channel.topic == "/gripper":
      grip.append((t, math.degrees(m.ros_msg.position[0])))
    else:
      frames.append(t)
  return joints, grip, frames, t0


def frames_at(path, spans):
  """The median top camera frame of each (from, to) span: noise and a passing hand averaged away."""
  want, near = [[] for _ in spans], [(math.inf, None)] * len(spans)  # near: the closest frame, for a span with none in it
  t0 = None
  for m in read_ros2_messages(str(path), topics=[TOP]):
    t0 = t0 or m.log_time_ns
    t = (m.log_time_ns - t0) / 1e9
    hit = [i for i, (a, b) in enumerate(spans) if a <= t <= b and len(want[i]) < 9]
    close = [i for i, (a, b) in enumerate(spans) if not want[i] and min(abs(t - a), abs(t - b)) < near[i][0]]
    if hit or close:
      img = cv2.imdecode(np.frombuffer(bytes(m.ros_msg.data), np.uint8), cv2.IMREAD_COLOR)
      for i in hit:
        want[i].append(img)
      for i in close:
        near[i] = (min(abs(t - spans[i][0]), abs(t - spans[i][1])), img)
  return [np.median(np.stack(w or [n[1]]), axis=0).astype(np.uint8) for w, n in zip(want, near)]


def stops(joints, end):
  """Where the arm stood at the base pose (the episode's first one): [(from, to)], the start and, if it ended there, the end."""
  base = np.array(joints[0][1])
  at = lambda q: np.abs(np.array(q) - base).max() < BASE_TOL
  out = []
  for (ta, qa), (tb, _) in zip(joints, joints[1:]):  # the first message is the pose at the start: standing until the next
    if tb - ta >= STILL and at(qa):
      out.append((ta, tb))
  if at(joints[-1][1]):
    out.append((joints[-1][0], end))
  return out


def fingertips(q):
  R, p = teleop.frames(q)[5]
  return p + R[:, 2] * teleop.TOOL


def keep(joints, grip, t0, t1):
  """The parts of [t0, t1] (leaving the base .. back) worth learning from: standing cut out but EDGE either side of it,
  and never the SETTLE after a gripper command. [[from, to], ...] in s."""
  guard = [(t - 0.1, t + SETTLE) for t, _ in grip if t0 - SETTLE <= t <= t1]
  cuts = []
  for (ta, _), (tb, _) in zip(joints, joints[1:]):
    if t0 <= ta and tb <= t1 and tb - ta > STILL:  # no telemetry: the arm stood
      parts = [(ta + EDGE, tb - EDGE)]
      for g0, g1 in guard:
        parts = [q for a, b in parts for q in ((a, min(b, g0)), (max(a, g1), b)) if q[1] - q[0] > 0]
      cuts += [(a, b) for a, b in parts if b - a >= 0.2]
  out, at = [], t0 - EDGE
  for a, b in sorted(cuts):
    out.append([round(at, 2), round(a, 2)])
    at = b
  out.append([round(at, 2), round(t1 + EDGE, 2)])
  return out


def grasp(joints, grip, t0, t1):
  """Fingertips (x, y on the table, mm) when the gripper closed for the longest hold in [t0, t1]; None if it never closed."""
  closes = [(t, next((u for u, a in grip if u > t and a > b), t1) - t) for (t, b), (_, a0) in zip(grip, [(0, 999)] + grip)
            if t0 <= t <= t1 and b < a0]
  if not closes:
    return None
  t = max(closes, key=lambda c: c[1])[0]
  q = min(joints, key=lambda j: abs(j[0] - t))[1]
  return fingertips(q)[:2]


def main(folder):
  folder = Path(folder)
  (folder / "masks").mkdir(exist_ok=True)
  (folder / "review").mkdir(exist_ok=True)
  pieces = []
  for path in sorted(folder.glob("episode_*.mcap")):
    joints, grip, frames, _ = read(path)
    st = stops(joints, frames[-1])
    # standing: before leaving, and right on arriving (later the operator may already have put the next cube down)
    shots = frames_at(path, [(max(a, b - 1.5), b) for a, b in st] + [(a, min(b, a + 1.5)) for a, b in st])
    for k, ((s0, s1), (e0, e1)) in enumerate(zip(st, st[1:])):
      before, after = shots[k], shots[len(st) + k + 1]
      gone, come, _ = changes(before, after)
      kept = keep(joints, grip, s1, e0)
      pieces.append({"episode": path.stem, "piece": k + 1, "t0": kept[0][0], "t1": kept[-1][1], "keep": kept,
                     "duration": round(sum(b - a for a, b in kept), 2), "raw": round(e1 - s0, 2),
                     "grasp": grasp(joints, grip, s1, e0), "gone": gone, "come": come, "before": before, "after": after,
                     "candidates": taken(gone, come)})

  # table (mm) -> image (px) from the pieces with exactly one candidate and a grasp; decides the rest
  sure = [p for p in pieces if len(p["candidates"]) == 1 and p["grasp"] is not None]
  H = None
  if len(sure) >= 6:
    H, _ = cv2.findHomography(np.float32([p["grasp"] for p in sure]), np.float32([p["candidates"][0][2] for p in sure]), cv2.RANSAC, 25)
  to_px = lambda xy: cv2.perspectiveTransform(np.float32([[xy]]), H)[0, 0] if H is not None and xy is not None else None

  out = []
  for p in pieces:
    px = to_px(p["grasp"])
    cands = p["candidates"]
    note = None
    if p["grasp"] is None:  # the gripper never closed: nothing was carried, whatever got pushed
      status, pick, note = "failed", None, "the gripper never closed"
    elif not cands and p["gone"]:  # every gone cube is still on the table nearby: pushed, not carried
      status, pick, note = "failed", None, "the cube was only pushed"
    elif not cands:
      status, pick, note = "failed", None, "nothing left the table"
    elif len(cands) == 1:
      status, pick = "ok", cands[0]
    elif px is not None:
      status, pick, note = "ok", min(cands, key=lambda c: math.dist(c[2], px)), f"{len(cands)} candidates, picked by grasp position"
    else:
      status, pick, note = "unsure", max(cands, key=lambda c: c[1]), f"{len(cands)} candidates, picked the largest"
    entry = {k: p[k] for k in ("episode", "piece", "t0", "t1", "keep", "duration")}
    entry.update(status=status, note=note, grasp_mm=None if p["grasp"] is None else [round(float(v), 1) for v in p["grasp"]])
    if pick is not None:
      yb = yellow(p["before"])
      lab = cv2.connectedComponents(yb)[1]
      ids = np.unique(lab[pick[0] & (yb > 0)])
      whole = np.isin(lab, ids[ids > 0]) if len(ids[ids > 0]) else pick[0]
      if whole.sum() > 1.6 * pick[1]:  # touching a cube that stayed (or the box): only what went missing
        whole = pick[0]
      cnts, _ = cv2.findContours(whole.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
      mask = cv2.drawContours(np.zeros(whole.shape, np.uint8), cnts, -1, 255, cv2.FILLED)  # holes (arrows) filled
      name = f"masks/{p['episode']}_{p['piece']}.png"
      cv2.imwrite(str(folder / name), mask)
      entry.update(mask=name, pixel=[round(float(v), 1) for v in pick[2]], area=int(mask.sum() // 255))
      if px is not None:
        entry["grasp_px_error"] = round(math.dist(pick[2], px), 1)  # how well the grasp agrees with the mask
    out.append(entry)
    p["entry"], p["mask"] = entry, (cv2.imread(str(folder / entry["mask"]), 0) if "mask" in entry else None)

  (folder / "segments.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
  for ep in sorted({p["episode"] for p in pieces}):
    rows = []
    for p in [p for p in pieces if p["episode"] == ep]:
      b, a = p["before"].copy(), p["after"].copy()
      if p["mask"] is not None:
        cnts, _ = cv2.findContours(p["mask"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(b, cnts, -1, (255, 0, 255), 3)
      px = to_px(p["grasp"])
      if px is not None:
        cv2.drawMarker(b, tuple(int(v) for v in px), (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
      m = cv2.cvtColor(p["mask"] if p["mask"] is not None else np.zeros(b.shape[:2], np.uint8), cv2.COLOR_GRAY2BGR)
      e = p["entry"]
      label = f"{ep} #{e['piece']}  {e['t0']}-{e['t1']} s  {e['status']}" + (f"  ({e['note']})" if e["note"] else "")
      cv2.putText(b, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
      rows.append(np.hstack([b, a, m]))
    sheet = np.vstack(rows)
    cv2.imwrite(str(folder / "review" / f"{ep}.jpg"), cv2.resize(sheet, (sheet.shape[1] // 2, sheet.shape[0] // 2)))
  counts = {s: sum(e["status"] == s for e in out) for s in ("ok", "unsure", "failed")}
  print(f"{len(out)} pieces: {counts}; homography from {len(sure)} sure pieces" + ("" if H is not None else " — not enough, none"))
  ok = [p for p in pieces if p["entry"]["status"] == "ok"]
  print(f"ok pieces: {sum(p['raw'] for p in ok):.0f} s base to base, {sum(p['duration'] for p in ok):.0f} s kept, "
        f"{sum(len(p['keep']) - 1 for p in ok)} stands cut out")
  for e in out:
    if e["status"] != "ok" or e["note"] or e.get("grasp_px_error", 0) > 40:
      print(" ", e["episode"], e["piece"], e["status"], e["note"] or "", "grasp_px_error", e.get("grasp_px_error"))


if __name__ == "__main__":
  main(sys.argv[1])
