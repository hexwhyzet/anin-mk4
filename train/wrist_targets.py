"""Which cube each piece took, on the wrist camera's frame at Home: the goal image of a wrist-only policy.

  train/venv/bin/python train/wrist_targets.py datasets/demo      -> datasets/demo/wrist_targets.json, wrist_home/*.jpg

Every piece starts and ends at Home, where the wrist camera sees the whole table from the same place each time. The cube
taken is the bright spot of a cube's size there before the piece and gone after it (segments.py does it by yellow on the
top camera; on the wrist camera the cubes come out pale, so by brightness). A piece with no clear single spot is left out.
Output per piece: the Home frame before it (WIDTHxHEIGHT, median of a few frames) and the cube's outline (0..1).
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from mcap_ros2.reader import read_ros2_messages

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "backend"))
import segments  # noqa: E402

WRIST = "/cam1/image/compressed"
HEIGHT = 480  # px, as act_worker.py and to_lerobot.py keep the wrist frames
DARKER = 45  # grey levels a spot must lose to count as gone
AREA = (250, 1500)  # px at 768x480: a cube seen from Home
CLEAR = 0.5  # the next gone spot must be below this share of the biggest, or the piece is unclear
BOX = 2000  # px: yellow this big is the box, where cubes come and go
SKIP = {"episode_0004/1", "episode_0008/1",  # datasets/demo: not at Home at the start / neighbours pushed, checked by eye
        "episode_0012/12", "episode_0012/13"}  # pushed, not carried / the top camera froze, checked by eye


def home_frames(path, spans):
  """The median wrist frame (HEIGHT px high) of each (from, to) span, s from the recording's first message."""
  want, t0 = [[] for _ in spans], None
  for m in read_ros2_messages(str(path), topics=[WRIST]):
    t0 = t0 or m.log_time_ns
    t = (m.log_time_ns - t0) / 1e9
    hit = [i for i, (a, b) in enumerate(spans) if a <= t <= b and len(want[i]) < 7]
    if hit:
      img = cv2.imdecode(np.frombuffer(bytes(m.ros_msg.data), np.uint8), cv2.IMREAD_COLOR)
      img = cv2.resize(img, (round(img.shape[1] * HEIGHT / img.shape[0]), HEIGHT), interpolation=cv2.INTER_AREA)
      for i in hit:
        want[i].append(img)
  return [np.median(np.stack(w), 0).astype(np.uint8) if w else None for w in want]


def gone(before, after):
  """Cube-sized spots bright in before and not in after, away from the box: [(mask, area, centre)], biggest first."""
  g = lambda i: np.float32(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY))
  (dx, dy), _ = cv2.phaseCorrelate(g(before), g(after))  # back at Home a few px off: the whole view shifted
  moved = cv2.warpAffine(after, np.float32([[1, 0, -dx], [0, 1, -dy]]), after.shape[1::-1], borderMode=cv2.BORDER_REPLICATE)
  gb, ga, gm = (cv2.GaussianBlur(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.int16) for i in (before, after, moved))
  # gone both with the view realigned and as shot: not the shifted scene (edges), not the gripper fixed to the camera
  d = np.uint8((gb - ga > DARKER) & (gb - gm > DARKER)) * 255
  d = cv2.morphologyEx(d, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
  box = np.zeros_like(d)
  for m, a, _ in segments.blobs(segments.yellow(before), 1) + segments.blobs(segments.yellow(after), 1):
    if a > BOX:
      box[m] = 255
  d &= ~cv2.dilate(box, np.ones((41, 41), np.uint8))
  return sorted([b for b in segments.blobs(d, 1) if b[1] >= 100], key=lambda b: -b[1])


def target(before, after):
  """The outline (0..1) of the one cube taken, or None when it is not clear."""
  h, w = before.shape[:2]
  edge = lambda m: m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any()  # a shifted view's border strip
  spots = [s for s in gone(before, after) if AREA[0] <= s[1] <= AREA[1] * 2 and not edge(s[0])]  # the gripper is far bigger
  if not spots or spots[0][1] > AREA[1] or (len(spots) > 1 and spots[1][1] >= CLEAR * spots[0][1]):
    return None
  cnt = max(cv2.findContours(spots[0][0].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
  return [[float(x / w), float(y / h)] for x, y in cnt[:, 0]]


def main(folder):
  root = Path(folder)
  (root / "wrist_home").mkdir(exist_ok=True)
  pieces = [p for p in json.loads((root / "segments.json").read_text()) if p["status"] == "ok"]
  out = {}
  for p in pieces:
    key = f"{p['episode']}/{p['piece']}"
    if key in SKIP:
      continue
    before, after = home_frames(root / f"{p['episode']}.mcap", [(p["t0"] - 0.7, p["t0"] - 0.05), (p["t1"] + 0.05, p["t1"] + 0.7)])
    outline = target(before, after) if before is not None and after is not None else None
    if outline is None:
      print(f"{key}: unclear which cube was picked, skipped")
      continue
    name = f"wrist_home/{p['episode']}_{p['piece']}.jpg"
    cv2.imwrite(str(root / name), before, [cv2.IMWRITE_JPEG_QUALITY, 95])
    out[key] = {"home": name, "outline": outline}
  (root / "wrist_targets.json").write_text(json.dumps(out))
  print(f"labeled {len(out)} of {len(pieces)} segments")


# a still scene with one bright square gone is that square, a second as big one makes it unclear
_b = np.zeros((HEIGHT, 768, 3), np.uint8)
_b[200:220, 300:320] = 255
assert target(_b, np.zeros_like(_b)) is not None
_b[300:320, 500:520] = 255
assert target(_b, np.zeros_like(_b)) is None
_b = np.repeat(np.random.default_rng(0).integers(0, 90, (HEIGHT, 768, 1), dtype=np.uint8), 3, 2)  # grey texture: a shift to measure
_a = np.roll(_b, 8, axis=0)
_b[200:220, 300:320] = 255
assert target(_b, _a) is not None

if __name__ == "__main__":
  main(sys.argv[1])
