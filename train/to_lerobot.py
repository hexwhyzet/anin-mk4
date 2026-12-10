"""Recorded pieces (datasets/<name>/segments.json from backend/segments.py) -> a LeRobot dataset for ACT / SmolVLA.

  train/venv/bin/python train/to_lerobot.py datasets/demo datasets/demo_lerobot [--limit N] [--top 480x360 --wrist 384x240]

One LeRobot episode per piece that took a cube, its kept parts back to back on a FPS grid.
  observation.state   J1..J6 (deg), gripper (deg, the last command: the servo reports nothing). No target centre: the
                      policy must find the cube by its outline, not drive to two numbers in top camera pixels
  action              J1..J6 where the arm was LEAD s later (its telemetry: the console streams no commands to record),
                      gripper command
  observation.images.top    the top camera with the cube to take outlined, as it will be at inference; black where
                            top_off(): at the cube and over the bin the wrist camera must do the fine work
  observation.images.wrist  the camera on the gripper
Images keep the recorded size unless --top / --wrist ask for another (the outline is drawn first, then shrunk with it):
smaller frames train faster, and inference must shrink its frames the same way.
Angles between telemetry messages are interpolated, across a gap (the arm stood) held.
--goal: no top camera. Instead observation.images.goal, the wrist camera's frame at Home before the piece with the cube
taken outlined (wrist_targets.py, run first), the same for the whole episode: the target given from the arm's own view.
"""
import argparse
import json
import math
import shutil
import sys
from bisect import bisect_right
from pathlib import Path

import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "backend"))
from teleop import TOOL, rot, wrist  # noqa: E402  forward kinematics, the same the console uses

from lerobot.datasets import LeRobotDataset
from lerobot.configs.video import RGBEncoderConfig
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

FPS = 30
LEAD = 0.1  # s: the action is where the arm got to this much later (the console queues 60 ms ahead, plus the filter)
STILL = 0.15  # s between telemetry messages: longer and the arm stood, so hold instead of interpolating
TASK = "pick the highlighted cube and put it in the box"
CAMS = {"/cam2/image/compressed": "top", "/cam1/image/compressed": "wrist"}
OUTLINE = ((255, 0, 255), 3)  # BGR, px at 640x480: the same must be drawn at inference
NAMES = [f"J{i}" for i in range(1, 7)] + ["gripper"]
# Heights of the gripper tip from the shoulder (mm; the table is at about -280). From the 50 pieces of datasets/demo:
# grasps at J1 -25..19 deg and tip -283..-239, releases at J1 39..47 deg and tip -249..-164. Thresholds picked there.
BIN_J1, BIN_HYST = 25.0, 5.0  # deg: J1 past this is over the bin (left); back on only below BIN_J1 - BIN_HYST
NEAR_Z, NEAR_HYST = -240.0, 50.0  # mm: tip below this is at the cube (~6.6 s, ~9 mm before the grasp); back on only
# above NEAR_Z + NEAR_HYST, so lifting the gripper a little does not give the top camera back
RELEASE_Z = -150.0  # the gripper may not open with the tip above this: no dropping from high up (act_worker.py)


def tip_z(j):
  """Gripper tip height (mm from the shoulder) of joint angles J1..J6 (deg)."""
  return float((wrist(j) + rot(j)[:, 2] * TOOL)[2])


def top_off(j, was):
  """The top camera is blanked for the policy: over the bin or down at the cube, given whether it was blanked a frame ago
  (hysteresis). The same rule here, frame by frame, and at inference, plan by plan."""
  return j[0] >= BIN_J1 - (BIN_HYST if was else 0) or tip_z(j) < NEAR_Z + (NEAR_HYST if was else 0)


GOAL_Z, GOAL_HYST = -230.0, 50.0  # mm: --goal-off blanks the goal photo with the tip below GOAL_Z (~4 cm above the grasp,
# the cube already whole in the wrist view), back only above GOAL_Z + GOAL_HYST: the last cm are aimed by the live view


def goal_off(j, was):
  """The goal photo is blanked for the policy: down near the cube, given whether it was blanked a frame ago (hysteresis).
  The same rule here, frame by frame, and at inference, plan by plan."""
  return tip_z(j) < GOAL_Z + (GOAL_HYST if was else 0)



DONE_TAIL = 1.0  # s kept after the last release (the cube let go over the box): --done marks them done, the rest is cut


def release(grip, t0, t1):
  """The time of the piece's last gripper command if it opens the fingers: the cube let go in the box. None otherwise."""
  cmds = [(t, g) for t, g in grip if t0 <= t <= t1]
  return cmds[-1][0] if len(cmds) > 1 and cmds[-1][1] > min(g for _, g in cmds) else None


assert release([(1, 19), (2, 36), (3, 19), (4, 36)], 0, 5) == 4 and release([(1, 19)], 0, 5) is None


def read(path):
  """Telemetry, gripper commands and the camera frames' (time, offset) of one episode; times in s from its first message."""
  joints, grip, frames, t0 = [], [], {c: [] for c in CAMS}, None
  decode = DecoderFactory()
  decoders = {}
  with open(path, "rb") as f:
    for schema, channel, msg in make_reader(f).iter_messages(log_time_order=True):
      t0 = t0 or msg.log_time
      t = (msg.log_time - t0) / 1e9
      if channel.topic in CAMS:
        frames[channel.topic].append((t, msg.log_time))
        continue
      dec = decoders.setdefault(schema.id, decode.decoder_for(channel.message_encoding, schema))
      ros = dec(msg.data)
      if channel.topic == "/joint_states":
        joints.append((t, [math.degrees(p) for p in ros.position]))
      elif channel.topic == "/gripper":
        grip.append((t, math.degrees(ros.position[0])))
  return joints, grip, frames


def images(path, wanted):
  """{(topic, log_time): BGR image} for the wanted frames only: one pass, decoding just those."""
  out, decode, decoders = {}, DecoderFactory(), {}
  with open(path, "rb") as f:
    for schema, channel, msg in make_reader(f).iter_messages(topics=list(CAMS)):
      if (channel.topic, msg.log_time) in wanted:
        dec = decoders.setdefault(schema.id, decode.decoder_for(channel.message_encoding, schema))
        out[(channel.topic, msg.log_time)] = cv2.imdecode(np.frombuffer(bytes(dec(msg.data).data), np.uint8), cv2.IMREAD_COLOR)
  return out


def angles(joints, t):
  times = [j[0] for j in joints]
  i = bisect_right(times, t) - 1
  if i < 0:
    return joints[0][1]
  if i + 1 >= len(joints) or times[i + 1] - times[i] > STILL:
    return joints[i][1]
  w = (t - times[i]) / (times[i + 1] - times[i])
  return [a + (b - a) * w for a, b in zip(joints[i][1], joints[i + 1][1])]


def command(grip, t):
  i = bisect_right([g[0] for g in grip], t) - 1
  return grip[max(i, 0)][1] if grip else 0.0


def nearest(frames, t):
  times = [f[0] for f in frames]
  i = bisect_right(times, t)
  return min(frames[max(i - 1, 0):i + 1], key=lambda f: abs(f[0] - t))[1]


def draw_goal(home, outline):
  """The wrist camera's Home frame (BGR, as recorded) with the target's outline (0..1) drawn: the goal image, here and
  at inference (act_worker.py)."""
  h, w = home.shape[:2]
  return cv2.drawContours(home.copy(), [np.int32(np.round(np.array(outline) * [w, h]))], -1, *OUTLINE)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("src")
  ap.add_argument("dst")
  ap.add_argument("--limit", type=int, help="only the first N pieces: a quick check")
  ap.add_argument("--since", help="only episodes from this one on, e.g. episode_0011")
  size = lambda v: tuple(int(x) for x in v.split("x"))  # WxH
  ap.add_argument("--top", type=size, help="top camera frames resized to WxH")
  ap.add_argument("--wrist", type=size, help="wrist camera frames resized to WxH")
  ap.add_argument("--goal", action="store_true", help="wrist camera only, the target as a Home frame (wrist_targets.py)")
  ap.add_argument("--done", action="store_true", help="an 8th action, done: 1 from the last release on; the return cut")
  ap.add_argument("--hw", action="store_true", help="the Mac's hardware H.264, frames encoded as they come (no PNGs)")
  ap.add_argument("--goal-off", action="store_true", help="with --goal: the goal photo black near the cube (goal_off)")
  args = ap.parse_args()
  cams = {c: k for c, k in CAMS.items() if not args.goal or k == "wrist"}
  src, dst = Path(args.src), Path(args.dst)
  if dst.exists():
    if not (dst / "meta" / "info.json").exists():
      raise SystemExit(f"{dst} exists and is not a LeRobot dataset: not touching it")
    shutil.rmtree(dst)  # a previous conversion: made again from the recordings
  pieces = [p for p in json.loads((src / "segments.json").read_text()) if p["status"] == "ok"]
  if args.goal:
    goals = json.loads((src / "wrist_targets.json").read_text())
    pieces = [p for p in pieces if f"{p['episode']}/{p['piece']}" in goals]  # the unclear ones left out there
  pieces = [p for p in pieces if not args.since or p["episode"] >= args.since][: args.limit]

  sizes = {}
  for p in pieces[:1]:
    _, _, frames = read(src / f"{p['episode']}.mcap")
    shots = images(src / f"{p['episode']}.mcap", {(c, frames[c][0][1]) for c in cams})
    sizes = {cams[c]: shots[(c, frames[c][0][1])].shape for c in cams}
  resize = {"top": args.top, "wrist": args.wrist}
  sizes = {k: (resize[k][1], resize[k][0], 3) if resize[k] else s for k, s in sizes.items()}
  if args.goal:
    sizes["goal"] = sizes["wrist"]
  features = {
    "observation.state": {"dtype": "float32", "shape": (7,), "names": NAMES},
    "action": {"dtype": "float32", "shape": (8,) if args.done else (7,), "names": NAMES + ["done"] if args.done else NAMES},
    **{f"observation.images.{k}": {"dtype": "video", "shape": s, "names": ["height", "width", "channels"]} for k, s in sizes.items()},
  }
  fast = dict(rgb_encoder=RGBEncoderConfig(vcodec="auto", crf=15), streaming_encoding=True) if args.hw else {}  # crf 15: q:v 70
  ds = LeRobotDataset.create(repo_id=f"local/{src.name}", fps=FPS, features=features, root=dst, robot_type="ar4", use_videos=True,
                             image_writer_threads=4, **fast)  # frames go to disk beside the decoding, not after it

  for ep in sorted({p["episode"] for p in pieces}):
    path = src / f"{ep}.mcap"
    joints, grip, frames = read(path)
    mine = [p for p in pieces if p["episode"] == ep]
    grids = {p["piece"]: [a + k / FPS for a, b in p["keep"] for k in range(int((b - a) * FPS))] for p in mine}
    ends = {p["piece"]: release(grip, p["t0"], p["t1"]) for p in mine} if args.done else {}
    for k, r in ends.items():  # the arm's way back to Home is the console's job: the policy stops when done
      if r is None:
        raise SystemExit(f"{ep} #{k}: no release in the piece, --done can't mark it")
      grids[k] = [t for t in grids[k] if t <= r + DONE_TAIL]
    wanted = {(c, nearest(frames[c], t)) for g in grids.values() for t in g for c in cams}
    shots = images(path, wanted)
    for p in mine:
      if args.goal:
        g = goals[f"{p['episode']}/{p['piece']}"]
        goal = cv2.imread(str(src / g["home"]))
        goal = draw_goal(goal, g["outline"])
        if resize["wrist"]:
          goal = cv2.resize(goal, resize["wrist"], interpolation=cv2.INTER_AREA)
        goal = cv2.cvtColor(goal, cv2.COLOR_BGR2RGB)
      else:
        mask = cv2.imread(str(src / p["mask"]), 0)
        outline = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
      off = goff = False  # pieces start on the base, the top camera and the goal seen
      for t in grids[p["piece"]]:
        j = angles(joints, t)
        off = top_off(j, off)
        goff = args.goal_off and goal_off(j, goff)
        frame = {"task": TASK,
                 "observation.state": np.float32(j + [command(grip, t)]),
                 "action": np.float32(angles(joints, t + LEAD) + [command(grip, t)] + ([float(t >= ends[p["piece"]])] if args.done else []))}
        if args.goal:
          frame["observation.images.goal"] = np.zeros_like(goal) if goff else goal
        for c, key in cams.items():
          img = shots[(c, nearest(frames[c], t))]
          if key == "top":
            img = np.zeros_like(img) if off else cv2.drawContours(img.copy(), outline, -1, *OUTLINE)
          if resize[key]:
            img = cv2.resize(img, resize[key], interpolation=cv2.INTER_AREA)
          frame[f"observation.images.{key}"] = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        ds.add_frame(frame)
      ds.save_episode()
      print(f"{ep} #{p['piece']}: {len(grids[p['piece']])} frames", flush=True)
  ds.finalize()
  print(f"{dst}: {len(pieces)} episodes")


if __name__ == "__main__":
  main()
