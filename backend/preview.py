"""A recorded episode as an ordinary video: both cameras side by side, time, joint angles and gripper below.

  backend/venv/bin/python backend/preview.py datasets/demo/episode_0001.mcap   ->  datasets/demo/episode_0001.mp4
  backend/venv/bin/python backend/preview.py datasets/demo                     ->  datasets/demo/clips/<episode>_<piece>.mp4
    one per piece of segments.json that took a cube: its kept parts back to back, the cube taken outlined on the top camera
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from mcap_ros2.reader import read_ros2_messages

H, BAR = 480, 44  # px: camera height, text bar
TOP = "/cam2/image/compressed"  # the camera the masks are drawn for (segments.py)


class Clip:
  def __init__(self, dst, keep=None, mask=None, label=""):
    self.dst, self.keep, self.label, self.ffmpeg = dst, keep, label, None
    self.outline = None if mask is None else cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]

  def wants(self, t):
    return self.keep is None or any(a <= t <= b for a, b in self.keep)

  def write(self, frames, t, joints, grip):
    if self.outline is not None and TOP in frames:
      frames = {**frames, TOP: cv2.drawContours(frames[TOP].copy(), self.outline, -1, (255, 0, 255), 3)}
    row = np.hstack([frames[k] for k in sorted(frames)])
    bar = np.zeros((BAR, row.shape[1], 3), np.uint8)
    text = f"{self.label}{t:6.2f} s   "
    text += "  ".join(f"J{i} {v:6.1f}" for i, v in enumerate(joints or [], 1)) or "J -"
    text += f"   grip {grip:.0f}" if grip is not None else "   grip -"
    cv2.putText(bar, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    out = np.vstack([row, bar])
    if self.ffmpeg is None:
      h, w = out.shape[:2]
      self.ffmpeg = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{w}x{h}",
                                      "-r", "30", "-i", "-", "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-c:v", "h264_videotoolbox",
                                      "-b:v", "6M", "-pix_fmt", "yuv420p", str(self.dst)], stdin=subprocess.PIPE)
    self.ffmpeg.stdin.write(out.tobytes())

  def close(self):
    if self.ffmpeg:
      self.ffmpeg.stdin.close()
      self.ffmpeg.wait()


def render(src, clips):
  """One pass over the episode, each frame into the clips that want it."""
  frames, joints, grip, t0 = {}, None, None, None
  for m in read_ros2_messages(str(src)):  # in log time order
    t0 = t0 or m.log_time_ns
    t, topic = (m.log_time_ns - t0) / 1e9, m.channel.topic
    if topic == "/joint_states":
      joints = [math.degrees(p) for p in m.ros_msg.position]
    elif topic == "/gripper":
      grip = math.degrees(m.ros_msg.position[0])
    elif topic.endswith("/image/compressed"):
      img = cv2.imdecode(np.frombuffer(bytes(m.ros_msg.data), np.uint8), cv2.IMREAD_COLOR)
      frames[topic] = cv2.resize(img, (round(img.shape[1] * H / img.shape[0]), H))
      if topic != min(frames) or len(frames) < 2:  # one output frame per frame of the first camera, once both exist
        continue
      for c in clips:
        if c.wants(t):
          c.write(frames, t, joints, grip)
  for c in clips:
    c.close()
  return [c.dst for c in clips if c.ffmpeg]


def main(src):
  src = Path(src)
  if src.is_file():
    done = render(src, [Clip(src.with_suffix(".mp4"))])
    sys.exit("the episode needs frames from both cameras") if not done else print(done[0])
    return
  (src / "clips").mkdir(exist_ok=True)
  pieces = [p for p in json.loads((src / "segments.json").read_text()) if p["status"] == "ok"]
  for ep in sorted({p["episode"] for p in pieces}):
    clips = [Clip(src / "clips" / f"{p['episode']}_{p['piece']}.mp4", p["keep"], cv2.imread(str(src / p["mask"]), 0),
                  f"{p['episode'][-2:]}#{p['piece']}  ") for p in pieces if p["episode"] == ep]
    for dst in render(src / f"{ep}.mcap", clips):
      print(dst)


if __name__ == "__main__":
  main(sys.argv[1])
