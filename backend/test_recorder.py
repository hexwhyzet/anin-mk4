"""Self-check of the demonstration recorder without a robot or cameras: venv/bin/python test_recorder.py"""
import json
import math
import tempfile
from pathlib import Path

import cv2
import numpy as np
from mcap_ros2.reader import read_ros2_messages

import recorder as r

r.DATASETS = Path(tempfile.mkdtemp()) / "datasets"  # never touch the real ones


def jpeg(w, h, level):
  return cv2.imencode(".jpg", np.full((h, w, 3), level, np.uint8))[1].tobytes()


def fails(f):
  try:
    f()
  except ValueError:
    return True
  return False


# names that could leave the datasets folder are refused
assert all(fails(lambda n=n: r.folder(n)) for n in ("", "..", "a/b", "../x", ".hidden", "x" * 65))
assert fails(lambda: r.episode_file("demo", "../../etc")) and r.folder("\u043a\u0443\u0431\u0438\u043a\u0438-1").name == "\u043a\u0443\u0431\u0438\u043a\u0438-1"
assert r.dark(jpeg(64, 48, 0)) and not r.dark(jpeg(64, 48, 120))

# an episode: a phone camera shrinks to 480 px, a small one is kept as it is
meta = {"task": "cube into the box", "started": "2026-11-26T20:00:00", "cameras": {"cam1": {"name": "iPhone"}, "cam2": {"name": "ELP"}}}
ep = r.start("demo", meta, ["cam1", "cam2"])
assert ep.name == "episode_0001"
ep.joints([0, 0, 0, 0, 54, 0])
ep.grip(30)
ep.grip(None)  # a released servo writes nothing
for k in range(10):
  ep.frame("cam1", jpeg(1920, 1440, 100))
  ep.frame("cam2", jpeg(320, 240, 100))
  ep.joints([k, 0, 0, 0, 54, 0])
summary = ep.stop()
assert summary["joint_events"] == 11 and summary["cameras"]["cam1"]["frames"] == 10 and summary["success"] is None

msgs = list(read_ros2_messages(str(r.episode_file("demo", "episode_0001"))))
by = {}
for m in msgs:
  by.setdefault(m.channel.topic, []).append(m)
assert {k: len(v) for k, v in by.items()} == {"/joint_states": 11, "/gripper": 1, "/cam1/image/compressed": 10,
                                              "/cam2/image/compressed": 10}
last = by["/joint_states"][-1].ros_msg
assert list(last.name) == r.JOINTS and abs(last.position[0] - math.radians(9)) < 1e-9 and abs(last.position[4] - math.radians(54)) < 1e-9
assert abs(by["/gripper"][0].ros_msg.position[0] - math.radians(30)) < 1e-9
sizes = {t: cv2.imdecode(np.frombuffer(bytes(v[0].ros_msg.data), np.uint8), cv2.IMREAD_COLOR).shape[:2] for t, v in by.items() if "image" in t}
assert sizes == {"/cam1/image/compressed": (480, 640), "/cam2/image/compressed": (240, 320)}, sizes
stamps = [m.log_time_ns for m in by["/joint_states"]]
assert stamps == sorted(stamps)
stamp = by["/joint_states"][0].ros_msg.header.stamp
assert stamp.sec * 10**9 + stamp.nanosec == stamps[0]

from mcap.reader import make_reader  # noqa: E402

with open(r.episode_file("demo", "episode_0001"), "rb") as f:
  stored = {m.name: m.metadata for m in make_reader(f).iter_metadata()}
assert json.loads(stored["episode"]["task"]) == "cube into the box"

# the next episode gets the next number; marking and deleting go through index.json
r.start("demo", meta, ["cam1"]).stop()
assert list(r.index("demo")) == ["episode_0001", "episode_0002"]
r.mark("demo", "episode_0001", True)
assert r.index("demo")["episode_0001"]["success"] is True
assert fails(lambda: r.mark("demo", "episode_0009", True))
r.delete("demo", "episode_0002")
assert list(r.index("demo")) == ["episode_0001"] and not r.episode_file("demo", "episode_0002").exists()
assert r.start("demo", meta, []).name == "episode_0002"  # numbers come from the files that exist
assert r.datasets() == ["demo"]
print("ok")
