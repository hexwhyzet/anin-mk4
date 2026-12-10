"""Demonstrations for ACT: what the arm did during one episode, on the server's clock. No board I/O here.

One MCAP file per episode (rosbag2's format; Foxglove opens it, no ROS needed), ROS 2 messages:
  /joint_states             sensor_msgs/JointState  J1..J6, rad: firmware stream telemetry (~20 Hz while the phone drives)
  /gripper                  sensor_msgs/JointState  "gripper", rad: the commanded servo angle (the servo reports nothing)
  /<role>/image/compressed  sensor_msgs/CompressedImage  jpeg, HEIGHT px high, stamped on arrival
Episode details (task, cameras, limits, teleop parameters) are MCAP metadata "episode". MCAP is append-only, so what is
known only afterwards (success, frame counts) lives in the dataset's index.json.

Raw on purpose: a converter resamples it, so the action can be redefined without recording again.
"""
import json
import math
import os
import re
import shutil
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from mcap.writer import CompressionType
from mcap_ros2.writer import Writer

DATASETS = Path(__file__).resolve().parents[1] / "datasets"
NAME = re.compile(r"[\w-]{1,64}")  # one path component: letters (cyrillic too), digits, _ and -
EPISODE = re.compile(r"episode_\d{4}")
HEIGHT = 480  # px; ACT trains on 640x480
QUALITY = 90  # JPEG
BACKLOG = 30  # frames waiting for the encoder per episode; beyond that new ones are dropped and counted
MIN_FREE = 2 << 30  # bytes
DARK = 5  # mean brightness of a black frame (Continuity Camera behind a VPN gives 0)

_TIME = "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec"
_HEADER = "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id"
_SEP = "\n" + "=" * 80 + "\n"
JOINT_STATE = _SEP.join(["std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort",
                         _HEADER, _TIME])
COMPRESSED_IMAGE = _SEP.join(["std_msgs/Header header\nstring format\nuint8[] data", _HEADER, _TIME])
JOINTS = [f"J{i}" for i in range(1, 7)]


def folder(dataset):
  """The dataset folder. ValueError for a name that could point outside DATASETS."""
  if not NAME.fullmatch(str(dataset)):
    raise ValueError("invalid dataset name")
  return DATASETS / dataset


def episode_file(dataset, episode):
  if not EPISODE.fullmatch(str(episode)):
    raise ValueError("invalid episode name")
  return folder(dataset) / f"{episode}.mcap"


def free():
  return shutil.disk_usage(DATASETS if DATASETS.exists() else DATASETS.parent).free


def dark(jpeg):
  img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
  return img is None or img.mean() < DARK


def datasets():
  return sorted(p.name for p in DATASETS.iterdir() if p.is_dir() and NAME.fullmatch(p.name)) if DATASETS.exists() else []


def index(dataset):
  """{episode: summary}; summaries of the episodes whose files exist."""
  try:
    data = json.loads((folder(dataset) / "index.json").read_text())
  except FileNotFoundError:
    return {}
  return {e: s for e, s in data.items() if episode_file(dataset, e).exists()}


def _save_index(dataset, data):
  path = folder(dataset) / "index.json"
  tmp = path.with_suffix(".tmp")
  tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1))
  os.replace(tmp, path)  # a reader never sees half a file


def mark(dataset, episode, success):
  data = index(dataset)
  if episode not in data:
    raise ValueError(f"no such episode: {episode}")
  data[episode]["success"] = success
  _save_index(dataset, data)


def delete(dataset, episode):
  path = episode_file(dataset, episode)
  data = index(dataset)
  data.pop(episode, None)
  _save_index(dataset, data)
  path.unlink(missing_ok=True)


def shrink(jpeg):
  """The frame HEIGHT px high, re-encoded; the original if it is no higher."""
  head = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
  if head is None or head.shape[0] * 8 <= HEIGHT:
    return jpeg
  img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_COLOR_2 if head.shape[0] * 4 >= HEIGHT else cv2.IMREAD_COLOR)
  h, w = img.shape[:2]
  if h != HEIGHT:
    img = cv2.resize(img, (round(w * HEIGHT / h), HEIGHT), interpolation=cv2.INTER_AREA)
  return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])[1].tobytes()


class Episode:
  def __init__(self, dataset, name, meta, roles):
    self.dataset, self.name, self.meta, self.roles = dataset, name, meta, list(roles)
    self.t0, self.wall0 = time.monotonic(), time.time_ns()
    self.joint_events, self.frames, self.dropped = 0, {r: [] for r in roles}, {r: 0 for r in roles}
    self.lock, self.backlog, self.open, self.error = threading.Lock(), threading.Semaphore(BACKLOG), True, None
    self.encode = ThreadPoolExecutor(2)  # JPEG resizing stays off the event loop
    self.file = open(episode_file(dataset, name), "wb")
    self.writer = Writer(self.file, compression=CompressionType.NONE)  # JPEG won't shrink
    self.joint_schema = self.writer.register_msgdef("sensor_msgs/msg/JointState", JOINT_STATE)
    self.image_schema = self.writer.register_msgdef("sensor_msgs/msg/CompressedImage", COMPRESSED_IMAGE)

  def now(self):
    return time.monotonic() - self.t0

  def _write(self, topic, schema, t, frame_id, **fields):
    """One message stamped t s after the start; called from the board threads, the encoder and the event loop."""
    ns = self.wall0 + round(t * 1e9)
    header = {"stamp": {"sec": ns // 10**9, "nanosec": ns % 10**9}, "frame_id": frame_id}
    with self.lock:
      if self.open:
        try:
          self.writer.write_message(topic, schema, {"header": header, **fields}, log_time=ns, publish_time=ns)
        except Exception as e:  # never into the thread that drives the arm: the episode just stops recording
          self.open, self.error = False, str(e)

  def joints(self, j):
    self.joint_events += 1
    self._write("/joint_states", self.joint_schema, self.now(), "base", name=JOINTS,
                position=[math.radians(v) for v in j], velocity=[], effort=[])

  def grip(self, angle):
    if angle is not None:  # None: the servo was released, its angle is unknown
      self._write("/gripper", self.joint_schema, self.now(), "gripper", name=["gripper"],
                  position=[math.radians(angle)], velocity=[], effort=[])

  def frame(self, role, jpeg):
    t = self.now()  # arrival, before the encoder's queue
    if not self.backlog.acquire(blocking=False):
      self.dropped[role] += 1
      return
    self.frames[role].append(t)

    def job():
      try:
        self._write(f"/{role}/image/compressed", self.image_schema, t, role, format="jpeg", data=shrink(jpeg))
      finally:
        self.backlog.release()
    self.encode.submit(job)

  def status(self):
    return {"dataset": self.dataset, "episode": self.name, "t": round(self.now(), 1),
            "frames": {r: len(f) for r, f in self.frames.items()}, "joints": self.joint_events, "error": self.error}

  def stop(self):
    """Blocking: waits for the encoder. Returns the summary saved to index.json."""
    duration = self.now()
    self.encode.shutdown(wait=True)
    cams = {}
    for role in self.roles:
      times = self.frames[role]
      cams[role] = {**self.meta["cameras"][role], "frames": len(times), "dropped": self.dropped[role],
                    "max_gap": round(max((b - a for a, b in zip(times, times[1:])), default=0.0), 3)}
    summary = {"task": self.meta["task"], "started": self.meta["started"], "duration": round(duration, 2),
               "joint_events": self.joint_events, "cameras": cams, "success": None, "error": self.error}
    with self.lock:
      self.open = False
      try:
        self.writer.add_metadata("episode", {k: json.dumps(v, ensure_ascii=False) for k, v in self.meta.items()})
        self.writer.finish()
      except Exception as e:
        summary["error"] = summary["error"] or str(e)
      finally:
        self.file.close()
    data = index(self.dataset)
    data[self.name] = summary
    _save_index(self.dataset, data)
    return summary


def start(dataset, meta, roles):
  base = folder(dataset)
  base.mkdir(parents=True, exist_ok=True)
  n = max((int(p.stem[8:]) for p in base.glob("episode_*.mcap") if EPISODE.fullmatch(p.stem)), default=0) + 1
  return Episode(dataset, f"episode_{n:04d}", meta, roles)
