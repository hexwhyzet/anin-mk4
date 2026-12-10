"""AR4 Console backend: joint jog, calibration, Nano gripper, USB camera streams.

Run: backend/venv/bin/python backend/server.py  ->  http://127.0.0.1:8770
Serves the built frontend from frontend/dist (npm run build); in dev use `npm run dev`.
Don't run it together with AR4.py: a serial port can be open in only one program.
"""
import asyncio
import base64
import json
import math
import os
import plistlib
import re
import secrets
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from aiohttp import web
from serial.tools import list_ports

# ARrobots driver and ARconfig.json stay in the old HMI folder, shared with AR4.py
LEGACY = Path(os.environ.get("AR4_HMI_DIR") or Path(__file__).resolve().parents[2] / "AR4 HMI 8.0 source")
DIST = Path(__file__).resolve().parents[1] / "frontend" / "dist"
sys.path.insert(0, str(LEGACY))
from ARrobots.ARrobot import ARRobot, ARNano  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import recorder  # noqa: E402
import segments  # noqa: E402
import teleop  # noqa: E402

HTTP_PORT = 8770
CONFIG = LEGACY / "ARconfig.json"
TEENSY_VID = 0x16C0
NANO_VIDS = (0x1A86, 0x2341, 0x0403)  # CH340 clone, genuine Arduino, FTDI
ERRORS = {"L": "axis limit exceeded", "C": "collision or motor fault", "R": "position out of reach (kinematics)"}

robot = None
nano = None
teensy_usb = None  # usb_session() of the connected Teensy
robot_exec = ThreadPoolExecutor(1)  # every Teensy call goes through this one thread
nano_exec = ThreadPoolExecutor(1)
cal_cancel = threading.Event()  # makes a running calibration give up waiting for the Teensy
state = {"teensy": None, "nano": None, "firmware": None, "joints": None, "pose": None,
         "busy": None, "calibrated": False, "cal": [False] * 9, "gripper": None,
         "homing": None, "stopped": False, "gripper_amps": None,
         "remote": {"enabled": False, "connected": False, "active": False, "dry": True,  # phone, off after every start
                    "preview": None, "clamped": False, "reason": None},
         "watch_switches": False, "switches": None,
         "encoder_sync": False,  # take joint angles from the encoders while idle; off until the encoders are verified
         "teleop_lock": [True, False, False],  # J4-J6 the phone must not turn; J4 locked by default: free, it swings near J5 0
         "policy": {"target": None, "running": False, "phase": None, "t": 0.0, "reason": None}}  # the trained ACT, Policy
log = deque(maxlen=60)
clients = set()
episode = None  # recorder.Episode while recording
rec_cams = {}  # role -> (Camera, frame listener) of that episode


def set_joints(j):
  state["joints"] = [float(v) for v in j[:6]]
  if episode:
    episode.joints(state["joints"])


def note(msg, level="info"):
  log.append({"t": time.strftime("%H:%M:%S"), "level": level, "msg": msg})
  print(f"[{level}] {msg}", flush=True)


def load_cfg():
  with open(CONFIG) as f:
    return json.load(f)


def soft(cfg, key):
  """Working limit of this console. PosLim/NegLim can't serve: the firmware derives the zero from them."""
  return cfg.get(key, cfg[key.replace("Soft", "")])


def limits(cfg):
  return [[-float(soft(cfg, f"J{i}SoftNegLim")), float(soft(cfg, f"J{i}SoftPosLim"))] for i in range(1, 7)]


# ---------------------------------------------------------------- editable config

def _flag(v):
  if type(v) is not int or v not in (0, 1):  # bool is an int subclass
    raise ValueError("expected 0 or 1")
  return v


def _deg(v):
  v = float(v)
  if not math.isfinite(v) or abs(v) > 360:
    raise ValueError("expected an angle within ±360°")
  return v


def _lim(v):
  return f"{_deg(v):g}"  # the old HMI stores limits as strings


def _grip(v):
  v = float(v)
  if not v.is_integer() or not 0 <= v <= GRIP_MAX:
    raise ValueError(f"expected a whole-degree angle from 0 to {GRIP_MAX}°")
  return int(v)


def _choice(*opts):
  def check(v):
    if v not in opts:
      raise ValueError(f"expected one of {opts}")
    return v
  return check


GRIP_MAX = 45  # Nano firmware clamps the servo to 0–45°
# Gripper angles live only here; AR4.py keeps its own hardcoded 36/0 in ARNano.gripper_open/close
CONFIG_DEFAULTS = {"GripperClosed": 0, "GripperOpen": 36,
                   **{f"J{i}CalStatVal3": 0 for i in range(1, 10)}}  # stage 3 exists only in this console

# Keys the page may change in ARconfig.json, each with its validator (types match what AR4.py writes)
EDITABLE = {}
for _i in range(1, 10):
  EDITABLE.update({f"J{_i}CalStatVal": _flag, f"J{_i}CalStatVal2": _flag, f"J{_i}CalStatVal3": _flag, f"J{_i}calOff": _deg,
                   f"J{_i}CalDir": _choice("0", "1"), f"J{_i}CalSwitch": _choice("HIGH", "LOW")})
for _i in range(1, 7):
  EDITABLE.update({f"J{_i}OpenLoopVal": _flag, f"J{_i}PosLim": _lim, f"J{_i}NegLim": _lim,
                   f"J{_i}SoftPosLim": _lim, f"J{_i}SoftNegLim": _lim})
EDITABLE.update({"GripperClosed": _grip, "GripperOpen": _grip})


def save_config(changes):
  """Validate changes, merge them into ARconfig.json and write it atomically."""
  bad = [k for k in changes if k not in EDITABLE]
  if bad:
    raise ValueError(f"cannot change: {', '.join(bad)}")
  clean = {}
  for k, v in changes.items():
    try:
      clean[k] = EDITABLE[k](v)
    except (TypeError, ValueError) as e:
      raise ValueError(f"{k}: {e}") from None
  cfg = load_cfg()
  cfg.update(clean)
  for i, (lo, hi) in enumerate(limits(cfg), 1):
    if lo >= hi:
      raise ValueError(f"J{i}: lower limit {lo:g}° must be below the upper limit {hi:g}°")
    if lo < -float(cfg[f"J{i}NegLim"]) or hi > float(cfg[f"J{i}PosLim"]):
      raise ValueError(f"J{i}: working limit exceeds the axis travel −{cfg[f'J{i}NegLim']}…{cfg[f'J{i}PosLim']}°")
  if cfg.get("GripperClosed", 0) == cfg.get("GripperOpen", 36):
    raise ValueError("the gripper's open and closed angles are the same")
  tmp = CONFIG.with_suffix(".tmp")
  tmp.write_text(json.dumps(cfg, indent=4))  # same format as AR4.py's save_calibration
  os.replace(tmp, CONFIG)
  return sorted(clean)


# ---------------------------------------------------------------- Teensy (runs in robot_exec)

SWITCHES_RE = re.compile(r"\s+".join(rf"J{i} = ([01])" for i in range(1, 7)))


def _line(r):
  return r.serial_connection.readline().decode(errors="replace").strip()


def _ask(r, cmd, ok, timeout):
  """Send cmd and read lines until ok(line); boot/debug lines are skipped."""
  line = r.command(cmd, timeout=timeout)
  end = time.time() + timeout
  while not ok(line):
    if time.time() > end:
      raise TimeoutError(f"no reply to {cmd['cmd']}")
    line = _line(r)
  return line


def _is_reply(line):
  return '"msg":"robot_pos"' in line or '"msg":"error"' in line


def _apply_reply(line):
  data = json.loads(line)
  if data.get("msg") == "error":
    code = data.get("code", "?")
    axes = [f"J{i + 1}" for i, a in enumerate(data.get("axes", [])[:6]) if str(a) == "1"]
    raise RuntimeError(f"Error {code}: {ERRORS.get(code, 'see the firmware')} {' '.join(axes)}".strip())
  if data.get("flag", "").startswith("EB"):
    # sent from the E-stop interrupt, before the firmware updates its step counter: this angle is
    # wrong, and the next jog would travel the whole difference. Reconnect to read the real one.
    state["stopped"] = True
    drop("teensy", "hardware E-stop")
    raise RuntimeError("interrupted by the hardware E-stop, recalibrate the axis")
  set_joints(data["j"])
  state["pose"] = [float(v) for v in data["pose"]]


def teensy_connect(port):
  global robot
  r = ARRobot(port=port, timeout=1)  # finite timeout so a silent board can't hang the thread
  r.connect()
  try:
    hello = json.loads(_ask(r, {"cmd": "hello"}, lambda l: '"FirmwareVersion"' in l, 5))
    cfg = load_cfg()
    _ask(r, {"cmd": "update_params", "params": r._build_update_params_payload(cfg)},
         lambda l: "PARAMETERS_UPDATED" in l, 5)
    _apply_reply(_ask(r, {"cmd": "get_position"}, _is_reply, 5))
  except Exception:
    r.disconnect()
    raise
  robot = r
  state.update(teensy=port, firmware=hello.get("FirmwareVersion"), calibrated=False, cal=[False] * 9)
  global teensy_usb
  teensy_usb = usb_session()
  restore_calibration(teensy_usb)
  note(f"Teensy connected: {port}, firmware {state['firmware']}, parameters loaded from ARconfig.json")


# ---------------------------------------------------------------- calibration survives a console restart

CAL_FILE = Path(__file__).with_name("calibration_state.json")
ZERO_KEY = re.compile(r"J([1-6])(calOff|PosLim|NegLim)")  # config that defines where an axis zero is


def usb_session():
  """macOS number of this Teensy plug-in; a replug or a board reset gets a new one. None if unknown."""
  try:
    out = subprocess.run(["/usr/sbin/ioreg", "-a", "-r", "-c", "IOUSBHostDevice", "-d", "1"], capture_output=True, timeout=5).stdout
    return next((d["sessionID"] for d in plistlib.loads(out) if d.get("idVendor") == TEENSY_VID), None)
  except (OSError, subprocess.SubprocessError, plistlib.InvalidFileException, ValueError, KeyError):
    return None


def zeros():
  return {k: str(v) for k, v in load_cfg().items() if ZERO_KEY.fullmatch(k) or re.fullmatch(r"J[1-6](CalDir|MotDir|StepDeg)", k)}


def forget_calibration():
  CAL_FILE.unlink(missing_ok=True)


def store_calibration(session_id):
  """Called while idle only. Any job forgets the file first: killed half-way it would leave the arm somewhere else."""
  if not any(state["cal"][:6]) or not state["joints"] or session_id is None:
    return forget_calibration()
  data = {"session": session_id, "zeros": zeros(), "joints": state["joints"], "cal": state["cal"], "calibrated": state["calibrated"]}
  if CAL_FILE.exists() and json.loads(CAL_FILE.read_text()) == data:
    return
  tmp = CAL_FILE.with_suffix(".tmp")
  tmp.write_text(json.dumps(data))
  os.replace(tmp, CAL_FILE)


def restore_calibration(session_id):
  try:
    data = json.loads(CAL_FILE.read_text())
    same = (session_id is not None and data["session"] == session_id and data["zeros"] == zeros()
            and max(abs(a - b) for a, b in zip(data["joints"], state["joints"], strict=True)) < 0.05)
  except FileNotFoundError:
    return
  except (ValueError, KeyError, TypeError):
    same = False
  if not same:
    forget_calibration()
    return note("Calibration not restored: the Teensy was reconnected, or the angles or zero settings changed", "warn")
  state.update(cal=data["cal"], calibrated=all(data["cal"][:6]), stopped=True)  # files saved before the fix said False
  note("Calibration restored, STOP is on. Recalibrate if the motors were powered off or the arm was moved", "warn")


def teensy_move(joints, speed):
  cfg = load_cfg()
  pose = state["pose"] or [0] * 9
  cmd = {"cmd": "move_joints", "j": [round(j, 3) for j in joints] + [pose[6], pose[7], pose[8]],
         "spd": speed, "spd_type": "percent", "acc": 15, "dec": 15, "ramp": 50,
         "loop_mode": "".join(str(cfg.get(f"J{i}OpenLoopVal", 0)) for i in range(1, 7))}
  _apply_reply(_ask(robot, cmd, _is_reply, 120))


def teensy_update_params():
  _ask(robot, {"cmd": "update_params", "params": robot._build_update_params_payload(load_cfg())},
       lambda l: "PARAMETERS_UPDATED" in l, 5)
  # limits shift the zero: a stale angle would make the next jog move every axis to the wrong target
  _apply_reply(_ask(robot, {"cmd": "get_position"}, _is_reply, 5))


def teensy_set_position(joints):
  _apply_reply(_ask(robot, {"cmd": "set_position", "j": joints}, _is_reply, 10))


def teensy_correct_position():
  # replaces the commanded-step counter with the encoder counts: picks up hand moves made while the drives were off
  _apply_reply(_ask(robot, {"cmd": "correct_position"}, _is_reply, 5))


def teensy_switches():
  line = _ask(robot, {"cmd": "test_limit_switches"}, SWITCHES_RE.search, 2)
  state["switches"] = [int(v) for v in SWITCHES_RE.search(line).groups()]


def teensy_zero_axis(j):
  _apply_reply(_ask(robot, {"cmd": f"zero_j{j}"}, _is_reply, 10))


def _ask_calibration(cmd, timeout):
  """Like _ask, but cal_cancel ends the wait (robot.command() can't be interrupted)."""
  robot._drain_pending()
  if cal_cancel.is_set():
    raise RuntimeError("canceled")
  robot.send_json(cmd)
  end = time.time() + timeout
  while time.time() < end:
    if cal_cancel.is_set():
      robot.stop()  # best effort: the firmware may ignore it while homing
      raise RuntimeError("canceled, but the axes may still be moving: only the hardware E-stop can stop them")
    line = _line(robot)
    if line == "EA":  # the firmware reports a failed homing as bare text
      raise RuntimeError("limit switch not found over the full axis travel, or the E-stop is pressed")
    if _is_reply(line):
      return line
  raise TimeoutError(f"no reply to {cmd['cmd']}, the axes may still be moving")


def teensy_calibrate(*stages):
  cfg = load_cfg()
  offsets = [float(cfg.get(f"J{i}calOff", 0)) for i in range(1, 10)]
  try:
    for n, axes in enumerate(stages, 1):
      name = "calibrate" if n == 1 else "calibrate_stage2"  # the firmware runs the same routine for both
      if any(axes):
        state["homing"] = {"stage": n, "joints": [i + 1 for i, a in enumerate(axes) if a]}
        try:
          line = _ask_calibration({"cmd": name, "calibrate": axes, "offsets": offsets}, 120)
        except Exception as e:
          # still homing: a new command would queue up behind it or get its late reply,
          # so reconnect; hello succeeds only once the firmware is listening again
          drop("teensy", f"connection reset after calibration: {e}")
          raise
        _apply_reply(line)
        if axes[4] and not cal_cancel.is_set():  # the firmware always parks J5 at 45°
          teensy_move([*state["joints"][:4], 0, state["joints"][5]], 10)
  finally:
    state["homing"] = None


# ---------------------------------------------------------------- Nano (runs in nano_exec)

def nano_connect(port):
  global nano
  n = ARNano(port=port)
  n.connect()  # sleeps 2 s while the Nano resets
  try:
    hello = n.hello()
  except Exception:
    n.disconnect()
    raise
  nano = n
  state["nano"] = port
  note(f"Nano connected: {port} ({hello})")


def nano_servo(angle):
  nano.servo_write(0, angle)
  state["gripper"] = angle
  if episode:
    episode.grip(angle)


def nano_amps():
  amps = nano.test_gripper_amps()
  if not isinstance(amps, float):
    raise RuntimeError(f"unexpected reply from the Nano: {amps}")
  state["gripper_amps"] = amps


def nano_detach():
  nano.gripper_detach()
  state["gripper"] = None  # servo is limp, its angle is unknown now


# ---------------------------------------------------------------- hot-plug

def drop(kind, why):
  global robot, nano
  dev = robot if kind == "teensy" else nano
  try:
    dev.disconnect()
  except Exception:
    pass
  if kind == "teensy":
    robot = None
    forget_calibration()
    state.update(teensy=None, joints=None, pose=None, calibrated=False, cal=[False] * 9)
  else:
    nano = None
    state.update(nano=None, gripper=None)
  note(f"{'Teensy' if kind == 'teensy' else 'Nano'} disconnected: {why}", "warn")


async def watch_ports():
  loop = asyncio.get_running_loop()
  while True:
    ports = list_ports.comports()
    teensy = next((p.device for p in ports if p.vid == TEENSY_VID), None)
    nanop = next((p.device for p in ports if p.vid in NANO_VIDS), None)
    for kind, found, ex, connect in (("teensy", teensy, robot_exec, teensy_connect),
                                     ("nano", nanop, nano_exec, nano_connect)):
      cur = state[kind]
      if cur and cur != found:
        await loop.run_in_executor(ex, drop, kind, "port disappeared")
      elif found and not cur and not state.get(f"_{kind}_failed") == found:
        try:
          await loop.run_in_executor(ex, connect, found)
          state.pop(f"_{kind}_failed", None)
        except Exception as e:
          state[f"_{kind}_failed"] = found  # don't retry every second; retried after replug
          note(f"Could not connect to {found}: {e}", "error")
    if robot and not state["busy"]:
      try:
        store_calibration(teensy_usb)
      except OSError as e:
        note(f"Calibration not saved: {e}", "error")
    for kind in ("teensy", "nano"):
      if state.get(f"_{kind}_failed") and state[f"_{kind}_failed"] not in (teensy, nanop):
        state.pop(f"_{kind}_failed")
    await asyncio.sleep(1)


# ---------------------------------------------------------------- cameras

async def camera_names():
  proc = await asyncio.create_subprocess_exec("system_profiler", "SPCameraDataType", "-json",
                                              stdout=asyncio.subprocess.PIPE)
  out, _ = await proc.communicate()
  return [c["_name"] for c in json.loads(out).get("SPCameraDataType", [])]


async def camera_list(_):
  return web.json_response(await camera_names(), headers={"Cache-Control": "no-store"})


class Camera:
  """One ffmpeg per camera, shared by its viewers and stopped with the last one.

  ffmpeg opens the camera by name: OpenCV indexes change on replug and go stale in a running process.
  """

  def __init__(self, name):
    self.name, self.jpeg, self.viewers = name, None, 0
    self.listeners = set()  # called with every frame, not just the latest: the recorder needs them all
    self.task = asyncio.create_task(self._run())

  async def _run(self):
    while True:  # until the last viewer leaves: a replugged camera resumes by itself
      await self._grab()
      await asyncio.sleep(1)

  async def _grab(self):
    proc = await asyncio.create_subprocess_exec(
      "ffmpeg", "-loglevel", "error", "-nostdin", "-f", "avfoundation", "-framerate", "30", "-pixel_format", "uyvy422",
      "-drop_late_frames", "true", "-i", f"{self.name}:none", "-fps_mode", "passthrough", "-f", "mjpeg", "-q:v", "5", "-", stdout=asyncio.subprocess.PIPE)
    try:
      buf = b""
      while chunk := await asyncio.wait_for(proc.stdout.read(1 << 18), 5):  # a hung camera counts as gone
        buf += chunk
        *frames, buf = buf.split(b"\xff\xd9")  # JPEG end marker
        for frame in frames:
          self.jpeg = frame + b"\xff\xd9"
          for listener in list(self.listeners):
            listener(self.jpeg)
    except asyncio.TimeoutError:
      pass
    finally:
      self.jpeg = None
      if proc.returncode is None:
        proc.kill()
      await proc.wait()


cameras = {}


def camera_open(name):
  """The shared stream of a camera, started for its first user; give it back with camera_close."""
  cam = cameras.get(name)
  if not cam:
    cam = cameras[name] = Camera(name)
  cam.viewers += 1
  return cam


def camera_close(cam):
  cam.viewers -= 1
  if not cam.viewers:
    cam.task.cancel()
    if cameras.get(cam.name) is cam:
      del cameras[cam.name]


async def first_frame(cam, wait=10):
  for _ in range(wait * 10):
    if cam.jpeg:
      return cam.jpeg
    await asyncio.sleep(0.1)


async def camera_stream(request):
  name = request.match_info["name"]
  if name not in await camera_names():
    raise web.HTTPNotFound()
  cam = camera_open(name)
  try:
    if not await first_frame(cam):
      raise web.HTTPServiceUnavailable(text="camera unavailable")
    resp = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame",
                                       "Cache-Control": "no-cache"})
    await resp.prepare(request)
    last, seen = None, time.monotonic()
    while time.monotonic() - seen < 30:  # a viewer that left is only noticed on write
      if cam.jpeg and cam.jpeg is not last:
        last, seen = cam.jpeg, time.monotonic()
        await resp.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + last + b"\r\n")
      await asyncio.sleep(1 / 30)
    return resp
  except ConnectionResetError:
    return web.Response()  # the viewer left
  finally:
    camera_close(cam)


# ---------------------------------------------------------------- demonstrations (recorder.py)

async def record_start(dataset, task, names):
  global episode
  if episode:
    raise ValueError("already recording")
  recorder.folder(dataset)  # rejects a bad name before anything starts
  if not (isinstance(names, list) and len(names) == 2 and all(isinstance(n, str) for n in names) and names[0] != names[1]):
    raise ValueError("choose two different cameras")
  if not state["joints"] or not state["calibrated"]:
    raise ValueError("the arm is not calibrated")
  if recorder.free() < recorder.MIN_FREE:
    raise ValueError("less than 2 GB of disk space left")
  found = await camera_names()
  if missing := [n for n in names if n not in found]:
    raise ValueError(f"camera not found: {', '.join(missing)}")
  cams = {f"cam{i}": camera_open(n) for i, n in enumerate(names, 1)}
  try:
    for cam in cams.values():
      jpeg = await first_frame(cam, 5)
      if not jpeg:
        raise ValueError(f"{cam.name}: no frames")
      if recorder.dark(jpeg):
        raise ValueError(f"{cam.name}: black frame")
    cfg = load_cfg()
    meta = {"task": str(task or "").strip()[:200], "started": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "cameras": {r: {"name": c.name} for r, c in cams.items()}, "image_height": recorder.HEIGHT,
            "joint_units": "rad", "limits_deg": limits(cfg), "zeros": zeros(),
            "grip_deg": [int(cfg.get(k, CONFIG_DEFAULTS[k])) for k in ("GripperClosed", "GripperOpen")],
            "teleop": {k: getattr(teleop, k) for k in ("SPEED", "ACCEL", "GAIN", "TURN_SPEED", "TURN_ACCEL",
                                                       "CUTOFF", "BETA", "TURN_BETA")} | {"SEGMENT": SEGMENT, "AHEAD": AHEAD}}
    ep = recorder.start(dataset, meta, cams)
  except Exception:
    for cam in cams.values():
      camera_close(cam)
    raise
  ep.joints(state["joints"])  # telemetry comes only while the arm streams: the starting pose must be in the file
  ep.grip(state["gripper"])
  for role, cam in cams.items():
    listener = lambda jpeg, role=role: ep.frame(role, jpeg)  # noqa: E731
    cam.listeners.add(listener)
    rec_cams[role] = (cam, listener)
  episode = ep
  note(f"Recording: {dataset}/{ep.name} started")


async def record_stop():
  global episode
  ep, episode = episode, None
  if not ep:
    return
  for cam, listener in rec_cams.values():
    cam.listeners.discard(listener)
    camera_close(cam)
  rec_cams.clear()
  summary = await asyncio.get_running_loop().run_in_executor(None, ep.stop)
  frames = ", ".join(f"{c['frames']}" + (f" ({c['dropped']} dropped)" if c["dropped"] else "") for c in summary["cameras"].values())
  note(f"Recording: {ep.dataset}/{ep.name}: {summary['duration']:.0f} s, joint samples: {summary['joint_events']}, frames: {frames}")


async def datasets_list(_):
  return web.json_response({"datasets": recorder.datasets(), "free": recorder.free()}, headers={"Cache-Control": "no-store"})


async def dataset_episodes(request):
  try:
    data = recorder.index(request.match_info["name"])
  except ValueError:
    raise web.HTTPBadRequest()
  return web.json_response(data, headers={"Cache-Control": "no-store"})


# ---------------------------------------------------------------- the trained policy (train/act_worker.py)

TRAIN = Path(__file__).resolve().parents[1] / "train"
REFERENCE = TRAIN / "reference_top.jpg"  # the top camera as recorded (arm at Home): LaunchPage lays it over the live one


async def reference_top(_):
  if not REFERENCE.exists():
    raise web.HTTPNotFound()
  return web.FileResponse(REFERENCE)

MODEL = "act_ar4_goal_off"  # the default of the Launch page's choice: wrist camera only (goal_model()); act_ar4_blind,
# act_ar4: top and wrist cameras, act_ar4 also with the target pixel in its state


def models():
  """The trained models the Launch page offers: train/<name>/pretrained_model, newest first."""
  found = [d for d in TRAIN.glob("*/pretrained_model") if (d / "model.safetensors").exists()]
  return [d.parent.name for d in sorted(found, key=lambda d: (d / "model.safetensors").stat().st_mtime, reverse=True)]


def goal_model(name):
  """Trained with --goal (train/to_lerobot.py): the wrist camera only, the target clicked on its frame at Home."""
  cfg = json.loads((TRAIN / name / "pretrained_model" / "config.json").read_text())
  return "observation.images.goal" in cfg["input_features"]


async def models_list(_):
  names = models()
  return web.json_response({"models": names, "goal": [m for m in names if goal_model(m)], "default": MODEL},
                           headers={"Cache-Control": "no-store"})
POLICY_FPS = 30  # the dataset's: one action per frame
LEAD = 0.1  # s: an action is where the arm should be this much later (train/to_lerobot.py: LEAD)
POLICY_TIME = 120  # s: a run that has not finished by then is stopped
DONE = 0.5  # the plan's 8th value now (a model trained with --done) above this: the cube is in the box, the run ends
DONE_TOL, DONE_HOLD = 2.0, 1.0  # deg off Home, s there: back on the base after letting go, the piece is over
THERE, GONE = 0.5, 0.2  # yellow share of the outline: the cube is there to take / was taken
GRIP_STEP = 2  # deg of gripper change worth a servo command
SETTLE = 0.3  # s after a plan's last point before the next look: the arm stops, the cameras show it standing
STOP_AND_GO = True  # True: drive REPLAN s of a plan, stand, look again. False: replan on the move, every REPLAN s
REPLAN = 1.0  # s of a plan driven before the next look: replanning at ~20/s on the move jerked the arm over a cube
EASE = 0.4  # s: STOP_AND_GO's speed goes 0 -> plan's -> 0 over this at each end of a piece, along the same path
ENSEMBLE = True  # True: ACT's temporal ensembling (a plan every frame, overlapping chunks averaged), over STOP_AND_GO
ENSEMBLE_M = 0.01  # per frame: the ACT paper's weights exp(-m * i), i counted from the oldest plan, the oldest weighs most
ENSEMBLE_AHEAD = 1.0  # s of the averaged plan handed to Follow each time; a new one comes every ~50 ms


def ensemble(chunks, times, lead):
  """ACT's temporal ensembling: [(frame-0 time, chunk)] -> the weighted mean of every chunk's action due at each time
  (an action i is due at frame-0 + i / fps + lead), only times some chunk covers."""
  out, s0 = [], chunks[0][0]
  at = lambda c, x: [a + (b - a) * (x - int(x)) for a, b in zip(c[int(x)], c[min(int(x) + 1, len(c) - 1)])]  # noqa: E731
  for t in times:  # between a chunk's frames linearly: rounding to one stepped the target by a frame's move, the arm jerked
    got = [(math.exp(-ENSEMBLE_M * (s - s0) * POLICY_FPS), at(c, x)) for s, c in chunks
           if 0 <= (x := (t - s - lead) * POLICY_FPS) <= len(c) - 1]
    if got:
      w = sum(g[0] for g in got)
      out.append((t, [sum(g[0] * g[1][j] for g in got) / w for j in range(len(got[0][1]))]))
  return out


_e = ensemble([(0.0, [[0.0], [1.0], [2.0]]), (1 / POLICY_FPS, [[3.0], [5.0]])], [0.0, 1 / POLICY_FPS, 2 / POLICY_FPS], 0.0)
assert _e[0] == (0.0, [0.0]) and abs(_e[1][1][0] - (1 + 3 * math.exp(-ENSEMBLE_M)) / (1 + math.exp(-ENSEMBLE_M))) < 1e-9
_h = ensemble([(0.0, [[0.0], [2.0]])], [0.5 / POLICY_FPS], 0.0)
assert _h == [(0.5 / POLICY_FPS, [1.0])], _h
assert len(_e) == 3 and abs(_e[2][1][0] - (2 + 5 * math.exp(-ENSEMBLE_M)) / (1 + math.exp(-ENSEMBLE_M))) < 1e-9


def ease(tau, end, r=EASE):
  """The real time (s from the start) at which a piece of a plan end s long reaches its time tau: the speed rises
  linearly from 0 over r and falls to 0 over the last r, so the piece takes end + r and starts and stops without a jolt."""
  r = min(r, end)
  if tau < r / 2:
    return math.sqrt(2 * r * tau)
  if tau > end - r / 2:
    return end + r - math.sqrt(2 * r * max(0.0, end - tau))
  return tau + r / 2


assert [round(ease(t, 1.1, 0.4), 3) for t in (0, 0.2, 0.55, 0.9, 1.1)] == [0, 0.4, 0.75, 1.1, 1.5]
BLEND = 5  # frames: a new plan's first ones are faded in from the plan being driven, so the join does not jerk
policy_exec = ThreadPoolExecutor(1)  # the worker's pipe, one request at a time


class Worker:
  """train/act_worker.py in train/venv (LeRobot and torch stay out of the console's venv), started once, kept loaded."""

  def __init__(self):
    self.proc, self.model = None, None

  def call(self, msg, model=None):
    """model: the train/ folder to load; another than the loaded one restarts the process."""
    if model and model != self.model and self.proc and self.proc.poll() is None:
      self.proc.kill()
      self.proc.wait()
    self.model = model or self.model
    if not self.proc or self.proc.poll() is not None:
      self.proc = subprocess.Popen([str(TRAIN / "venv" / "bin" / "python"), "act_worker.py",
                                    str(TRAIN / self.model / "pretrained_model")], cwd=TRAIN,
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)  # its stderr: the console's
      self._read()  # {"ready": device} once the model is loaded
    self.proc.stdin.write(json.dumps(msg) + "\n")
    self.proc.stdin.flush()
    return self._read()

  def _read(self):
    # shortcut: a hung worker blocks here forever; Stop still halts the arm, restart the console to recover
    line = self.proc.stdout.readline()
    if not line:
      raise RuntimeError("the model process exited, see the console output")
    return json.loads(line)


worker = Worker()


goal_frame = []  # the wrist frame (jpeg b64) the goal target was clicked on: kept out of state, which is broadcast


async def policy_goal(_):
  """The goal frame the Launch page shows with the target outlined (it draws the outline itself)."""
  if not goal_frame:
    raise web.HTTPNotFound()
  return web.Response(body=base64.b64decode(goal_frame[0]), content_type="image/jpeg", headers={"Cache-Control": "no-store"})


async def policy_pick(name, x, y, goal=False):
  """The cube clicked on the top camera becomes the target: its outline and centre, as segments.py made them.
  goal: clicked on the wrist camera with the arm at Home; that frame is kept as the goal image (goal_model())."""
  pol = state["policy"]
  if pol["running"]:
    raise ValueError("a policy is already running")
  if name not in await camera_names():
    raise ValueError(f"camera not found: {name}")
  if goal and (state["joints"] is None or max(abs(q - h) for q, h in zip(state["joints"], HOME)) > DONE_TOL):
    raise ValueError("a wrist camera target is picked from Home: send the arm Home first")
  cam = camera_open(name)
  try:
    jpeg = await first_frame(cam, 5)
  finally:
    camera_close(cam)
  if not jpeg:
    raise ValueError(f"{name}: no frames")
  img = cv2.imdecode(np.frombuffer(recorder.shrink(jpeg), np.uint8), cv2.IMREAD_COLOR)
  hit = (segments.cube_at(img, float(x), float(y), mask=segments.bright, area=segments.WRIST_AREA) if goal
         else segments.cube_at(img, float(x), float(y)))
  if not hit:
    raise ValueError("no cube here: click a cube" if goal else "no cube here: click on the yellow")
  goal_frame[:] = [base64.b64encode(recorder.shrink(jpeg)).decode()] if goal else []
  pol.update(target={"cam": name, "outline": hit[0], "pixel": hit[1], "goal": goal}, reason=None)


def target_yellow(cam):
  """How much of the target's outline is yellow on the camera now (segments.covered)."""
  img = cv2.imdecode(np.frombuffer(recorder.shrink(cam.jpeg), np.uint8), cv2.IMREAD_COLOR)
  return segments.covered(img, state["policy"]["target"]["outline"])


def frame64(cam):
  return base64.b64encode(recorder.shrink(cam.jpeg)).decode() if cam.jpeg else None


async def policy_run(top, wrist, model):
  """Home, then the policy drives until the arm is back on the base after letting go of the cube."""
  global grip_target, grip_task
  pol = state["policy"]
  if pol["running"]:
    raise ValueError("a policy is already running")
  if why := refusal() or (session and "phone sync is running"):
    raise ValueError(why)
  if not nano:
    raise ValueError("Nano not connected")
  if model not in models():
    raise ValueError(f"model not found: train/{model}")
  goal = goal_model(model)
  if not pol["target"] or pol["target"]["cam"] != (wrist if goal else top) or bool(pol["target"].get("goal")) != goal:
    raise ValueError("pick a cube in the wrist camera view first (arm at Home)" if goal else "pick a cube in the top camera view first")
  if top == wrist and not goal:
    raise ValueError("choose two different cameras")
  cams = {"wrist": camera_open(wrist)} if goal else {"top": camera_open(top), "wrist": camera_open(wrist)}
  loop = asyncio.get_running_loop()
  pol.update(running=True, reason=None, t=0.0, phase="loading the model")
  try:
    for cam in cams.values():
      if not await first_frame(cam, 5):
        raise ValueError(f"{cam.name}: no frames")
    if not goal and target_yellow(cams["top"]) < THERE:
      raise ValueError("the cube is no longer there: pick one again")
    look = {"goal": goal_frame[0]} if goal else {"top": frame64(cams["top"])}
    reply = await loop.run_in_executor(policy_exec, worker.call, {"op": "reset", "outline": pol["target"]["outline"], **look}, model)
    if "error" in reply:
      raise ValueError(reply["error"])
    note(f"Model {model}; " + ("goal photo taken by the wrist camera at Home" if goal else f"top camera vs. the recording: {reply['align']}"))
    if not pol["running"]:  # stopped while the model loaded
      raise ValueError("stopped")
    cfg = load_cfg()
    opened = int(cfg.get("GripperOpen") or CONFIG_DEFAULTS["GripperOpen"])
    lo, hi = sorted((int(cfg.get("GripperClosed", CONFIG_DEFAULTS["GripperClosed"])), opened))
    if state["gripper"] != opened:
      await run_job("Open gripper", nano_exec, nano_servo, opened)

    pol["phase"] = "going Home"  # every demonstration started there
    points = teleop.trajectory(state["joints"], HOME, limits(cfg), SEGMENT)
    why = []
    if points and not await run_job("Go Home", robot_exec, lambda: why.append(teensy_stream(teleop.Playback(points), lambda: pol["running"]))):
      raise ValueError(log[-1]["msg"])  # run_job has just logged the error
    if not pol["running"]:
      raise ValueError("stopped")
    if why and why[0]:
      raise ValueError(why[0])

    pol["phase"] = "running"
    run = teleop.Follow(state["joints"], limits(cfg), lambda: time.monotonic() + AHEAD)  # the queued segment ends then
    why = []
    job = asyncio.create_task(run_job("Policy", robot_exec, lambda: why.append(teensy_stream(run, lambda: pol["running"]))))
    t0, closed, home_since, grips, until, pending, plans, seen = time.monotonic(), False, None, [], 0.0, None, 0, -math.inf
    stop, chunks, go = STOP_AND_GO and not ENSEMBLE, [], None
    while not job.done():
      tick = time.monotonic()
      pol["t"] = round(tick - t0, 1)
      if state["joints"] is None:  # the Teensy was dropped (an E-stop): the job is ending with its error
        break
      grip = state["gripper"] if state["gripper"] is not None else opened
      if pending and pending.done():
        plan, plans = pending.result()["actions"], plans + 1
        if len(plan[0]) > 7 and plan[0][7] > DONE:  # the model's own "done" (trained with to_lerobot.py --done)
          run.finish("done: the model finished")
          plan = []  # nothing more driven: the arm stands where it last looked
        if stop:
          plan = plan[:round(REPLAN * POLICY_FPS)]
        if not plan:
          pass  # done: run.ending stops new looks; the stream ends, the job with it
        elif ENSEMBLE:  # frame 0 is when the frames were taken; chunks wholly in the past are dropped
          chunks = [c for c in chunks if c[0] + len(c[1]) / POLICY_FPS > tick] + [(seen, plan)]
          ts = [tick + i / POLICY_FPS for i in range(round(ENSEMBLE_AHEAD * POLICY_FPS))]
          go = go or (tick, list(state["joints"]))  # the first plan: from where the arm stands, eased in over EASE
          ramp = lambda t: min(1.0, max(0.0, (t - go[0]) / EASE)) ** 2 * (3 - 2 * min(1.0, max(0.0, (t - go[0]) / EASE)))  # noqa: E731
          run.plan = [(t, [a + ramp(t) * (b - a) for a, b in zip(go[1], q[:6])]) for t, q in ensemble(chunks, ts, LEAD)] or run.plan
          grips = [(t, q[6]) for t, q in ensemble(chunks, ts, 0.0)]  # averaged too, as in the ACT paper; no LEAD
        elif stop or not run.plan:  # the arm stands: the plan starts with the next queued segment, from where it is
          start = time.monotonic() + AHEAD
          taus = [0.0] + [i / POLICY_FPS + LEAD for i in range(len(plan))]
          run.plan = [(start + ease(t, taus[-1]), q) for t, q in zip(taus, [list(state["joints"])] + [q[:6] for q in plan])]
          grips = [(start + ease(i / POLICY_FPS, taus[-1]), q[6]) for i, q in enumerate(plan)]
        else:  # the arm moved on while the model thought: the plan's frame 0 is when its frames were taken
          start, old = seen, run.plan
          ot = [p[0] for p in old]
          was = lambda t, k: float(np.interp(t, ot, [p[1][k] for p in old]))  # noqa: E731
          run.plan = [(t, [w * a + (1 - w) * was(t, k) for k, a in enumerate(q[:6])])
                      for i, q in enumerate(plan) for t, w in [(start + i / POLICY_FPS + LEAD, min(1.0, (i + 1) / BLEND))]]
          grips = [(start + i / POLICY_FPS, q[6]) for i, q in enumerate(plan)]  # the gripper command of each frame, no LEAD
        until, pending = (run.plan[-1][0] if run.plan else tick) + SETTLE, None  # no plan yet: "done" on the first look
      if pending is None and not run.ending and tick >= (until if stop else seen + (1 / POLICY_FPS if ENSEMBLE else REPLAN)):  # look again, plan again
        shots = {k: frame64(c) for k, c in cams.items()}
        if not all(shots.values()):
          run.finish("no camera frames")
          break
        seen = time.monotonic()
        pending = loop.run_in_executor(policy_exec, worker.call, {"op": "plan", "state": state["joints"] + [grip] + pol["target"]["pixel"], **shots})
      due = [v for t, v in grips if t <= tick]
      g = max(lo, min(hi, round(due[-1]))) if due else grip
      if abs(g - grip) >= GRIP_STEP and not state["stopped"]:
        grip_target = g
        if not grip_task or grip_task.done():
          grip_task = asyncio.create_task(grip_loop())
      closed |= g < opened - 2 * GRIP_STEP
      home = closed and g >= opened - GRIP_STEP and max(abs(q - h) for q, h in zip(state["joints"], HOME)) < DONE_TOL
      home_since = (home_since or tick) if home else None
      if home_since and tick - home_since > DONE_HOLD:
        run.finish("done: cube released, arm at Home")
      elif tick - t0 > POLICY_TIME:
        run.finish(f"did not finish within {POLICY_TIME} s")
      await asyncio.sleep(0.005)  # a plan back is picked up within 5 ms
    if pending:  # a plan still in flight: its thread finishes the pipe's reply either way, the plan is not wanted
      pending.cancel()
    if not await job:
      raise ValueError(log[-1]["msg"].removeprefix("Policy: "))
    if not pol["running"]:
      raise ValueError("stopped")
    # the run ended by itself (done, or out of time): back on the base. Not after Stop or an error: the arm stays put
    await asyncio.sleep(0.5)  # the fingers open all the way before the arm leaves the box
    pol["phase"] = "going Home"
    points = teleop.trajectory(state["joints"], HOME, limits(cfg), SEGMENT)
    back = []
    if points and not await run_job("Go Home", robot_exec, lambda: back.append(teensy_stream(teleop.Playback(points), lambda: pol["running"]))):
      raise ValueError(log[-1]["msg"])
    if not pol["running"]:
      raise ValueError("stopped")
    if back and back[0]:
      raise ValueError(back[0])
    await asyncio.sleep(0.5)  # a fresh frame with the arm standing on the base
    if goal:  # no top camera to see the cube gone: a new pick from Home takes a fresh goal frame anyway
      pol.update(target=None, reason=why[0] if why and why[0] else "finished")
      note(f"Policy: {pol['reason']}; {plans} plans in {pol['t']} s")
      return
    left = target_yellow(cams["top"])
    if left <= GONE:
      pol.update(target=None, reason=f"{why[0] if why and why[0] else 'finished'}; the cube is gone from its spot, so it was picked up")
    else:
      pol["reason"] = f"{why[0] if why and why[0] else 'finished'}; the cube is still there ({left:.0%} of the outline is yellow)"
    note(f"Policy: {pol['reason']}; {plans} plans in {pol['t']} s", "info" if left <= GONE else "warn")
  finally:  # also when the worker died mid-run: not running halts the stream, the arm stops where it is
    pol.update(running=False, phase=None)
    for cam in cams.values():
      camera_close(cam)


async def policy_handle(op, msg):
  try:
    if op == "policy_pick":
      await policy_pick(str(msg.get("cam") or ""), msg.get("x"), msg.get("y"), bool(msg.get("goal")))
    elif op == "policy_run":
      await policy_run(str(msg.get("top") or ""), str(msg.get("wrist") or ""), str(msg.get("model") or MODEL))
    else:
      state["policy"]["running"] = False  # teensy_stream's alive(): the arm halts at once
  except Exception as e:  # a task of its own: anything not caught here would vanish unseen
    state["policy"]["reason"] = str(e)
    note(f"Policy: {e}", "error")


# ---------------------------------------------------------------- websocket

async def run_job(label, ex, fn, *args):
  """Run one blocking board call; one job at a time per board."""
  if state["busy"]:
    note(f"Busy: {state['busy']}", "warn")
    return
  cal_cancel.clear()
  state["busy"] = label
  if ex is robot_exec:
    forget_calibration()
  try:
    await asyncio.get_running_loop().run_in_executor(ex, fn, *args)
    return True
  except Exception as e:
    note(f"{label}: {e}", "error")
    # a serial error means the board is gone; the port watcher reconnects it after replug
    if "Errno" in str(e) or "device" in str(e).lower():
      await asyncio.get_running_loop().run_in_executor(ex, drop, "teensy" if ex is robot_exec else "nano", str(e))
  finally:
    state["busy"] = None


MOTION = ("jog", "move", "home", "calibrate", "calibrate_joint", "force_position", "zero_axis", "gripper")
NANO_OPS = ("gripper", "gripper_amps", "gripper_detach")
HOME = [0, 0, 0, 0, 45, 0]  # where "Home" drives; the calibration zero (force_position "home") stays all 0


async def handle(msg):
  op = msg.get("op")
  if op == "estop":
    # software lockout only: the firmware can't abort a move already running, the hardware E-stop can
    state["stopped"] = bool(msg.get("on"))
    if state["stopped"]:
      cal_cancel.set()
    return note("STOP: new motion commands are blocked" if state["stopped"] else "STOP released", "warn")
  if op == "calibrate_cancel":
    cal_cancel.set()
    return note("Canceling calibration", "warn")
  if op == "watch_switches":
    state["watch_switches"] = bool(msg.get("on"))
    state["switches"] = None
    return
  if op in ("rec_start", "rec_stop", "rec_mark", "rec_delete"):
    dataset, ep = str(msg.get("dataset") or ""), str(msg.get("episode") or "")
    try:
      if op == "rec_start":
        await record_start(dataset, msg.get("task"), msg.get("cams"))
      elif op == "rec_stop":
        await record_stop()
      elif op == "rec_mark":
        success = msg.get("success")
        recorder.mark(dataset, ep, success if isinstance(success, bool) else None)
      elif episode and (episode.dataset, episode.name) == (dataset, ep):
        raise ValueError("this episode is being recorded")
      else:
        recorder.delete(dataset, ep)
        note(f"Recording: {dataset}/{ep} deleted", "warn")
    except (ValueError, OSError) as e:
      note(f"Recording: {e}", "error")
    return
  if op in ("policy_pick", "policy_run", "policy_stop"):
    return await policy_handle(op, msg)
  if op == "remote_enable":
    return await enable_remote(bool(msg.get("on")))
  if op == "remote_move":
    end_session("mode changed")
    state["remote"]["dry"] = not (msg.get("on") and state["remote"]["enabled"])
    return note("Phone: " + ("dry run" if state["remote"]["dry"] else "MOTION ENABLED"), "warn")
  if op == "teleop_floor":
    if not state["joints"] or not all(state["cal"][:6]):
      return note("Floor: calibrate the axes first", "warn")
    floor = {"z": teleop.cart(state["joints"])[1], "tilt": teleop.tool_tilt(state["joints"])}
    FLOOR.write_text(json.dumps(floor))
    return note(f"Phone floor saved: {floor['z']:.0f} mm (the phone cannot lower the arm below it)")
  if op == "teleop_lock":
    j = msg.get("joint")
    if j not in (4, 5, 6):
      return note(f"Lock: no such wrist axis: {j}", "error")
    state["teleop_lock"][j - 4] = bool(msg.get("on"))
    LOCK_FILE.write_text(json.dumps(state["teleop_lock"]))  # kept across restarts
    if session:  # at once, also in the middle of a synchronisation
      session.locked = {i for i, on in enumerate(state["teleop_lock"]) if on}
    return note(f"Phone: J{j} " + ("locked" if state["teleop_lock"][j - 4] else "unlocked"))
  if op == "encoder_sync":
    state["encoder_sync"] = bool(msg.get("on"))
    return note("Encoder position " + ("on" if state["encoder_sync"] else "off: angles come from the commanded steps"))
  if op == "reconnect":
    state.pop("_teensy_failed", None)
    state.pop("_nano_failed", None)
    return note("Looking for the Teensy and Nano again")
  if op in MOTION and state["stopped"]:
    return note("STOP is on: release it to move the robot", "warn")
  if op in ("jog", "move", "home", "calibrate", "calibrate_joint", "force_position", "zero_axis", "correct_position") and not robot:
    return note("Teensy not connected", "warn")
  if op in NANO_OPS and not nano:
    return note("Nano not connected", "warn")

  if op == "jog":
    j = int(msg["joint"])
    lo, hi = limits(load_cfg())[j - 1]
    target = list(state["joints"])
    cur = target[j - 1]
    # already outside: may only come back, by the asked step rather than in one jump to the limit
    target[j - 1] = min(max(cur + float(msg["delta"]), min(lo, cur)), max(hi, cur))
    speed = max(1, min(100, int(msg.get("speed", 25))))
    await run_job(f"J{j} → {target[j - 1]:.1f}°", robot_exec, teensy_move, target, speed)
  elif op == "move":  # all axes at once, for programs/; refused rather than clamped, a clamped pose is a different pose
    target = [float(v) for v in msg["joints"]]
    if len(target) != 6:
      return note("move: 6 angles required", "error")
    out = [f"J{i} {v:.1f}°" for i, (v, (lo, hi)) in enumerate(zip(target, limits(load_cfg())), 1) if not lo <= v <= hi]
    if out:
      return note(f"move outside limits: {', '.join(out)}", "warn")
    await run_job(msg.get("label") or "Program", robot_exec, teensy_move, target, max(1, min(100, int(msg.get("speed", 10)))))
  elif op == "home":
    out = [f"J{i}" for i, (h, (lo, hi)) in enumerate(zip(HOME, limits(load_cfg())), 1) if not lo <= h <= hi]
    if out:
      return note(f"Home outside limits: {', '.join(out)}", "warn")
    speed = max(1, min(100, int(msg.get("speed", 25))))
    await run_job("Go Home", robot_exec, teensy_move, HOME, speed)
  elif op == "correct_position":
    before = list(state["joints"] or [])
    if await run_job("Encoder sync", robot_exec, teensy_correct_position):
      diff = ", ".join(f"J{i + 1} {b:+.1f}→{a:+.1f}°" for i, (b, a) in enumerate(zip(before, state["joints"])) if abs(a - b) >= 0.1)
      note(f"Position synced to the encoders: {diff or 'no difference'}")
  elif op == "calibrate":
    cfg = load_cfg()
    s1 = [int(cfg.get(f"J{i}CalStatVal", 0)) for i in range(1, 10)]
    s2 = [int(cfg.get(f"J{i}CalStatVal2", 0)) for i in range(1, 10)]
    s3 = [int(cfg.get(f"J{i}CalStatVal3", 0)) for i in range(1, 10)]
    if await run_job("Calibration", robot_exec, teensy_calibrate, s1, s2, s3):
      state["calibrated"] = True
      state["cal"] = [any(v) for v in zip(state["cal"], s1, s2, s3)]
      note("Calibration complete")
  elif op == "calibrate_joint":
    j = int(msg["joint"])
    if not 1 <= j <= 9:
      return note(f"No axis J{j}", "error")
    axes = [1 if i == j else 0 for i in range(1, 10)]
    if await run_job(f"Calibration J{j}", robot_exec, teensy_calibrate, axes):
      state["cal"][j - 1] = True
      state["calibrated"] = all(state["cal"][:6])  # one axis can complete the set, as after changing one offset
      note(f"J{j} calibrated")
  elif op == "force_position":
    # commissioning only: declares the current pose without moving (like AR4.py Force Cal Home/Rest)
    joints = {"home": [0] * 9, "rest": [0, 0, -89, 0, 0, 0, 0, 0, 0]}.get(msg.get("which"))
    if joints is None:
      return note("force_position: expected home or rest", "error")
    if await run_job("Force position", robot_exec, teensy_set_position, joints):
      state.update(cal=[False] * 9, calibrated=False)  # declared, not measured
      note(f"Calibration forced: {msg['which']} {joints[:6]} — for commissioning only!", "warn")
  elif op == "zero_axis":
    j = int(msg["joint"])
    if j not in (7, 8, 9):
      return note(f"Only J7–J9 can be zeroed, not J{j}", "error")
    if await run_job(f"Zero J{j}", robot_exec, teensy_zero_axis, j):
      note(f"J{j} forced to zero — for commissioning only!", "warn")
  elif op == "save_config":
    try:
      keys = save_config(msg.get("changes") or {})
    except (ValueError, OSError) as e:
      return note(f"Config not saved: {e}", "error")
    note(f"ARconfig.json saved: {', '.join(keys)}")
    for j in sorted({int(m[1]) for k in keys if (m := ZERO_KEY.fullmatch(k))}):
      if state["cal"][j - 1]:
        state["cal"][j - 1] = state["calibrated"] = False
        note(f"J{j}: settings that affect its zero changed, recalibrate the axis", "warn")
    if robot and await run_job("Send parameters", robot_exec, teensy_update_params):
      note("Parameters sent to the Teensy")
  elif op == "gripper":
    angle = max(0, min(GRIP_MAX, int(msg["angle"])))  # firmware clamps to 0–45 too
    await run_job(f"Gripper {angle}°", nano_exec, nano_servo, angle)
  elif op == "gripper_amps":
    if await run_job("Gripper current", nano_exec, nano_amps):
      note(f"Gripper current: {state['gripper_amps']:.2f} A")
  elif op == "gripper_detach":
    if await run_job("Release servo", nano_exec, nano_detach):
      note("Gripper servo released: PWM is off, the gripper can be moved by hand")


async def ws_handler(request):
  ws = web.WebSocketResponse(heartbeat=10)
  await ws.prepare(request)
  clients.add(ws)
  try:
    async for m in ws:
      if m.type != web.WSMsgType.TEXT:  # e.g. ERROR on a heartbeat timeout carries an exception, not JSON
        continue
      try:
        asyncio.create_task(handle(json.loads(m.data)))
      except (ValueError, TypeError) as e:
        note(f"Bad command from the page: {e}", "error")
  finally:
    clients.discard(ws)
  return ws


# ---------------------------------------------------------------- phone remote (ios/DESIGN.md)

REMOTE_PORT = 8771
CODE_FILE = Path(__file__).with_name("remote_code")
FLOOR = Path(__file__).with_name("teleop_floor.json")
LOCK_FILE = Path(__file__).with_name("teleop_lock.json")
MOVE_ERR = 0.4  # deg; more after a step means lost steps
SEGMENT, AHEAD = 0.04, 0.06  # s: length of one streamed move, how much may be queued in the Teensy
session = None  # teleop.Session while synchronised
phone = None  # the one phone in control
grip_target = None
grip_task = None
remote_runner = None
remote_lock = asyncio.Lock()


def remote_code():
  if not CODE_FILE.exists():
    fd = os.open(CODE_FILE, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
      f.write(secrets.token_hex(8))
  return CODE_FILE.read_text().strip()


def end_session(reason):
  global session
  if session:
    session = None
    state["remote"].update(active=False, preview=None, reason=reason)
    note(f"Phone: sync ended: {reason}", "warn")


def refusal():
  if not robot or not state["joints"]:
    return "Teensy not connected"
  if state["stopped"]:
    return "STOP is on"
  if not all(state["cal"][:6]):
    return "the axes are not calibrated"
  if state["busy"]:
    return f"busy: {state['busy']}"


def stream_lines(r, until=None, timeout=0.0):
  """Read what the Teensy has sent; with until, wait for that line. Every E-stop and error reply raises."""
  end = time.monotonic() + timeout
  while r.serial_connection.in_waiting or until:
    line = _line(r) if r.serial_connection.in_waiting else ""
    if line and not r._handle_telemetry(line):
      if '"flag":"EB' in line or '"msg":"error"' in line:
        _apply_reply(line)  # raises
      if until and until(line):
        return line
    if until and time.monotonic() > end:
      raise TimeoutError("the Teensy is not responding during the stream")
    if not line:
      time.sleep(0.002)


class Held:
  """Logs what holds the arm back from the phone, once it lasts: a reason flickering for one step is no news."""

  def __init__(self):
    self.why, self.since, self.said = None, 0.0, False

  def __call__(self, why, moving):
    now = time.monotonic()
    if why != self.why:
      self.why, self.since, self.said = why, now, False
    elif why and not self.said and now - self.since > 0.25:
      self.said = True
      note(f"Phone: {'moving, but held back' if moving else 'not moving'} — {why}", "warn")


def teensy_stream(s, alive):
  """One synchronisation (or a teleop.Playback while alive()) as a firmware stream: short constant-speed moves queued back to back, so the arm never stops
  between them. In a stream the firmware reads `stop` inside the step loop."""
  r, cfg = robot, load_cfg()
  ext, loop_mode = state["pose"][6:9], "".join(str(cfg.get(f"J{i}OpenLoopVal", 0)) for i in range(1, 7))
  r.telemetry_callback = set_joints
  streaming = False
  held = Held()
  try:
    r._drain_pending()
    r.spline_start()
    stream_lines(r, lambda l: l == "SL", 3)
    streaming = True
    done_at = time.monotonic()  # when the moves queued so far will be finished
    while True:
      stream_lines(r)
      now = time.monotonic()
      if state["stopped"] or not alive():  # stop, or the console dropped the session: no deceleration
        break
      if not s.ending:
        try:
          s.check(now)
        except teleop.End as e:
          s.finish(str(e))
      if done_at - now > AHEAD - SEGMENT:
        time.sleep(0.005)
        continue
      joints = s.next(SEGMENT)
      state["remote"]["clamped"] = s.clamped
      held(getattr(s, "why", None), bool(joints))
      if not joints:
        if s.ending:
          break
        time.sleep(0.01)
        continue
      r.send_json({"cmd": "move_joints", "q": 1, "j": [round(v, 4) for v in joints] + ext, "spd": SEGMENT,
                   "spd_type": "seconds", "acc": 10, "dec": 10, "ramp": 10, "loop_mode": loop_mode})  # ramp 10 = constant speed
      stream_lines(r, lambda l: '"ack"' in l, 1)
      done_at = max(done_at, now) + SEGMENT
    halted = state["stopped"] or not alive()
    if halted:
      r.stop()
    else:
      r.send_json({"cmd": "spline_end"})  # ARRobot.spline_end() would consume the reply, an E-stop one included
    _apply_reply(stream_lines(r, _is_reply, 5))
    streaming = False
    if not halted and max(abs(a - b) for a, b in zip(state["joints"], s.j)) > MOVE_ERR:
      raise RuntimeError("an axis did not reach its target and may have lost steps")
    return "STOP is on" if halted else s.reason
  except RuntimeError:
    if robot is r and streaming:  # a rejected move: nothing is lost, unlike after an E-stop, which has dropped the robot
      r.stop()
      end = time.monotonic() + 5
      while '"msg":"robot_pos"' not in (line := _line(r)):
        if time.monotonic() > end:
          raise TimeoutError("the Teensy is not responding during the stream")
      streaming = False
      _apply_reply(line)
    raise
  finally:
    r.telemetry_callback = None
    r.spline_mode = False
    if streaming:  # something failed: halt and drop whatever is queued
      try:
        r.stop()
      except Exception:
        pass
      drop("teensy", "connection reset after the stream")


async def teleop_loop(s):
  if state["remote"]["dry"]:
    held = Held()
    while session is s and not s.ending:
      try:
        s.check(time.monotonic())
        if why := refusal():
          raise teleop.End(why)
      except teleop.End as e:
        return end_session(str(e))
      if joints := s.next(SEGMENT):
        state["remote"]["preview"] = [round(v, 1) for v in joints]
      state["remote"]["clamped"] = s.clamped
      held(s.why, bool(joints))
      await asyncio.sleep(SEGMENT)
    if session is s:
      end_session(s.reason)
    return
  why = []
  if not await run_job("Phone", robot_exec, lambda: why.append(teensy_stream(s, lambda: session is s))):
    why = [log[-1]["msg"]]  # run_job has just logged the error
  if session is s:
    end_session(why[0] or "ended")


async def travel(dest, label):
  if state["remote"]["dry"]:
    return note(f"Phone: {label} — dry run, the arm will not move", "warn")
  try:
    if why := refusal():
      raise teleop.End(why)
    points = teleop.trajectory(state["joints"], dest, limits(load_cfg()), SEGMENT)
    if not points:
      return
    why = []
    if not await run_job(label, robot_exec, lambda: why.append(teensy_stream(teleop.Playback(points), lambda: True))):
      raise teleop.End(log[-1]["msg"])  # run_job has just logged the error
    if why[0]:
      raise teleop.End(why[0])
  except teleop.End as e:
    state["remote"]["reason"] = str(e)
    note(f"Phone: {label} — {e}", "warn")


async def grip_loop():
  """Sends the latest requested angle only; runs beside arm moves, which run_job would refuse."""
  global grip_target
  while grip_target is not None:
    angle, grip_target = grip_target, None
    try:
      await asyncio.get_running_loop().run_in_executor(nano_exec, nano_servo, angle)
    except Exception as e:
      state["remote"]["reason"] = f"gripper: {e}"
      note(f"Phone, gripper: {e}", "error")
      # as in run_job: a serial error means the board is gone (or came back under the same name); the port watcher
      # reconnects it, else every later command would hit the dead handle
      if "Errno" in str(e) or "device" in str(e).lower():
        await asyncio.get_running_loop().run_in_executor(nano_exec, drop, "nano", str(e))
      return
    await asyncio.sleep(0.15)


async def remote_handle(msg):
  global session, grip_target, grip_task
  op, rem = msg.get("op"), state["remote"]
  if op == "stop":
    end_session("STOP from the phone")
    await handle({"op": "estop", "on": True})  # released only on the Mac
  elif op == "begin" and not session:
    rem["reason"] = None
    try:
      if why := refusal():
        raise teleop.End(why)
      floor = json.loads(FLOOR.read_text()) if FLOOR.exists() else None
      session = teleop.Session(state["joints"], limits(load_cfg()), floor, time.monotonic(),
                               [i for i, on in enumerate(state["teleop_lock"]) if on])
    except teleop.End as e:
      rem["reason"] = str(e)
      return
    rem["active"] = True
    note("Phone: sync started" + (" (dry run)" if rem["dry"] else ""))
    asyncio.create_task(teleop_loop(session))
  elif op == "pose" and session:
    try:
      session.pose(msg.get("seq"), msg.get("p"), msg.get("q"), msg.get("scale"), msg.get("facing"), time.monotonic())
    except (teleop.End, TypeError, ValueError) as e:
      session.finish(str(e))
  elif op == "end" and session:
    session.finish("ended from the phone")
  elif op == "grip" and nano and not state["stopped"]:
    cfg = load_cfg()
    lo, hi = sorted(int(cfg.get(k, CONFIG_DEFAULTS[k])) for k in ("GripperClosed", "GripperOpen"))
    grip_target = max(lo, min(hi, int(msg["angle"])))
    if not grip_task or grip_task.done():
      grip_task = asyncio.create_task(grip_loop())
  elif op == "home" and not session:  # the console's own Home (handle): every joint at once, it goes from anywhere
    if state["remote"]["dry"]:
      note("Phone: Home — dry run, the arm will not move", "warn")
    else:
      asyncio.create_task(handle({"op": "home"}))
  elif op == "ready" and not session:
    asyncio.create_task(travel(teleop.READY, "Ready pose"))


def remote_snapshot():
  return {**{k: state[k] for k in ("teensy", "nano", "joints", "busy", "stopped", "gripper", "remote")},
          "calibrated": all(state["cal"][:6]),
          "grip": [int(load_cfg().get(k, CONFIG_DEFAULTS[k])) for k in ("GripperClosed", "GripperOpen")]}


async def remote_ws(request):
  global phone
  given = request.headers.get("Authorization", "").removeprefix("Bearer ")
  if not secrets.compare_digest(given.encode(), remote_code().encode()):
    await asyncio.sleep(1)
    raise web.HTTPUnauthorized()
  if phone:
    raise web.HTTPConflict(text="another phone is already in control")
  ws = phone = web.WebSocketResponse(heartbeat=3, max_msg_size=4096)
  try:
    await ws.prepare(request)
    state["remote"].update(connected=True, reason=None)
    note(f"Phone connected: {request.remote}")

    async def push():
      while True:
        await ws.send_str(json.dumps(remote_snapshot()))
        await asyncio.sleep(0.1)

    pusher = asyncio.create_task(push())
    try:
      async for m in ws:
        if m.type != web.WSMsgType.TEXT:
          continue
        try:
          await remote_handle(json.loads(m.data))
        except (ValueError, TypeError, KeyError, AttributeError) as e:
          note(f"Bad command from the phone: {e}", "error")
    finally:
      pusher.cancel()
  finally:
    if session:
      session.finish("the phone disconnected")
    phone = None
    state["remote"]["connected"] = False
    note("Phone disconnected", "warn")
  return ws


def lan_address():
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    try:
      s.connect(("192.0.2.1", 9))  # sends nothing, only picks the interface
      return s.getsockname()[0]
    except OSError:
      return None


async def enable_remote(on):
  """Open or close the phone port. The console itself stays on localhost: it has no password."""
  global remote_runner
  async with remote_lock:
    if on == bool(remote_runner):
      return
    if on:
      app = web.Application()
      app.router.add_get("/remote", remote_ws)
      runner = web.AppRunner(app, shutdown_timeout=2)
      await runner.setup()
      try:
        await web.TCPSite(runner, "0.0.0.0", REMOTE_PORT).start()
      except OSError as e:
        await runner.cleanup()
        return note(f"Phone: could not open port {REMOTE_PORT}: {e}", "error")
      remote_runner = runner
      state["remote"].update(enabled=True, dry=True, reason=None)
      return note(f"Phone control on: {lan_address()}:{REMOTE_PORT}, dry run")
    end_session("phone control turned off")
    state["remote"].update(enabled=False, dry=True)
    if phone:
      await phone.close()
    runner, remote_runner = remote_runner, None
    await runner.cleanup()
    note("Phone control off, port closed")


async def broadcast():
  while True:
    if clients:
      try:
        cfg = load_cfg()
        lim = limits(cfg)
        config = {k: soft(cfg, k) if "Soft" in k else cfg.get(k, CONFIG_DEFAULTS.get(k)) for k in EDITABLE}
      except Exception:
        lim, config = None, None
      payload = json.dumps({**{k: v for k, v in state.items() if not k.startswith("_")},
                            "limits": lim, "config": config, "log": list(log),
                            "recording": episode.status() if episode else None,
                            "remote_login": {"host": lan_address(), "code": remote_code()} if state["remote"]["enabled"] else None})
      for ws in list(clients):
        try:
          await ws.send_str(payload)
        except Exception:
          clients.discard(ws)
    await asyncio.sleep(0.2)


async def index(_):
  if not (DIST / "index.html").exists():
    return web.Response(text="Frontend not built: cd frontend && npm run build", status=503)
  return web.FileResponse(DIST / "index.html")


ENC_SYNC_PERIOD = 0.5  # s
ENC_DRIFT_WARN = 1.0  # deg moved without a command before it is logged


async def encoder_sync():
  """While idle, replace the commanded-step position with the encoder counts (firmware correct_position)."""
  loop = asyncio.get_running_loop()
  last_warn = 0
  while True:
    await asyncio.sleep(ENC_SYNC_PERIOD)
    if not (robot and state["encoder_sync"] and state["joints"]) or state["busy"]:
      continue
    try:
      # correct_position rewrites all six axes, so an axis without a working encoder would be corrupted
      if any(int(load_cfg().get(f"J{i}OpenLoopVal", 0)) for i in range(1, 7)):
        state["encoder_sync"] = False
        note("Encoder position off: an axis has its encoder disabled (open loop)", "warn")
        continue
      before = list(state["joints"])
      await loop.run_in_executor(robot_exec, teensy_correct_position)
    except Exception as e:
      if robot and ("Errno" in str(e) or "device" in str(e).lower()):
        await loop.run_in_executor(robot_exec, drop, "teensy", str(e))
      continue
    moved = [f"J{i + 1} {a - b:+.1f}°" for i, (b, a) in enumerate(zip(before, state["joints"] or before)) if abs(a - b) >= ENC_DRIFT_WARN]
    if moved and time.time() - last_warn > 5:
      last_warn = time.time()
      note(f"Axes moved without a command (per the encoders): {', '.join(moved)}", "warn")


async def watch_switches():
  """While idle and asked to, poll the limit switch levels; nothing moves."""
  loop = asyncio.get_running_loop()
  while True:
    await asyncio.sleep(0.3)
    if not (robot and state["watch_switches"]) or state["busy"]:
      continue
    try:
      await loop.run_in_executor(robot_exec, teensy_switches)
    except Exception as e:
      state.update(watch_switches=False, switches=None)
      note(f"Reading limit switches: {e}", "error")


async def on_startup(app):
  try:
    lock = json.loads(LOCK_FILE.read_text())
    if isinstance(lock, list) and len(lock) == 3:
      state["teleop_lock"] = [bool(v) for v in lock]
  except (FileNotFoundError, ValueError):
    pass
  app["tasks"] = [asyncio.create_task(watch_ports()), asyncio.create_task(broadcast()),
                  asyncio.create_task(encoder_sync()), asyncio.create_task(watch_switches())]


def main():
  app = web.Application()
  app.router.add_get("/", index)
  app.router.add_get("/ws", ws_handler)
  app.router.add_get("/cams", camera_list)
  app.router.add_get("/cam/{name}", camera_stream)
  app.router.add_get("/reference/top", reference_top)
  app.router.add_get("/models", models_list)
  app.router.add_get("/policy/goal", policy_goal)
  app.router.add_get("/datasets", datasets_list)
  app.router.add_get("/datasets/{name}", dataset_episodes)
  if (DIST / "assets").exists():
    app.router.add_static("/assets", DIST / "assets")
  app.on_startup.append(on_startup)
  app.on_shutdown.append(lambda _: record_stop())  # a closed console still leaves a finished file
  note(f"AR4 Console: http://127.0.0.1:{HTTP_PORT}")
  web.run_app(app, host="127.0.0.1", port=HTTP_PORT, print=None, shutdown_timeout=2)  # open pages would hold it for a minute


if __name__ == "__main__":
  main()
