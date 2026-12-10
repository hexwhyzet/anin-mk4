"""The trained ACT policy as a child process of the console (backend/server.py: Policy), in train/venv beside LeRobot.

  train/venv/bin/python train/act_worker.py train/act_ar4/pretrained_model      (the console starts it itself)
  train/venv/bin/python train/act_worker.py <model> --check datasets/demo_lerobot  (a self-check on recorded frames)

JSON lines on stdin, one reply line each on stdout:
  {"op": "reset", "outline": [[x, y], ...], "top": <jpeg b64>}  the cube to take, its outline on the top camera (0..1);
                                            a new episode. -> {"ok": true, "align": text} or {"error": text}: the top
                                            camera is matched to REFERENCE and every top frame warped to it (align())
  {"op": "plan", "state": [J1..J6, gripper, target_x, target_y], "top": <jpeg b64>, "wrist": <jpeg b64>}
                                            -> {"actions": [[J1..J6, gripper], ...]}: STEPS frames (30 per s) from
                                               now, each where the arm should be LEAD s after that frame
Frames are made as to_lerobot.py made them: HEIGHT px high as recorded, the outline drawn, then the model's size.
A model trained without target_x/y (state of 7) gets the top camera black where to_lerobot.top_off() says, as in training;
the console's 9 numbers are cut to the model's. A goal model (to_lerobot.py --goal) gets no top camera: its reset brings
"goal", the wrist frame at Home (jpeg b64), which is outlined and shown to it all episode. Any model: the gripper may not open with the tip above RELEASE_Z.
The console asks for the next plan as soon as one is back and drives the average of the overlapping ones
(backend/server.py: ENSEMBLE, over STOP_AND_GO and BLEND).
"""
import base64
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.utils import prepare_observation_for_inference

from to_lerobot import OUTLINE, RELEASE_Z, TASK, draw_goal, goal_off, tip_z, top_off

HEIGHT = 480  # backend/recorder.py: HEIGHT, the frames the outline was drawn on
REFERENCE = Path(__file__).parent / "reference_top.jpg"  # the top camera as recorded, HEIGHT px high
MAX_SHIFT, MAX_TURN, MAX_SCALE = 40, 5, 0.07  # px, deg, share: past these the camera is moved too far to fix by warping
RUNS = Path(__file__).parent / "runs"  # every run's model inputs and plans, to see a miss afterwards
EVERY = 0.5  # s between saved frames and plans: stop-and-go saves each, temporal ensembling (a plan a frame) every ~15th
SMOOTH = 1.5  # frames, the Gaussian over each chunk's joints: ACT's steps jitter (~8x the demonstrations' acceleration
# on recorded frames, Core ML and PyTorch alike); 1.5 brings it to theirs, the plan moves by <0.3 deg, no lag (3 tried: worse)
STEPS = 100  # frames of each predicted chunk (100) sent back, all: 3.3 s, the console drives REPLAN s of it; the arm holds its last point if no new plan comes by then


class Act:
  def __init__(self, path):
    self.coreml = None
    ml = Path(path) / "fastact.mlpackage"
    # fastact.py: the same network as Core ML FP16, on the Neural Engine; one older than the weights is of a past training
    if ml.exists() and ml.stat().st_mtime >= (Path(path) / "model.safetensors").stat().st_mtime:
      import coremltools as ct
      self.coreml = ct.models.MLModel(str(ml), compute_units=ct.ComputeUnit.CPU_AND_NE)
      self.device = torch.device("cpu")
    else:
      self.device = torch.device("mps" if torch.backends.mps.is_available() else "cpu")
    self.policy = ACTPolicy.from_pretrained(path).to(self.device).eval()
    self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=path,
                                                   preprocessor_overrides={"device_processor": {"device": str(self.device)}})
    self.size = {k.split(".")[-1]: tuple(f.shape[1:]) for k, f in self.policy.config.input_features.items() if "images" in k}
    self.n = self.policy.config.input_features["observation.state"].shape[0]
    self.blind = self.n == 7 and "top" in self.size  # trained with the top camera blanked by top_off() (to_lerobot.py)
    self.goal = None  # to_lerobot.py --goal: the wrist frame at Home with the target outlined, the same all episode
    self.goal_blank = (Path(path) / "goal_off").exists()  # trained with --goal-off: a marker put beside the weights
    self.goff = False
    self.outline, self.off, self.warp, self.run = None, False, None, None

  def reset(self, outline, top=None, goal=None):
    self.outline, self.off, self.goff = np.float32(outline), False, False
    self.run, self.k, self.saved = RUNS / time.strftime("%Y%m%d-%H%M%S"), 0, -EVERY
    self.run.mkdir(parents=True, exist_ok=True)
    self.size_raw = cv2.imread(str(REFERENCE)).shape[:2] if REFERENCE.exists() else None
    self.warp, self.aligned = align(self.frame(top, "raw")) if top is not None and REFERENCE.exists() else (None, "alignment not checked")
    self.goal = None
    if "goal" in self.size:
      if goal is None:
        raise ValueError("this model takes its target from the wrist camera: click a cube in its view at Home")
      H, W = self.size["goal"]
      g = cv2.resize(draw_goal(self.frame(goal, "raw"), outline), (W, H), interpolation=cv2.INTER_AREA)
      self.goal = cv2.cvtColor(g, cv2.COLOR_BGR2RGB)
    blank = {k: np.zeros((*hw, 3), np.uint8) for k, hw in self.size.items()}
    self.predict({"observation.state": np.zeros(self.n, np.float32), **{f"observation.images.{k}": v for k, v in blank.items()}})
    # ^ the first prediction on MPS takes seconds: made here, not when the arm is waiting for it

  def frame(self, img, key):
    """BGR as recorded -> RGB as trained."""
    h, w = img.shape[:2]
    if h != HEIGHT:
      img = cv2.resize(img, (round(w * HEIGHT / h), HEIGHT), interpolation=cv2.INTER_AREA)
    if key == "raw":
      return img
    if key == "top":
      pts = (self.outline * [img.shape[1], img.shape[0]]).round().astype(np.int32)
      img = cv2.drawContours(img.copy(), [pts], -1, *OUTLINE)
      if self.warp is not None:  # after the outline: it moves with the cube
        img = cv2.warpAffine(img, self.warp, (img.shape[1], img.shape[0]), flags=cv2.INTER_LINEAR)
    H, W = self.size[key]
    if img.shape[:2] != (H, W):
      img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

  @torch.no_grad()
  def predict(self, obs):
    """A chunk of actions [frames, 7] from one observation of numpy arrays (images RGB, HxWx3)."""
    obs = self.pre(prepare_observation_for_inference(dict(obs), self.device, TASK, "ar4"))
    if self.coreml:
      feed = {"obs_state": obs["observation.state"].numpy(), **{k: obs[f"observation.images.{k}"].numpy() for k in self.size}}
      actions = torch.from_numpy(self.coreml.predict(feed)["actions"]).float()
    else:
      actions = self.policy.predict_action_chunk(obs)
    return self.post(actions).squeeze(0).cpu().numpy()

  def plan(self, state, images):
    state = np.float32(state[:self.n])
    if self.n == 9 and self.warp is not None:  # the target pixel (0..1 of the top frame) moved with the warped frame
      h, w = self.size_raw
      state[7:9] = self.warp @ [state[7] * w, state[8] * h, 1] / [w, h]
    obs = {"observation.state": state,
           **{f"observation.images.{k}": self.frame(v, k) for k, v in images.items() if k in self.size}}
    if self.goal is not None:
      self.goff = self.goal_blank and goal_off(state[:6], self.goff)
      obs["observation.images.goal"] = np.zeros_like(self.goal) if self.goff else self.goal
    self.off = self.blind and top_off(state[:6], self.off)
    if self.off:
      obs["observation.images.top"] = np.zeros((*self.size["top"], 3), np.uint8)
    plan = hold_closed(smooth(self.predict(obs))[:STEPS], state[6])
    if self.run and time.monotonic() - self.saved >= EVERY:
      self.saved = time.monotonic()
      for k in self.size:
        cv2.imwrite(str(self.run / f"{self.k:05d}_{k}.jpg"), cv2.cvtColor(obs[f"observation.images.{k}"], cv2.COLOR_RGB2BGR))
      with open(self.run / "plans.jsonl", "a") as f:
        f.write(json.dumps({"i": self.k, "t": time.time(), "state": state.tolist(), "off": bool(self.off), "goal_off": bool(self.goff), "plan": plan.round(2).tolist()}) + "\n")
    self.k += 1
    return plan.tolist()


def smooth(chunk, sigma=SMOOTH):
  """The chunk with its joints (not the gripper) smoothed by a Gaussian of sigma frames, over past and future alike."""
  r = int(3 * sigma)
  k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
  pad = np.pad(chunk[:, :6], ((r, r), (0, 0)), mode="edge")  # the ends held: the first point stays where it was
  out = chunk.copy()
  out[:, :6] = np.stack([np.convolve(pad[:, j], k / k.sum(), "valid") for j in range(6)], 1)
  return out


assert np.allclose(smooth(np.tile(np.arange(7.0), (100, 1)))[:, :6], np.arange(6.0)), "a still chunk must stay still"


def hold_closed(actions, gripper):
  """The plan with every opening of the gripper above RELEASE_Z kept closed (gripper: the command now, deg)."""
  for a in actions:
    if a[6] > gripper + 5 and tip_z(a[:6]) > RELEASE_Z:
      a[6] = gripper
    gripper = a[6]
  return actions


def align(img):
  """The 2x3 shift, turn and scale taking the top camera's frame (HEIGHT px high) onto REFERENCE; ValueError past the limits."""
  ref = cv2.imread(str(REFERENCE))
  if img.shape != ref.shape:
    raise ValueError(f"the top camera frame is {img.shape[1]}x{img.shape[0]}, the recording is {ref.shape[1]}x{ref.shape[0]}")
  orb = cv2.ORB_create(3000)
  (ka, da), (kb, db) = (orb.detectAndCompute(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY), None) for i in (img, ref))
  pairs = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db) if da is not None and db is not None else []
  m, inl = (cv2.estimateAffinePartial2D(np.float32([ka[p.queryIdx].pt for p in pairs]), np.float32([kb[p.trainIdx].pt for p in pairs]),
                                       ransacReprojThreshold=3) if len(pairs) >= 3 else (None, None))
  # RANSAC: cubes and the arm moved since the recording, the table, shelf and bin did not
  if m is None or inl.sum() < 40:
    raise ValueError("top camera: its view does not match the recording, check where it is pointing")
  scale, turn = np.hypot(*m[:, 0]), np.degrees(np.arctan2(m[1, 0], m[0, 0]))
  shift = np.hypot(*(m @ [img.shape[1] / 2, img.shape[0] / 2, 1] - [img.shape[1] / 2, img.shape[0] / 2]))
  if shift > MAX_SHIFT or abs(turn) > MAX_TURN or abs(scale - 1) > MAX_SCALE:
    raise ValueError(f"the top camera is off by {shift:.0f} px, rotated {turn:.1f}°, scale {scale:.2f}: "
                     f"move it closer to its recorded position (compare the views on the Launch page)")
  return m, f"shift {shift:.1f} px, rotation {turn:+.1f}°, scale {scale:.3f}, {int(inl.sum())} matches"


def jpeg(b64):
  return cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), cv2.IMREAD_COLOR)


def serve(act, out):
  say = lambda reply: print(json.dumps(reply), file=out, flush=True)  # noqa: E731
  say({"ready": "coreml" if act.coreml else str(act.device)})
  for line in sys.stdin:
    msg = json.loads(line)
    if msg["op"] == "reset":
      try:
        act.reset(msg["outline"], *(jpeg(msg[k]) if msg.get(k) else None for k in ("top", "goal")))
      except ValueError as e:
        say({"error": str(e)})
        continue
      say({"ok": True, "align": act.aligned})
    else:
      say({"actions": act.plan(msg["state"], {k: jpeg(msg[k]) for k in ("top", "wrist") if msg.get(k)})})


def check(act, root):
  """Plans from recorded frames, each against what the demonstration did over its STEPS frames."""
  from lerobot.datasets import LeRobotDataset
  ds = LeRobotDataset("local/check", root=root, episodes=[0])
  err = []
  for i in range(0, 90, STEPS):
    f = ds[i]
    obs = {"observation.state": f["observation.state"].numpy(),
           **{f"observation.images.{k}": (f[f"observation.images.{k}"].permute(1, 2, 0).numpy() * 255).astype(np.uint8)
              for k in act.size}}  # already outlined and sized: straight in
    plan = act.predict(obs)[:STEPS]
    err += [np.abs(a - ds[i + k]["action"].numpy()) for k, a in enumerate(plan)]
  err = np.array(err)
  print("mean |planned - recorded| per J1..J6, gripper (deg):", err.mean(0).round(2))
  assert err[:, :6].mean() < 3, "the policy does not follow the demonstration"


if __name__ == "__main__":
  out, sys.stdout = sys.stdout, sys.stderr  # stdout is the console's pipe: LeRobot's own prints go to stderr
  act = Act(sys.argv[1])
  if "--check" in sys.argv:
    check(act, sys.argv[sys.argv.index("--check") + 1])
  else:
    serve(act, out)
