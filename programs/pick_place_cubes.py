"""Pick and place: yellow 25 mm cubes from the table into the bin. Wrist camera, taught points, no kinematics.

From ar4-console/ with the console running and all axes calibrated:
  backend/venv/bin/python programs/pick_place_cubes.py look            what the camera sees, no motion
  ... teach observe | bin                                             store the current pose
  ... teach point                                                     one cube: pixel -> grasp and above poses (8+ needed)
  ... plan                                                            where it would go, no motion
  ... run [--count 1] [--speed 10] [--auto]                           asks before every move unless --auto
"""
import argparse
import asyncio
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))
import vision  # noqa: E402
from console import Abort, Console  # noqa: E402

DATA = Path(__file__).with_suffix(".json")
SHOT = Path(__file__).with_name("pick_place_cubes_last.jpg")
MIN_POINTS = 8  # six coefficients plus a margin
MAX_FIT = 1.5  # deg, worst error of a taught point against the fit
MAX_YAW = 6.0  # deg, same for the wrist rotation
CLEAR = 1.9  # a neighbour closer than this many cube sides blocks the fingers


# ---------------------------------------------------------------- model

def features(p):
  x, y = (np.asarray(p, float) - (960, 600)).T / 500
  return np.stack([np.ones_like(x), x, y, x * y, x * x, y * y], axis=-1)


def wrap90(a):
  return (np.asarray(a, float) + 45) % 90 - 45  # a cube looks the same every 90°


class Model:
  """Pixel and angle of a cube seen from the observe pose -> joint angles."""

  def __init__(self, points):
    if len(points) < MIN_POINTS:
      raise Abort(f"{len(points)} points taught, {MIN_POINTS} needed: run teach point")
    self.px = np.array([p["pixel"] for p in points], np.float32)
    A, self.coef = features(self.px), {}
    for name in ("grasp", "above"):
      J = np.array([p[name] for p in points])[:, :5]
      self.coef[name] = np.linalg.lstsq(A, J, rcond=None)[0]
      worst = np.abs(A @ self.coef[name] - J).max()
      if worst > MAX_FIT:
        raise Abort(f"the points do not fit the model: error {worst:.1f}° ({name}), teach them again")
    # tool pointing down: J6 = s * cube angle + k * J1 + c (mod 90); the signs depend on the mounting, so they are fitted
    a = np.array([p["angle"] for p in points])
    j1, j6 = (np.array([p["grasp"][i] for p in points]) for i in (0, 5))
    best = None
    for s in (1, -1):
      for k in (1, -1):
        rest = j6 - s * a - k * j1
        c = np.degrees(np.angle(np.exp(4j * np.radians(rest)).mean())) / 4
        err = np.abs(wrap90(rest - c)).max()
        if best is None or err < best[0]:
          best = (err, s, k, c)
    err, self.s, self.k, self.c = best
    if err > MAX_YAW:
      raise Abort(f"gripper rotation does not match the cube angle: error {err:.1f}°, teach again (fingers parallel to the cube faces)")
    self.hull = cv2.convexHull(self.px)

  def inside(self, pixel):
    return cv2.pointPolygonTest(self.hull, tuple(map(float, pixel)), False) >= 0

  def joints(self, pixel, angle):
    f, out = features([pixel]), {}
    for name, coef in self.coef.items():
      j = (f @ coef)[0]
      out[name] = [*j, float(wrap90(self.s * angle + self.k * j[0] + self.c))]
    # the same wrist angle for both, or the cube would be twisted on the way down
    out["above"][5] = out["grasp"][5]
    return out


def choose(cubes, model, cube_px):
  """Cubes that can be picked: inside the taught area and with room for the fingers."""
  ok = []
  for c in cubes:
    near = min((np.hypot(*np.subtract(c["center"], o["center"])) for o in cubes if o is not c), default=1e9)
    if near >= CLEAR * cube_px and model.inside(c["center"]):
      ok.append((near, c))
  return [c for _, c in sorted(ok, key=lambda v: -v[0])]


# ---------------------------------------------------------------- data

def load():
  return json.loads(DATA.read_text()) if DATA.exists() else {"points": []}


def save(d):
  tmp = DATA.with_suffix(".tmp")
  tmp.write_text(json.dumps(d, indent=1))
  tmp.replace(DATA)


async def check_zeros(con, d):
  if d.get("zeros") not in (None, await con.zeros()):
    raise Abort(f"axis zeros or limits have changed since teaching, so the poses are wrong. Delete {DATA.name} and teach again")


async def ask(text, auto=False):
  if auto:
    return print(text)
  answer = await asyncio.to_thread(input, f"{text} [Enter = yes, n = stop] ")
  if answer.strip():
    raise Abort("stopped by the operator")


# ---------------------------------------------------------------- commands

async def see(con, cube_px=None, strict=True):
  s = await con.fresh()
  if s["gripper"] != int(s["config"]["GripperOpen"]):  # closed fingers hide a third of the table
    if strict:
      raise Abort("the gripper is not open (or its angle is unknown): press Open on the Control page")
    print("warning: the gripper is not open, its fingers hide part of the table")
  img = await con.frame()
  tag = vision.find_tag(img)
  if cube_px is None:
    if tag is None:
      raise Abort("cannot see the box tag: it sets the scale, so the bottom of the box must be clear")
    cube_px = vision.CUBE_MM * vision.px_per_mm(tag)
  cubes = vision.find_cubes(img, cube_px)
  cv2.imwrite(str(SHOT), vision.overlay(img, tag, cubes))
  print(f"cubes: {len(cubes)}, tag: {'yes' if tag is not None else 'no'}, snapshot: {SHOT}")
  return cubes, cube_px


def need(d, *keys):
  missing = [k for k in keys if k not in d]
  if missing:
    raise Abort(f"first run: teach {', '.join(missing)}")


async def goto_observe(con, d, speed, auto=False):
  await ask("Open the gripper and go to the observe pose?", auto)
  await con.grip(True)
  await con.move(d["observe"], speed, "Observe")
  await asyncio.sleep(0.5)  # let the arm stop swaying


async def teach(con, d, what, speed):
  s = await con.ready()
  await check_zeros(con, d)
  d["zeros"] = await con.zeros()
  if what == "observe":
    if d["points"]:
      raise Abort(f"the points were taught from the old observe pose. Delete {DATA.name} to start over")
    _, d["cube_px"] = await see(con)
    d["observe"] = s["joints"]
  elif what == "bin":
    d["bin"] = s["joints"]
  else:
    need(d, "observe")
    await goto_observe(con, d, speed)
    cubes, _ = await see(con, d["cube_px"])
    n = await asyncio.to_thread(input, "Cube number in the snapshot: ")
    if not n.strip().isdigit() or not 1 <= int(n) <= len(cubes):
      raise Abort("no such number")
    c = cubes[int(n) - 1]
    poses = {}
    for name, text in (("above", "Jog the gripper ABOVE the cube (~60 mm), fingers parallel to its faces"),
                       ("grasp", "Lower to grasp height, leave J6 alone and do not move the cube")):
      await asyncio.to_thread(input, f"{text}, then press Enter ")
      poses[name] = (await con.ready())["joints"]
    if abs(poses["above"][5] - poses["grasp"][5]) > 1:
      raise Abort("J6 changed between the poses, point not saved")
    d["points"].append({"pixel": list(map(float, c["center"])), "angle": float(c["angle"]), **poses})
    print(f"points: {len(d['points'])} of {MIN_POINTS}. Raise the gripper before the next one")
  save(d)


async def plan(con, d):
  need(d, "observe", "bin")
  await check_zeros(con, d)
  model, s = Model(d["points"]), await con.fresh()
  if not s["joints"] or max(abs(a - b) for a, b in zip(s["joints"], d["observe"])) > 0.5:
    raise Abort("the arm is not at the observe pose, so the frame cannot be used")
  cubes, px = await see(con, d["cube_px"])
  targets = choose(cubes, model, px)
  print(f"graspable: {len(targets)} of {len(cubes)}")
  jobs = []
  for c in targets:
    j = model.joints(c["center"], c["angle"])
    out = [f"J{i + 1} {v:.1f}" for p in j.values() for i, (v, (lo, hi)) in enumerate(zip(p, s["limits"])) if not lo <= v <= hi]
    print([round(v) for v in c["center"]], "outside limits: " + ", ".join(out) if out else [round(v, 1) for v in j["grasp"]])
    if not out:
      jobs.append(j)
  return jobs


async def pick(con, d, job, speed, auto):
  up = job["above"]
  for text, step in (
      ("Open the gripper?", lambda: con.grip(True)),
      ("Move ABOVE the cube?", lambda: con.move(up, speed, "Above the cube")),
      ("Lower?", lambda: con.move(job["grasp"], max(1, speed // 2), "Down to the cube")),
      ("Close the gripper?", lambda: con.grip(False)),
      ("Lift?", lambda: con.move(up, max(1, speed // 2), "Lift")),
      ("Go to the observe pose?", lambda: con.move(d["observe"], speed, "Observe")),
      ("Go to the box?", lambda: con.move(d["bin"], speed, "To the box")),
      ("Release?", lambda: con.grip(True)),
      ("Return to the observe pose?", lambda: con.move(d["observe"], speed, "Observe"))):
    await ask(text, auto)
    await step()


async def run(con, d, count, speed, auto):
  need(d, "observe", "bin")
  await con.ready()
  await check_zeros(con, d)
  Model(d["points"])  # fail before moving
  await goto_observe(con, d, speed, auto)
  for n in range(count):
    jobs = await plan(con, d)
    if not jobs:
      return print("nothing left to pick")
    await pick(con, d, jobs[0], speed, auto)
    print(f"cycle {n + 1} done")
    # shortcut: a missed grasp is not detected, the cube is simply seen again next time; measure gripper amps when it matters


async def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest="cmd", required=True)
  sub.add_parser("look")
  t = sub.add_parser("teach")
  t.add_argument("what", choices=["observe", "bin", "point"])
  t.add_argument("--speed", type=int, default=10)
  sub.add_parser("plan")
  r = sub.add_parser("run")
  r.add_argument("--count", type=int, default=1)
  r.add_argument("--speed", type=int, default=10)
  r.add_argument("--auto", action="store_true")
  a, d = ap.parse_args(), load()
  async with Console() as con:
    if a.cmd == "look":
      await see(con, strict=False)
    elif a.cmd == "teach":
      await teach(con, d, a.what, a.speed)
    elif a.cmd == "plan":
      await plan(con, d)
    else:
      await run(con, d, a.count, a.speed, a.auto)


if __name__ == "__main__":
  try:
    asyncio.run(main())
  except (Abort, KeyboardInterrupt, OSError) as e:
    # a move already sent keeps going: only the hardware E-stop interrupts it
    sys.exit(f"STOP: {e or 'interrupted'}")
