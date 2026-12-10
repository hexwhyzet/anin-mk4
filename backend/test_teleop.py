"""Self-check of the phone remote without a robot: venv/bin/python test_teleop.py"""
import asyncio
import json
import math
import re
import tempfile
import time
from pathlib import Path

import aiohttp
import numpy as np
from aiohttp import web

import server

server.CAL_FILE = server.Path("/nonexistent/cal.json")  # never touch the real one
import teleop as t

LIM = [[-90, 90], [-41, 90], [-89, 52], [-180, 180], [-35, 90], [-180, 180]]

# geometry: solve() inverts cart(), keeps the tilt, matches the poses driven over the bin
for j in ([0, 0, 0, 0, 54, 0], [44.6, 30.8, -16.4, 0, 39.6, 0], [-30, 20, -20, 5, 54, 7]):
  s = t.solve(j, *t.cart(j))
  assert max(abs(a - b) for a, b in zip(s, j)) < 1e-6, (j, s)
up = t.solve([0, 0, 0, 0, 54, 0], t.cart([0] * 6)[0], t.L1 - 60, 0)
assert abs(t.tilt(up) - 54) < 1e-9 and abs(t.cart(up)[1] - (t.L1 - 60)) < 1e-6
assert t.solve(t.READY, 700, 300, 0) is None


# One-Euro: a creeping hand is smoothed like the old 0.12 s low-pass, a moving one lags far less
def lag(v, dt=0.04):
  f, x = t.OneEuro((0.0,), t.BETA), 0.0
  for _ in range(100):
    x += v * dt
    y = f((x,), dt)[0]
  return (x - y) / v


assert lag(2) > 0.07 and lag(50) < 0.03 and lag(150) < 0.01


def fails(f):
  try:
    f()
  except t.End as e:
    return str(e)
  raise AssertionError("expected End")


def tips(j):
  return tuple(t.wrist(j) + t.TOOL * t.rot(j)[:, 2])


def angle(a, b):
  """Degrees between two orientations."""
  return t._axis_angle(a @ b.T)[1]


# kinematics: the DH chain gives the firmware's own pose and cart()'s wrist; ik() inverts it, nearest solution first
R, p = t.frames([0, 0, 0, 0, 54.392, 0])[5]
flange = p + R[:, 2] * (41 + 84)  # J6's d and the tool frame of ARconfig.json
assert abs(flange[0] - 359.61) < 0.01 and abs(flange[2] + 169.77 - 373.143) < 0.01 and abs(flange[1]) < 1e-9  # the firmware's X, Z
for j in (t.READY, [44.6, 30.8, -16.4, 0, 39.6, 0], [-30, 20, -20, 25, 54, 7], [10, 40, -30, -60, 30, 120]):
  r, z, az = t.cart(j)
  assert np.allclose(t.wrist(j), (r * math.cos(math.radians(az)), r * math.sin(math.radians(az)), z))
  assert max(abs(a - b) for a, b in zip(t.ik(t.wrist(j), t.rot(j), j), j)) < 1e-9
j = [10, 30, -20, 40, 30, 60]
assert np.allclose(t.ik(t.wrist(j), t.rot(j), [10, 30, -20, 215, -30, -115]), [10, 30, -20, 220, -30, -120])  # the flipped wrist when nearer
j = [10, 30, -20, 40, 0.5, 60]  # J4 in line with J6: J4 stays where it is, the orientation within the singular zone
k = t.ik(t.wrist(j), t.rot(j), [10, 30, -20, 25, 0.5, 60])
assert k[3] == 25 and angle(t.rot(k), t.rot(j)) < t.SINGULAR / 2
assert abs(t.tool_tilt(t.READY) - 54) < 1e-9 and np.allclose(t.aim(0, 0), [[0, 0, 1], [0, 1, 0], [-1, 0, 0]])  # level: x down, y left
# locked wrist joints keep their angle exactly; the free ones reach any orientation the locked ones allow
for j in ([10, 30, -20, 40, 30, 60], [-20, 10, 15, -70, 60, -100], [5, 40, -30, 120, -25, 170]):
  for locked in ({0}, {1}, {2}, {0, 1}, {0, 2}, {1, 2}, {0, 1, 2}):
    near = [v if i in locked else v + 12 for i, v in enumerate(j[3:6])]
    q = t.wrist_locked(t.rot(j), j, near, locked)
    assert all(q[i] == near[i] for i in locked) and angle(t.rot(j[:3] + q), t.rot(j)) < 1e-6, (j, locked)


def walk(s, d, dt=0.08):
  """Drag to an offset in 10 mm hops like a phone does, then hold; returns how far the fingertips moved (x, y, z)."""
  n, v, start = max(1, int(math.hypot(*d) // 10)), (0.0, 0.0, 0.0), tips(s.j)
  for k in range(1, n + 200):
    if k <= n:
      s.target(s.seq + 1, [c * k / n for c in d], None, 0)
    before = t.wrist(s.j)
    if not s.next(dt) and k > n:
      break
    new_v = tuple((q - p) / dt for p, q in zip(before, t.wrist(s.j)))
    assert math.hypot(*new_v) <= t.SPEED + 0.5 and t.inside(s.j, LIM)
    if not s.clamped:  # a limit may stop it at once
      assert math.dist(new_v, v) <= t.ACCEL * dt + 0.5, (new_v, v)
    v = new_v
  return tuple(q - p for p, q in zip(start, tips(s.j)))


new = lambda floor=None, j=t.READY: t.Session(j, LIM, floor, 0)
for d in ([60, 0, 0], [0, 60, 0], [0, 0, 60], [40, -30, 20]):
  assert math.dist(walk(new(), d), d) < t.DEADBAND + 0.01, d
s = new()
assert abs(walk(s, [0, 0, -60])[2] + 60) < t.DEADBAND + 0.01 and not s.clamped  # no floor taught: down is allowed
s = new()
walk(s, [0, 0, -600])
assert s.clamped and t.inside(s.j, LIM)  # ... until the axis limits
s = new()
s.target(0, [40, 0, 0], None, 0)
speeds = []
for k in range(40):
  if k == 8:
    s.finish("x")
  a = t.cart(s.j)[0]
  s.next(0.08)
  speeds.append((t.cart(s.j)[0] - a) / 0.08)
assert max(speeds) > 15 and speeds[8] > 1 and speeds[-1] == 0  # coasts to a halt instead of stopping dead
s = new({"z": t.L1 - 40, "tilt": 54})
assert abs(walk(s, [0, 0, -120])[2] + 40) < t.DEADBAND + 0.01 and s.clamped
assert walk(new({"z": 0, "tilt": 0}), [0, 0, -60])[2] > -0.01  # floor of another tool tilt is ignored
s = new()
walk(s, [-200, 0, 0])
assert t.cart(s.j)[0] >= t.R_MIN and s.clamped  # base keep-out
s.target(s.seq + 1, [-200, 0, 0], None, 0)
s.next(0.08)
assert s.why == "too close to the base"  # what holds it back is told
s = new()
walk(s, [0, 0, -600])
assert re.fullmatch(r"J\d limit", s.why), s.why  # where it stopped
s = new()
s.target(0, [40, 0, 0], None, 0)
s.check(t.PAUSE + 0.01)
s.next(0.08)
assert s.why == "no data from the phone"
s = new()
walk(s, [400, 0, 0])
assert s.clamped
s = new()
assert s.next(0.08) is None
s.target(0, [1, 1, 0], None, 0)
assert s.next(0.08) is None  # tremor
assert "jumped" in fails(lambda: s.target(1, [80, 0, 0], None, 0))
fails(lambda: s.target(1, [float("nan"), 0, 0], None, 0))
s.target(0, [40, 0, 0], None, 5)  # a repeated packet is ignored and does not keep the session alive
assert s.d == (1, 1, 0) and "no data" in fails(lambda: s.check(t.STALE + 0.01))
for start in ([0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 20, 0], [0, 0, 0, 0, 80, 0], [0, 0, 0, 30, 54, 0]):  # any tool orientation, and it is kept
  s = new(None, start)
  assert math.dist(walk(s, [0, 0, -40]), [0, 0, -40]) < t.DEADBAND + 0.01 and angle(t.rot(s.j), t.rot(start)) < 1e-6, start


def turn(s, dip, roll, yaw=0, d=(0, 0, 0), dt=0.08, start=None, smooth=True):
  """Turn the phone from the tool's own orientation to aim(dip, roll, yaw) in 5° hops, then hold; returns the tool's
  orientation. The tool turns no faster and no more abruptly than allowed."""
  r0 = start if start is not None else t.rot(s.j)
  goal = t.aim(dip, roll, yaw)
  axis, total = t._axis_angle(goal @ r0.T)
  n, w = max(1, int(total // 5)), 0.0
  s.target(s.seq + 1, (0, 0, 0), r0, 0)  # the phone starts aligned with the tool
  s.next(dt)
  for k in range(1, n + 250):
    if k <= n:
      s.target(s.seq + 1, [c * k / n for c in d], t._rotation(axis * total * k / n) @ r0, 0)
    b = t.rot(s.j)
    s.next(dt)
    new_w = angle(t.rot(s.j), b) / dt
    assert new_w <= t.TURN_SPEED + 0.01 and t.inside(s.j, LIM)
    if smooth and not s.clamped:
      assert abs(new_w - w) <= t.TURN_ACCEL * dt + 1.01, (new_w, w)
    w = new_w
  return t.rot(s.j)


for dip, roll, yaw in ((34, 0, 0), (54, 40, 0), (54, -40, 0), (34, 30, 0), (54, 0, 30), (70, 20, -25)):  # the fingertips stay
  s = new()
  assert angle(turn(s, dip, roll, yaw), t.aim(dip, roll, yaw)) < t.TURN_DEADBAND + 0.5, (dip, roll, yaw)
  assert math.dist(tips(s.j), tips(t.READY)) < t.DEADBAND + t.TOOL * math.radians(t.TURN_DEADBAND + 0.5) + 0.1, (dip, roll, yaw)
s = new()
turn(s, 34, 20, 0, [40, 0, 0])
assert angle(t.rot(s.j), t.aim(34, 20)) < 1.6 and abs(tips(s.j)[0] - tips(t.READY)[0] - 40) < 5.6  # both at once

# the tool keeps its orientation in the world while the base turns: J6 makes up for J1 (it used to turn with the arm)
s = new()
turn(s, 75, 0)
down = t.rot(s.j)
walk(s, [0, 150, 0])
assert s.j[0] > 15 and angle(t.rot(s.j), down) < t.TURN_DEADBAND + 0.5 and abs(s.j[5] - s.j[0]) < 3, s.j
s = new(None, [0, 10, -40, 0, 50, 0])  # nearly level, wrist bent: a base turn yaws it, and J4-J6 turn it back
walk(s, [0, 150, 0])
assert s.j[0] > 15 and angle(t.rot(s.j), t.aim(20, 0)) < t.TURN_DEADBAND + 0.5, s.j
s = new(None, [0, 0, 0, 0, 0, 0])  # the tool in line with the forearm (J5 0): the arm still goes
walk(s, [0, 150, 0])
assert s.j[0] > 15, s.j
for start in ([10, 30, -20, 40, 0.5, 60], [0, 30, -20, 90, 1, 0]):  # J5 near 0, J4 across the tilt asked for: J4 swings
  s = t.Session(start, LIM, None, 0)  # round at its rate instead of freezing, so J5 doesn't hang at 0
  r0 = s.base.T @ t.rot(start)
  for k in range(1, 300):
    s.target(k, [0, 0, 0], t._rotation(np.array([0, 20.0, 0]) * min(1, k / 40)) @ r0, 0)
    s.next(0.04)
  assert angle(s.base.T @ t.rot(s.j), t._rotation(np.array([0, 20.0, 0])) @ r0) < 1, s.j

assert t.tool_tilt(new(None, [0, 0, 0, 0, 85, 0]).j) < 90 + 0.01
s = new(None, [0, 0, 0, 0, 85, 0])
turn(s, 115, 0)
assert t.tool_tilt(s.j) <= 90 + 1, t.tool_tilt(s.j)  # not back towards the base
s = new()
turn(s, -116, 0)
assert s.clamped and s.j[4] >= -35  # J5 limit
s = new(None, [0, 0, 0, 0, 54, 170])
turn(s, 54, 230)
assert s.j[5] <= 180 and s.clamped  # J6 limit
s = new()
s.target(0, [0, 0, 0], t.aim(90, 25), 0)
assert "turned" in fails(lambda: s.target(1, [0, 0, 0], t.aim(90, 80), 0))
fails(lambda: s.target(1, [0, 0, 0], [[float("nan")] * 3] * 3, 0))
fails(lambda: s.target(1, [0, 0, 0], [[1, 0], [0, 1]], 0))
fails(lambda: s.target(1, [0, 0, 0], np.diag([1, 1, -1]), 0))  # a mirror is no rotation
fails(lambda: s.target(1, [0, 0, 0], np.eye(3) * 2, 0))
s = new()
s.target(0, [0, 0, 0], t.aim(90, 25), 0)
for k in range(8):
  s.next(0.08)
s.finish("x")
assert s.next(0.08) and [s.next(0.08) for _ in range(30)][-1] is None  # coasts to a halt
raised = [0, 0, 0, 0, 14, 0]  # floor taught with the tool tipped up: tilting down there would hit the table
s = new({"z": t.cart(raised)[1], "tilt": 14}, raised)
base = tips(raised)[2]
turn(s, 54, 0)
assert tips(s.j)[2] > base - 0.1  # the fingertips stay above it
s = new({"z": t.cart(raised)[1] - 300, "tilt": 14}, raised)
assert t.tool_tilt(t.ik(t.wrist(s.j), turn(s, 54, 0), s.j)) > 52  # high enough
walk(s, [0, 0, -600])
assert t.wrist(s.j)[2] >= s.low(t.rot(s.j)) - 0.01

for start, dip in ((t.READY, 30), ([0, 0, 0, 0, 0, 0], 80)):  # absolute: the tool turns to the phone's dip, the wrist stays
  s = new(None, start)
  last = t.rot(s.j)
  for k in range(150):
    s.target(k, [0, 0, 0], t.aim(dip, 0), 0)
    s.next(0.08)
    assert angle(t.rot(s.j), last) <= t.TURN_SPEED * 0.08 + 1e-6
    last = t.rot(s.j)
  assert s.aligned and angle(last, t.aim(dip, 0)) < t.TURN_DEADBAND + 0.01
  assert math.dist(t.wrist(s.j), t.wrist(start)) < t.TOOL * math.radians(2) + t.DEADBAND
s = new()  # an app that sends no aim never turns the tool
s.target(0, [10, 0, 0], None, 0)
for k in range(30):
  s.next(0.08)
assert angle(t.rot(s.j), t.rot(t.READY)) < 1e-9

s = new(None, [0, 0, 0, 0, 90.005, 0])  # parked on the limit
assert walk(s, [0, 0, -40])[2] < -35 and not s.clamped
for d in ([0, 0, -600], [-120, 0, -600]):  # J3 reaches its 52° limit: stays inside with a margin
  s = new(None, [0, 0, 0, 0, 80, 0])
  walk(s, d)
  assert s.clamped and all(lo + t.MARGIN <= v <= hi - t.MARGIN for v, (lo, hi) in zip(s.j, LIM)), s.j
for start in ([9.6, 30.9, 19.9, -67.9, 3.0, 75.0], [0, 0, 0, 0, 45, 0]):  # J4 locked: it never moves, the tool still follows
  s = t.Session(start, LIM, None, 0, [0])
  r0 = s.base.T @ t.rot(start)
  for k in range(1, 200):
    s.target(k, [0, min(k, 40), 0], t._rz(min(k, 30) * 0.3) @ r0, 0)
    s.next(0.04)
    assert s.j[3] == start[3], s.j
  assert s.j[0] > 3 and s.j[5] != start[5]
s = new()  # locked during a synchronisation: from then on
s.target(1, [0, 0, 0], t.aim(54, 0), 0)
s.next(0.04)
s.locked = {2}
for k in range(2, 100):
  s.target(k, [0, 0, 0], t.aim(54, min(30, k * 0.5)), 0)
  s.next(0.04)
assert s.j[5] == 0 and not s.clamped
s = new(None, [10, 30, -20, 40, 0.5, 60])  # at the wrist singularity no joint outruns the firmware
turn(s, 60, 0, 40, start=t.rot(s.j), smooth=False)  # J4 drops in and out there: joint rates bound it, not this
assert t.inside(s.j, LIM)
s = new()  # a gap in the data: coasts to a halt, goes on when the data is back, ends only after STALE
s.target(0, [40, 0, 0], None, 0)
speeds = []
for k in range(60):
  now = k * 0.08
  if k >= 20:
    s.target(k, [40, 0, 0], None, now)  # back after 1.6 s of steps; the clock below stays under STALE
  s.check(min(now, 1.4) if k < 20 else now)
  a = t.cart(s.j)[0]
  s.next(0.08)
  speeds.append((t.cart(s.j)[0] - a) / 0.08)
assert speeds[3] > 10 and max(speeds[12:20]) == 0 and max(speeds[21:]) > 10 and abs(t.cart(s.j)[0] - t.cart(t.READY)[0] - 40) < 2.1
low = t.solve(t.READY, t.cart(t.READY)[0], t.L1 - 70, 30)
p = t.path(low, [0] * 6, LIM)
assert len(p) == 5 and all(abs(t.cart(j)[0] - t.cart(low)[0]) < 1e-6 for j in p[:-1]) and abs(t.cart(p[-2])[1] - t.SAFE_Z) < 1e-6
assert t.path(t.READY, [0] * 6, LIM) == [[0] * 6]
stuck = [-11.149, 52.11, 7.245, 0.0, 30.627, 0.0]  # tool at 90°: keeping the tilt all the way up would need J5 = 98
p = t.path(stuck, t.READY, LIM)
hs = [t.cart(j)[1] for j in [stuck, *p[:-1]]]
assert all(b > a for a, b in zip(hs, hs[1:])) and abs(hs[-1] - t.SAFE_Z) < 1e-6 and all(t.inside(j, LIM) for j in p)
assert all(abs(t.cart(j)[0] - t.cart(stuck)[0]) < 1e-6 for j in p[:-1]) and max(abs(t.tilt(j) - 90) for j in p[:-1]) < 15
fails(lambda: t.path(t.READY, [100, 0, 0, 0, 0, 0], LIM))

# Home / READY as one stream: straight up, then all joints, speed and acceleration bounded, exactly at the end
home = [0, 0, 0, 0, 45, 0]
pts = t.trajectory(low, home, LIM, 0.04)
assert pts[-1] == [float(v) for v in home] and t.trajectory(home, home, LIM, 0.04) == []
far = [-33.85, 65.9, -33.92, -14.48, 51.03, -2.54]  # a policy run ended this far out: straight up runs out of reach
assert t.trajectory(far, home, LIM, 0.04)[-1] == [float(v) for v in home]
up = [p for p in pts if t.cart(p)[1] < t.SAFE_Z - 1e-6]
assert len(up) > 5 and all(abs(t.cart(p)[0] - t.cart(low)[0]) < 0.5 for p in up)  # vertical
zs = [t.cart(p)[1] for p in [low, *up]]
v = [(b - a) / 0.04 for a, b in zip(zs, zs[1:])]
assert max(v) <= t.LIFT_SPEED * 1.02 and v[0] < 10  # joint-linear between the 20 mm points bends height a little and all(b > a for a, b in zip(zs, zs[1:]))  # starts from rest
step = [max(abs(b - a) for a, b in zip(p, q)) / 0.04 for p, q in zip(pts[len(up):], pts[len(up) + 1:])]
assert max(step) <= t.TRAVEL_SPEED + 1e-6 and step[-1] < 5  # arrives at rest
acc = [(b - a) / 0.04 for a, b in zip(step, step[1:])]
assert max(map(abs, acc)) <= t.TRAVEL_ACCEL * 1.5  # sampling adds a little at the corners of the profile
assert abs(sum(t.profile(10, 5, 10, 0.04)[-1:]) - 1) < 0.01 and t.profile(0, 5, 10, 0.04) == []

def held(f=0, l=0, u=0, dip=0, roll=0, yaw=0):
  """What ARKit reports for a phone with its top edge at that offset (m), heading -z turned yaw left, dipped and rolled (deg)."""
  mul = lambda a, b: (a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                      a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2])
  turn = lambda a: (-math.sin(math.radians(a) / 2), 0, 0, math.cos(math.radians(a) / 2))
  q = mul(mul(turn(dip), (math.sqrt(0.5), 0, math.sqrt(0.5), 0)), turn(roll))
  q = mul((0, math.sin(math.radians(yaw) / 2), 0, math.cos(math.radians(yaw) / 2)), q)  # about ARKit's up
  x = t.Phone.frame((0, 0, 0), q)[1][0]
  return {"p": [c + a * t.Phone.EDGE for c, a in zip((-l, u, -f), x)], "q": list(q)}


near = lambda a, b: all(abs(p - q) < 1e-6 for p, q in zip(a, b))
for start in (held(), held(dip=40, roll=30), held(roll=90)):  # the start pose sets only forward, not the angles
  ph = t.Phone(**start)
  for dip, roll, yaw in ((0, 0, 0), (30, 0, 0), (-30, 0, 0), (85, 0, 0), (0, 30, 0), (40, 25, 0), (0, -90, 0), (0, 0, 30), (60, -20, -40)):
    d, R = ph.read(**held(0.1, 0.02, -0.03, dip, roll, yaw), scale=0.5, facing=False)
    assert angle(R, t.aim(dip, roll, yaw)) < 1e-4 and near(d, (50, 10, -15)), (d, dip, roll, yaw)
  d, R = ph.read(**held(0.1, 0.02, -0.03, 30, 10), scale=1, facing=True)
  assert near(d, (-100, -20, -30)) and angle(R, t.aim(30, 10, 180)) < 1e-4  # the operator faces the arm
ph = t.Phone(**held(yaw=50))  # forward is where the phone pointed at the start
assert angle(ph.read(**held(yaw=60), scale=1, facing=False)[1], t.aim(0, 0, 10)) < 1e-4
assert "straight up" in fails(lambda: t.Phone(**held(dip=89)))
for q in ([0, 0, 0, 0], [0, 0, float("nan"), 1], [0, 0, 1]):
  fails(lambda: t.Phone([0, 0, 0], q))

# server side over a real websocket, fake boards
tmp = Path(tempfile.mkdtemp())
server.CODE_FILE, server.FLOOR, server.LOCK_FILE = tmp / "code", tmp / "floor.json", tmp / "lock.json"
cfg = server.load_cfg()
server.CONFIG = tmp / "ARconfig.json"
server.CONFIG.write_text(json.dumps(cfg))
moves, grips = [], []


def move(joints, speed):
  time.sleep(0.02)
  moves.append(list(joints))
  server.state["joints"] = list(joints)


class Teensy:
  """The streaming part of the firmware: queued moves take real time, stop drops them, E-stop answers with EB."""

  def __init__(self):
    self.serial_connection, self.out, self.queue, self.log, self.lose = self, [], [], [], False
    self.telemetry_callback, self.spline_mode, self.closed = None, False, False

  in_waiting = property(lambda self: len(self.out))

  def readline(self):
    return (self.out.pop(0) + "\n").encode()

  def _drain_pending(self):
    self.out.clear()

  def _handle_telemetry(self, line):
    return '"tele"' in line

  def _pos(self, flag=""):
    j = server.state["joints"] if self.lose or not self.queue else self.queue[-1]
    self.out.append(json.dumps({"msg": "robot_pos", "j": j, "pose": [0] * 9, "flag": flag}, separators=(",", ":")))

  def spline_start(self):
    self.log.append("start")
    self.out.append("SL")

  def spline_end(self):
    raise AssertionError("consumes the reply itself")

  def stop(self):
    self.log.append("stop")
    self._pos()

  def send_json(self, cmd):
    if cmd["cmd"] == "spline_end":
      self.log.append("end")
      return self._pos()
    assert cmd["q"] == 1 and cmd["spd_type"] == "seconds" and cmd["ramp"] == 10 and len(cmd["j"]) == 9
    self.queue.append(cmd["j"][:6])
    self.at = getattr(self, "at", []) + [time.monotonic()]
    self.out += ['{"msg":"ack","free":1}', '{"msg":"tele","j":[]}']

  def disconnect(self):
    self.closed = True


def reset(dry):
  moves.clear()
  server.robot = Teensy()
  server.state.update(pose=[0.0] * 9, teensy="f", nano="f", joints=[float(v) for v in t.READY], cal=[True] * 9, stopped=False, busy=None)
  server.state["remote"] = {"enabled": True, "connected": False, "active": False, "dry": dry, "preview": None, "clamped": False, "reason": None}


async def until(f, timeout=2):
  end = time.monotonic() + timeout
  while not f():
    assert time.monotonic() < end, (server.state["remote"], list(server.log)[-3:])
    await asyncio.sleep(0.01)


async def main():
  server.nano = object()
  server.teensy_move = move
  server.nano_servo = lambda a: grips.append(a)
  reset(True)
  app = web.Application()
  app.router.add_get("/remote", server.remote_ws)
  run = web.AppRunner(app)
  await run.setup()
  await web.TCPSite(run, "127.0.0.1", 8996).start()
  url, head = "http://127.0.0.1:8996/remote", {"Authorization": f"Bearer {server.remote_code()}"}
  assert server.CODE_FILE.stat().st_mode & 0o77 == 0
  async with aiohttp.ClientSession() as http:
    for h in ({}, {"Authorization": "Bearer x"}):
      assert (await http.get(url, headers=h)).status == 401
    ws = await http.ws_connect(url, headers=head)
    assert (await http.get(url, headers=head)).status == 409  # one phone at a time
    rem = lambda: server.state["remote"]
    say = lambda **m: ws.send_str(json.dumps(m))

    async def drag(x, n=12, start=0):
      for k in range(1, n + 1):
        await say(op="pose", seq=start + k, scale=1, facing=False, **held(x / 1000 * (k - 1) / (n - 1), dip=54 - 10 * k / n, roll=10 * k / n))
        await asyncio.sleep(0.05)

    await say(op="begin")
    await until(lambda: rem()["active"])
    await drag(40)
    assert rem()["preview"] and not moves  # dry run never moves
    await until(lambda: not rem()["active"])  # packets stopped
    assert "no data" in rem()["reason"]
    await say(op="home")
    await asyncio.sleep(0.1)
    assert not moves

    reset(False)
    rem()["connected"] = True
    await say(op="begin")
    await until(lambda: rem()["active"])
    await drag(40, 20)
    await say(op="home")  # ignored while synchronised
    await say(op="end")
    await until(lambda: not rem()["active"])
    bot = server.robot
    gaps = [b - a for a, b in zip(bot.at, bot.at[1:])]
    assert bot.log == ["start", "end"] and not moves and len(bot.queue) > 8 and rem()["reason"] == "ended from the phone"
    assert sorted(gaps)[len(gaps) // 2] < 0.1, gaps  # fed ahead of time, no pauses
    assert t.tilt(server.state["joints"]) < 53 and server.state["joints"][5] > 1  # J5 and J6 follow the phone
    assert 5 < tips(server.state["joints"])[0] - tips(t.READY)[0] <= 45

    async def moving():
      reset(False)
      await say(op="begin")
      await until(lambda: rem()["active"])
      await drag(30, 8)
      assert server.robot.queue

    await moving()
    bot = server.robot
    await say(op="stop")
    await until(lambda: server.state["stopped"] and not server.state["busy"] and bot.log[-1] == "stop")
    n = len(bot.queue)
    await asyncio.sleep(0.2)
    assert len(bot.queue) == n and not rem()["active"]
    await say(op="begin")
    await until(lambda: rem()["reason"] == "STOP is on")
    await say(op="grip", angle=10)
    await asyncio.sleep(0.1)
    assert not grips

    await moving()
    bot = server.robot
    bot._pos("EB")  # hardware E-stop in the middle of the stream
    await until(lambda: not rem()["active"] and bot.closed)
    n = len(bot.queue)
    await asyncio.sleep(0.2)
    assert server.state["stopped"] and not any(server.state["cal"]) and len(bot.queue) == n

    await moving()
    bot = server.robot
    bot.out.append('{"msg":"error","code":"L","axes":[0,0,1,0,0,0]}')  # rejected by the firmware
    await until(lambda: not rem()["active"])
    assert "J3" in rem()["reason"] and bot.log[-1] == "stop" and not bot.closed and all(server.state["cal"][:6])

    await moving()  # the phone goes silent: decelerates and ends
    await until(lambda: not rem()["active"])
    assert "no data" in rem()["reason"] and server.robot.log == ["start", "end"]

    await moving()  # sudden jump
    await say(op="pose", seq=999, scale=1, facing=False, **held(0.2, dip=44, roll=10))
    await until(lambda: not rem()["active"])
    assert "jumped" in rem()["reason"]

    reset(False)
    server.state["cal"][2] = False
    await say(op="begin")
    await until(lambda: rem()["reason"] == "the axes are not calibrated")

    await moving()
    server.robot.lose = True  # lost steps: the final position is not the commanded one
    bot = server.robot
    await say(op="end")
    await until(lambda: not rem()["active"])
    assert "did not reach" in rem()["reason"]

    reset(False)
    await say(op="home")  # the console's own Home (server.handle): one move of every joint at once
    await until(lambda: moves == [server.HOME])

    for a in (5, 12, 99, 20):
      await say(op="grip", angle=a)
    await until(lambda: grips and grips[-1] == 20)
    assert len(grips) < 4 and max(grips) <= 36  # only the latest, inside the calibrated range

    def dead(a):  # the Nano dropped off USB and came back under the same name: the old handle fails
      raise OSError(6, "Device not configured")
    servo, server.nano_servo = server.nano_servo, dead
    await say(op="grip", angle=10)
    await until(lambda: server.state["nano"] is None)  # dropped, so the port watcher connects it afresh
    server.nano_servo, server.nano, server.state["nano"] = servo, object(), "f"
    await ws.send_str("[1]")
    await ws.send_str("{")
    reset(False)
    await say(op="begin")
    await until(lambda: rem()["active"])
    await ws.close()
    await until(lambda: not rem()["active"] and server.phone is None)
  await run.cleanup()

  # switched from the console: closed by default, motion only by an explicit command, gone when switched off
  server.REMOTE_PORT, server.state["remote"]["enabled"] = 8995, False
  url = "http://127.0.0.1:8995/remote"
  async with aiohttp.ClientSession() as http:
    async def closed():
      try:
        await http.get(url)
      except aiohttp.ClientConnectionError:
        return True
    assert await closed()
    await server.handle({"op": "remote_move", "on": True})
    assert server.state["remote"]["dry"]  # not while the port is off
    for _ in range(2):
      await server.handle({"op": "remote_enable", "on": True})
    assert (await http.get(url)).status == 401 and server.state["remote"]["dry"]
    await server.handle({"op": "remote_move", "on": True})
    assert not server.state["remote"]["dry"]
    ws = await http.ws_connect(url, headers=head)
    assert "code" not in json.dumps(json.loads((await ws.receive()).data))
    await server.handle({"op": "remote_enable", "on": False})
    await until(lambda: server.phone is None)
    assert await closed() and server.state["remote"]["dry"] and not server.state["remote"]["enabled"]


asyncio.run(main())

# the console's switch reaches a running session at once
server.session = new()
asyncio.run(server.handle({"op": "teleop_lock", "joint": 4, "on": True}))
assert server.state["teleop_lock"] == [True, False, False] and server.session.locked == {0}
asyncio.run(server.handle({"op": "teleop_lock", "joint": 4, "on": False}))
asyncio.run(server.handle({"op": "teleop_lock", "joint": 2, "on": True}))  # not a wrist joint: refused
assert server.state["teleop_lock"] == [False, False, False] and server.session.locked == set()
assert json.loads(server.LOCK_FILE.read_text()) == [False, False, False]  # kept for the next start
server.session = None

# Follow (a policy's plan): interpolated at the clock, each joint within its rate and limits
now = [0.0]
f = t.Follow([0] * 6, [(-170, 170)] * 6, lambda: now[0])
assert f.next(0.04) is None  # nothing to follow yet
f.plan = [(0.0, [0] * 6), (1.0, [1, 0, 0, 0, 0, 0]), (2.0, [1, 0, 0, 0, 0, 1000])]
now[0] = 0.5
assert abs(f.next(0.04)[0] - 0.5) < 1e-9  # halfway between two points of the plan
now[0] = 1.5
assert abs(f.next(0.04)[5] - t.RATE[5] * 0.04) < 1e-9  # a far point: capped by the joint's rate
now[0] = 9.0  # past the plan's end: holds its last point, never beyond the limit
for _ in range(500):
  j = f.next(0.04)
assert j[0] == 1 and j[5] == 170 - t.MARGIN
f.finish("done")
assert f.next(0.04) is None and f.reason == "done"

# cube_at: the clicked cube on the top camera, else the nearest one
import cv2  # noqa: E402
import segments  # noqa: E402
img = np.zeros((480, 640, 3), np.uint8)
cv2.rectangle(img, (100, 100), (130, 130), (0, 220, 255), -1)  # yellow, BGR
cv2.rectangle(img, (300, 200), (330, 230), (0, 220, 255), -1)
outline, centre = segments.cube_at(img, 115 / 640, 115 / 480)
assert math.dist(centre, (115 / 640, 115 / 480)) < 0.01 and all(0.15 < x < 0.21 for x, _ in outline)
assert abs(segments.cube_at(img, 345 / 640, 215 / 480)[1][0] - 315 / 640) < 0.01
assert segments.cube_at(img, 0.9, 0.9) is None
assert segments.covered(img, outline) > 0.9
assert segments.covered(np.zeros_like(img), outline) == 0  # taken: nothing yellow left there
print("ok")
