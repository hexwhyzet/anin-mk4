"""Phone teleoperation: geometry and safety rules. No I/O here; server.py feeds it and executes the joint targets.

Positions are relative to the start of a synchronisation; orientation is absolute, from the DH chain of ARconfig.json
(it reproduces the firmware's pose exactly). The tool takes the phone's whole orientation in the world, J4-J6 included.
"""
import math

import numpy as np

A1, L1, L2 = 64.2, 305.0, 222.63  # mm, DH parameters from ARconfig.json
# modified (Craig) DH of ARconfig.json per joint: alpha_{i-1}, a_{i-1} (deg, mm), theta offset (deg), d (mm). Heights here are
# from the shoulder (J2 axis), like cart(), so J1's d (169.77) is left out, and J6's d (41): the wrist centre is the origin
DH = ((0, 0, 0, 0), (-90, A1, -90, 0), (0, L1, 0, 0), (-90, 0, 0, L2), (90, 0, 0, 0), (-90, 0, 180, 0))
STEP_DEG = (88.888, 111.111, 111.111, 99.555, 43.72, 44.444)  # ARconfig.json J*StepDeg
RATE = tuple(4500 / s for s in STEP_DEG)  # deg/s per joint: the firmware steps at most 5000/s, 10 % kept in reserve
DOWN = 90.0  # tool tilt with the gripper straight down; 0 is horizontal
READY = [0, 0, 0, 0, 54, 0]  # the pose of the phone's button
SAFE_Z = L1  # wrist height of READY; Home and READY are reached through it
LIFT_SPEED, LIFT_ACCEL = 80.0, 240.0  # mm/s, mm/s²: Home / READY, straight up first
# deg/s, deg/s² of the joint that turns the most, the rest in proportion; J3 then needs 3300 steps/s of the firmware's 5000
TRAVEL_SPEED, TRAVEL_ACCEL = 30.0, 60.0
DEADBAND, JUMP = 2.0, 50.0  # mm
PAUSE, STALE = 0.3, 1.5  # s without data: slow to a halt and wait / end. Wi-Fi alone goes quiet for half a second
# mm/s, mm/s², 1/s: how fast the arm closes on the phone. 80 mm/s drives J3 up to ~4400 steps/s, the firmware's cap is 5000
SPEED, ACCEL, GAIN = 80.0, 240.0, 4.0
TURN_DEADBAND, TURN_JUMP = 1.0, 30.0  # deg
TURN_SPEED, TURN_ACCEL = 40.0, 120.0  # deg/s, deg/s²: the tool's rotation in space
TOOL = 200.0  # mm, wrist to fingertips. shortcut: an estimate, measure it: the tips stay put when tilting only if it is right
# One-Euro filter of the hand tremor: the cutoff rises with speed, so a still hand is smoothed and a moving one barely lags.
# shortcut: BETA and TURN_BETA are estimates, tune them on the arm: raise for less lag, lower if the tremor shows
CUTOFF, D_CUTOFF = 1.3, 1.0  # Hz at rest (like the old 0.12 s low-pass), Hz of the speed estimate
BETA, TURN_BETA = 0.04, 0.07  # Hz per mm/s, Hz per deg/s
MARGIN = 0.2  # deg
R_MIN, REACH = 180.0, L1 + L2 - 8  # keep out of the base, stay off the straight-arm singularity
TILT = 6.0  # deg: tool tilt off the taught floor
SINGULAR = 2.0  # deg: J5 this close to 0 lines J4 up with J6; ik() then keeps J4 and J6 takes the whole turn


class End(Exception):
  """Synchronisation must stop; the text is shown to the operator."""


def tilt(j):
  """Tool tilt of a pose with J4 at 0 (Home / READY travel); tool_tilt() for any pose."""
  return j[1] + j[2] + j[4]


def cart(j):
  """Wrist centre: radius, height, azimuth (deg)."""
  t, f = math.radians(j[1]), math.radians(j[1] + j[2])
  return A1 + L1 * math.sin(t) + L2 * math.cos(f), L1 * math.cos(t) - L2 * math.sin(f), j[0]


def solve(j, r, z, az):
  """Joints for a wrist position, keeping the tool tilt and J4, J6 (for J4 at 0). None if out of reach."""
  p, d = r - A1, math.hypot(r - A1, z)
  if d > REACH or d < L1 - L2 + 20:
    return None
  t = math.atan2(p, z) - math.acos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
  f = math.degrees(math.atan2(L1 * math.cos(t) - z, p - L1 * math.sin(t)))
  t = math.degrees(t)
  return [az, t, f - t, j[3], tilt(j) - f, j[5]]


def _rx(a):
  c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
  return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def _rz(a):
  c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def frames(j):
  """Rotation and origin of frames 1..6 for joint angles j (deg), from the shoulder."""
  R, p, out = np.eye(3), np.zeros(3), []
  for (al, a, th, d), q in zip(DH, j):
    p = p + R @ _rx(al) @ np.array([a, 0, 0]) + R @ _rx(al) @ _rz(q + th) @ np.array([0, 0, d])
    R = R @ _rx(al) @ _rz(q + th)
    out.append((R, p))
  return out


def wrist(j):
  """Wrist centre x, y, z (mm) from the shoulder."""
  return frames(j)[3][1]


def rot(j):
  """Tool orientation: columns tool x, y, z (z out of the flange; level with J6 at 0: x down, y left)."""
  return frames(j)[5][0]


def tool_tilt(j):
  return math.degrees(math.asin(max(-1.0, min(1.0, -rot(j)[2, 2]))))


def aim(dip, roll, yaw=0.0):
  """The tool orientation of a phone dipped below the horizon, rolled about its long axis and turned to the left (deg):
  that of J1 = yaw, J4 = 0, tilt = dip, J6 = roll."""
  return rot([yaw, 0, 0, 0, dip, roll])


def _nearest(a, near):
  return near + math.remainder(a - near, 360)


def wrist_joints(R, j, near):
  """J4, J5, J6 turning the tool to R with J1-J3 from j: of the two wrist solutions the one closest to near (J4..J6)."""
  R03 = frames(list(j[:3]) + [0, 0, 0])[2][0]
  W = _rx(-90).T @ R03.T @ R  # = Rz(J4) Ry(-J5) Rz(J6 + 180)
  sb = math.hypot(W[0, 2], W[1, 2])
  if math.degrees(math.atan2(sb, W[2, 2])) < SINGULAR:  # J4 and J6 in line: J4 stays, J5 and J6 follow exactly from it
    a = math.radians(near[0])
    b = math.atan2(W[0, 2] * math.cos(a) + W[1, 2] * math.sin(a), W[2, 2])
    M = _rz(near[0]).T @ W
    M = np.array([[math.cos(b), 0, -math.sin(b)], [0, 1, 0], [math.sin(b), 0, math.cos(b)]]) @ M  # Ry(b)ᵀ: what is left is Rz(J6 + 180)
    return [near[0], -math.degrees(b), _nearest(math.degrees(math.atan2(M[1, 0], M[0, 0])) - 180, near[2])]
  best = None
  for s in (1, -1):
    q = [_nearest(math.degrees(math.atan2(s * W[1, 2], s * W[0, 2])), near[0]), -math.degrees(math.atan2(s * sb, W[2, 2])),
         _nearest(math.degrees(math.atan2(s * W[2, 1], -s * W[2, 0])) - 180, near[2])]
    if best is None or max(abs(a - b) for a, b in zip(q, near)) < max(abs(a - b) for a, b in zip(best, near)):
      best = q
  return best


def wrist_locked(R, j, near, locked):
  """J4, J5, J6 with the locked ones (indices 0-2) kept at near: the free ones turn the tool as close to R as they can,
  exactly to R when R is reachable so. Near's side of every wrap and wrist flip is kept."""
  if not locked:
    return wrist_joints(R, j, near)
  W = _rx(-90).T @ frames(list(j[:3]) + [0, 0, 0])[2][0].T @ R  # = Rz(a) Ry(b) Rz(c): a = J4, b = -J5, c = J6 + 180
  a, b, c = math.radians(near[0]), -math.radians(near[1]), math.radians(near[2] + 180)
  ry = lambda t: np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
  rz = lambda t: _rz(math.degrees(t))
  about_z = lambda M: math.atan2(M[0, 1] - M[1, 0], M[0, 0] + M[1, 1])  # the t best fitting Rz(t) M to I
  if locked == {0}:  # J5 then J6 from J4
    b = math.atan2(W[0, 2] * math.cos(a) + W[1, 2] * math.sin(a), W[2, 2])
    c = about_z(W.T @ rz(a) @ ry(b))
  elif locked == {2}:  # J4, J5 from what is left of R after J6: Rz(a) Ry(b), one answer only
    N = W @ rz(c).T
    a = math.atan2(-N[0, 1], N[1, 1])
    b = math.atan2(-N[2, 0], N[2, 2])
  elif locked == {1}:  # J4 aims the tool axis's azimuth, J6 the roll
    s = math.copysign(1, math.sin(b)) if abs(math.sin(b)) > 1e-9 else 1
    a = math.atan2(s * W[1, 2], s * W[0, 2])
    c = about_z(W.T @ rz(a) @ ry(b))
  elif 0 not in locked:
    a = about_z(ry(b) @ rz(c) @ W.T)
  elif 1 not in locked:
    M = rz(c) @ W.T @ rz(a)
    b = math.atan2(M[2, 0] - M[0, 2], M[0, 0] + M[2, 2])
  elif 2 not in locked:
    c = about_z(W.T @ rz(a) @ ry(b))
  q = [_nearest(math.degrees(a), near[0]), -math.degrees(b), _nearest(math.degrees(c) - 180, near[2])]
  return [near[i] if i in locked else q[i] for i in range(3)]  # exactly where they were: no creep step by step


def ik(p, R, near, locked=()):
  """Joints putting the wrist centre at p (from the shoulder) with the tool turned to R, nearest to near; None if out of
  reach. Wrist joints in locked (0-2: J4-J6) keep their angle from near."""
  az = _nearest(math.degrees(math.atan2(p[1], p[0])), near[0])
  j = solve(near, math.hypot(p[0], p[1]), p[2], az)
  return None if j is None else [float(v) for v in j[:3] + wrist_locked(R, j, near[3:6], set(locked))]  # floats: JSON


def _rotation(v):
  """Rotation by the vector v (deg)."""
  a = math.radians(float(np.linalg.norm(v)))
  if a < 1e-12:
    return np.eye(3)
  k = np.asarray(v, float) / np.linalg.norm(v)
  K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def _axis_angle(R):
  """Unit axis and angle (deg) of a rotation."""
  w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
  if w > 0.1:
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (4 * w)
  else:  # near 180°: the axis from the largest diagonal element
    i = int(np.argmax(np.diag(R)))
    v = (R[:, i] + R[i, :]) / 2
    v[i] = math.sqrt(max(0.0, (1 + 2 * R[i, i] - np.trace(R)) / 4))
    v = v * math.sqrt(1 - w * w) / max(1e-12, np.linalg.norm(v))
  n = float(np.linalg.norm(v))
  return (v / n if n > 1e-12 else np.array([1.0, 0, 0])), math.degrees(2 * math.atan2(n, w))


def _orthonormal(M):
  u, _, vt = np.linalg.svd(M)
  return u @ vt


def inside(j, limits):
  return all(lo <= v <= hi for v, (lo, hi) in zip(j, limits))


def around(limits, j):
  """Limits with a margin inside (the firmware rejects a single step beyond its own), but never excluding where j is now:
  an axis sent exactly to its limit reads a step beyond it and must still be able to come back."""
  return [(min(lo + MARGIN, v), max(hi - MARGIN, v)) for v, (lo, hi) in zip(j, limits)]


class OneEuro:
  """One-Euro filter (Casiez et al., 2012) of a vector."""

  def __init__(self, x, beta):
    self.x, self.dx, self.beta = tuple(x), (0.0,) * len(x), beta

  def __call__(self, x, dt):
    k = lambda hz: 1 - math.exp(-2 * math.pi * hz * dt)
    a = k(D_CUTOFF)
    self.dx = tuple(d + ((n - o) / dt - d) * a for d, n, o in zip(self.dx, x, self.x))
    a = k(CUTOFF + self.beta * math.hypot(*self.dx))
    self.x = tuple(o + (n - o) * a for o, n in zip(self.x, x))
    return self.x


class Phone:
  """Raw ARKit camera poses -> offset of the phone's top edge (mm: forward, left, up) and the tool orientation it asks for.

  Camera axes: x from the front camera to the USB port, z out of the screen. World: y up. The gripper continues the phone
  out of the short edge with the front camera; level on its long edge with the rear camera left it is the tool level
  with J6 at 0. Forward is where the top edge pointed at the start.
  """
  EDGE = 0.025  # m, rear camera to the top edge

  def __init__(self, p, q):
    edge, (x, _, _) = self.frame(p, q)
    n = math.hypot(x[0], x[2])
    if n < 0.3:
      raise End("point the top edge of the phone forward, not straight up or down")
    self.start, self.fwd = edge, (-x[0] / n, 0.0, -x[2] / n)
    self.left = (self.fwd[2], 0.0, -self.fwd[0])

  @classmethod
  def frame(cls, p, q):
    p, q = [float(v) for v in p], [float(v) for v in q]
    n = math.hypot(*q)
    if len(p) != 3 or len(q) != 4 or not all(map(math.isfinite, p + q)) or abs(n - 1) > 0.1:
      raise End("bad data from the phone")
    x, y, z, w = (v / n for v in q)
    axes = ((1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)),
            (2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)),
            (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)))
    return [a - b * cls.EDGE for a, b in zip(p, axes[0])], axes

  def read(self, p, q, scale, facing):
    """Offset (mm: forward, left, up) and the tool orientation (columns tool x, y, z) in the operator's frame."""
    edge, (x, y, z) = self.frame(p, q)
    dot = lambda a, b: sum(i * j for i, j in zip(a, b))
    op = lambda v: (dot(v, self.fwd), dot(v, self.left), v[1])
    m = [(b - a) * 1000 * float(scale) for a, b in zip(self.start, edge)]
    f, l = dot(m, self.fwd), dot(m, self.left)
    R = np.array([op(y), op([-c for c in z]), op([-c for c in x])]).T  # tool x = camera y, y = -z, z = -x
    if facing:  # the operator looks back at the arm: forward and left swap sides
      return (-f, -l, m[1]), np.diag([-1.0, -1.0, 1.0]) @ R
    return (f, l, m[1]), R


class Session:
  """One synchronisation: the phone since its start -> the next short joint move. The tool turns to the phone's
  orientation (first about the wrist, so the arm doesn't dive), then its fingertips follow the phone's top edge."""

  def __init__(self, joints, limits, floor, now, locked=()):
    self.j, self.limits = [float(v) for v in joints], around(limits, joints)
    self.locked = set(locked)  # wrist joints (0-2: J4-J6) the phone must not turn; may change during the session
    self.w0, self.R = wrist(self.j), rot(self.j)
    self.base = _rz(self.j[0])  # the operator's forward is the arm's azimuth at the start
    out = self.R[:, 2] @ self._radial(self.w0)
    self.out_min = min(0.0, out)  # never tip the fingers back towards the base, unless they started so
    self.floor_down = self.down(self.R)
    if not floor:  # no taught floor: only the axis limits stop the descent, by the operator's choice
      self.floor = -math.inf
    elif abs(floor["tilt"] - tool_tilt(self.j)) <= TILT:
      self.floor, self.floor_down = min(self.w0[2], floor["z"]), TOOL * math.sin(math.radians(floor["tilt"]))
    else:  # taught with another tool tilt the fingertips were elsewhere, so don't go below the start
      self.floor = self.w0[2]
    self.aim, self.aligned, self.tip0 = None, False, None  # aim: the phone's tool orientation, robot frame
    self.wv = np.zeros(3)  # deg/s, the tool's rotation
    self.turn_filter = OneEuro(tuple(np.degrees(self.R.flatten())), TURN_BETA)
    self.d, self.seq, self.seen, self.clamped = (0.0, 0.0, 0.0), -1, now, False
    self.goal, self.v, self.ending = tuple(self.w0), (0.0, 0.0, 0.0), False
    self.goal_filter = OneEuro(self.goal, BETA)
    self.reason, self.paused, self.phone, self.why = None, False, None, None

  @staticmethod
  def _radial(p):
    n = math.hypot(p[0], p[1])
    return np.array([p[0] / n, p[1] / n, 0.0])

  @staticmethod
  def down(R):
    """How far the fingertips are below the wrist with the tool turned to R."""
    return -TOOL * R[2, 2]

  def low(self, R):
    """The floor for the wrist with the tool at R: raised where turning lowers the fingertips, never below the taught one."""
    return self.floor + max(0.0, self.down(R) - self.floor_down)

  def pose(self, seq, p, q, scale, facing, now):
    self.phone = self.phone or Phone(p, q)
    self.target(seq, *self.phone.read(p, q, scale, facing), now)

  def target(self, seq, d, R, now):
    """d: offset (mm: forward, left, up); R: tool orientation in the operator's frame, None keeps the last one."""
    d = tuple(float(v) for v in d)
    if len(d) != 3 or not all(map(math.isfinite, d)):
      raise End("bad data from the phone")
    if R is not None:
      try:
        R = np.array(R, float)
      except (TypeError, ValueError):
        raise End("bad data from the phone")
      if R.shape != (3, 3) or not np.isfinite(R).all() or np.abs(R.T @ R - np.eye(3)).max() > 0.05 or np.linalg.det(R) < 0:
        raise End("bad data from the phone")
      R = self.base @ _orthonormal(R)
    if type(seq) is not int or seq <= self.seq:
      return  # late or repeated packet, not a sign of life
    if math.dist(d, self.d) > JUMP:
      raise End("the phone jumped")
    if R is not None and self.aim is not None and _axis_angle(R @ self.aim.T)[1] > TURN_JUMP:
      raise End("the phone turned too fast")
    if R is not None:
      self.aim = R
    self.seq, self.d, self.seen = seq, d, now

  def finish(self, reason):
    """Decelerate and end; the session stays until the arm stands still."""
    if not self.ending:
      self.ending, self.reason = True, reason

  def check(self, now):
    self.paused = now - self.seen > PAUSE
    if now - self.seen > STALE:
      raise End("no data from the phone")

  def upright(self, R, at):
    """R, turned the least so the fingers don't point back towards the base (more than at the start)."""
    e, z = self._radial(at), R[:, 2]
    if z @ e >= self.out_min:
      return R
    z2 = z + (self.out_min - z @ e) * e
    z2 /= np.linalg.norm(z2)
    axis = np.cross(z, z2)
    n = np.linalg.norm(axis)
    return R if n < 1e-12 else _rotation(axis / n * math.degrees(math.asin(min(1.0, n)))) @ R

  def reachable(self, R):
    """R as near as the arm can turn the tool now with the locked wrist joints held: what the tool aims for."""
    return R if not self.locked else rot(self.j[:3] + wrist_locked(R, self.j, self.j[3:6], self.locked))

  def turn(self, dt, at):
    """The tool orientation dt seconds on towards the phone's; None while it stands still."""
    want = self.R if self.aim is None else self.reachable(self.upright(self.aim, at))
    goal = _orthonormal(np.radians(np.array(self.turn_filter(tuple(np.degrees(want.flatten())), dt))).reshape(3, 3))
    axis, e = _axis_angle(goal @ self.R.T)
    if self.aim is not None:
      self.aligned = self.aligned or e < TURN_DEADBAND
    held = self.ending or self.paused
    if np.linalg.norm(self.wv) < 1 and (held or e < TURN_DEADBAND):
      self.wv = np.zeros(3)
      return None
    speed = 0.0 if held else min(TURN_SPEED, GAIN * e, math.sqrt(2 * TURN_ACCEL * e))
    dv = axis * speed - self.wv
    n = np.linalg.norm(dv)
    self.wv = self.wv + (dv if n <= TURN_ACCEL * dt else dv * TURN_ACCEL * dt / n)
    return _rotation(self.wv * dt) @ self.R

  def _ik(self, p, R, dt):
    """Joints for the wrist at p and the tool at R, if inside the limits and no joint outruns the firmware."""
    if math.hypot(p[0], p[1]) < R_MIN:
      return self._refuse("too close to the base")
    ok = lambda j: j and inside(j, self.limits) and all(abs(b - a) <= r * dt for a, b, r in zip(self.j, j, RATE))
    self.approx = False
    j = ik(p, R, self.j, self.locked)
    if not ok(j):
      self._refuse(self._why_not(j, dt))
    if not ok(j) and 0 not in self.locked:
      # near the wrist singularity the exact answer spins J4 and J6 against each other: J4 stays this step instead,
      # J4 swings towards the exact answer at its top rate (frozen, it could never get there and J5 hung at 0),
      # J5 and J6 set the tool as close as they can from that J4
      near = list(self.j)
      if j is not None:
        near[3] += max(-0.95 * RATE[3] * dt, min(0.95 * RATE[3] * dt, j[3] - self.j[3]))
      j = ik(p, R, near, self.locked | {0})
      self.approx = True  # the tool is not quite where it was asked to be: next() takes where it is instead
    return j if ok(j) else None

  def _why_not(self, j, dt):
    if j is None:
      return "out of reach"
    out = [i for i, (v, (lo, hi)) in enumerate(zip(j, self.limits)) if not lo <= v <= hi]
    if out:
      return f"J{out[0] + 1} limit"
    return f"J{next(i for i, (a, b, r) in enumerate(zip(self.j, j, RATE)) if abs(b - a) > r * dt) + 1} speed limit"

  def _refuse(self, why):
    """Remembers the first reason this step could not go as asked; returns None."""
    self.why = self.why or why

  def _held(self, p, dt):
    """Joints for the wrist at p with J4-J6 as they are (the old way: the tool turns with the arm), if allowed."""
    if math.hypot(p[0], p[1]) < R_MIN:
      return None
    j = solve(self.j, math.hypot(p[0], p[1]), p[2], _nearest(math.degrees(math.atan2(p[1], p[0])), self.j[0]))
    j = None if j is None else j[:3] + self.j[3:6]
    if j is None or not inside(j, self.limits) or any(abs(b - a) > r * dt for a, b, r in zip(self.j, j, RATE)):
      return None
    return j

  def next(self, dt):
    """Joints dt seconds later on a trajectory with bounded speed and acceleration; None while standing still.
    why: what held it back this step (shown to the operator), None if nothing did."""
    self.why = "no data from the phone" if self.paused and not self.ending else None
    here = wrist(self.j)
    turned = self.turn(dt, here)
    f, l, u = self.d
    d = self.base @ np.array([f, l, u])
    if not self.aligned:  # the wrist follows the phone while the tool turns to it
      raw = self.w0 + d
    else:  # then the fingertips do
      if self.tip0 is None:
        self.tip0 = self.w0 + TOOL * self.R[:, 2]
      raw = self.tip0 + d - TOOL * (self.R if turned is None else turned)[:, 2]
    self.goal = self.goal_filter(tuple(map(float, raw)), dt)
    floor = self.low(self.R)
    blocked = False
    if turned is not None and self.low(turned) > max(here[2], floor):  # turning here would push the fingertips through the floor
      turned, self.wv, blocked, self.aligned = None, np.zeros(3), True, True
    if turned is not None:
      floor = self.low(turned)
    self.clamped = bool(blocked or self.goal[2] < floor - 0.5)
    if self.clamped:
      self._refuse("floor")
    goal = (*self.goal[:2], max(self.goal[2], floor))
    dist, speed = math.dist(goal, here), math.hypot(*self.v)
    if speed < 1 and (self.ending or self.paused or dist < DEADBAND):
      self.v = (0.0, 0.0, 0.0)
      if turned is not None:
        j = self._ik(here, turned, dt)
        if j:
          self.j, self.R = j, rot(j) if self.approx else turned
          return j
        self.clamped, self.wv, self.aligned = True, np.zeros(3), True
      return None
    want = 0.0 if self.ending or self.paused else min(SPEED, GAIN * dist, math.sqrt(2 * ACCEL * dist))
    dv = [(g - h) / dist * want - v if dist > 1e-9 else -v for g, h, v in zip(goal, here, self.v)]
    k = min(1.0, ACCEL * dt / max(1e-9, math.hypot(*dv)))
    self.v = tuple(v + d * k for v, d in zip(self.v, dv))
    p = here + np.array(self.v) * dt
    p[2] = max(p[2], min(floor, here[2]))
    # an axis at its limit must not block the rest: without the turn, then without the shift
    for R, q in ((turned, p), (self.R, p), (turned, here)):
      j = None if R is None else self._ik(q, R, dt)
      if j:
        if turned is not None and R is not turned:
          self.clamped, self.wv = True, np.zeros(3)
        if q is here:
          self.clamped, self.v = True, (0.0, 0.0, 0.0)
        self.j, self.R = j, rot(j) if self.approx else R  # no snap when J4 joins in again
        return j
      if R is self.R and (j := self._held(p, dt)):  # at the wrist singularity: the tool turns with the arm a while
        self.j, self.R, self.wv, self.clamped = j, rot(j), np.zeros(3), True  # and catches up with the phone once out of it
        return j
    self.clamped, self.v, self.wv = True, (0.0, 0.0, 0.0), np.zeros(3)
    return None


def path(joints, dest, limits):
  """Home / READY: straight up to SAFE_Z first, then to dest. Raises End if that is impossible."""
  if not inside(dest, limits):
    raise End("target outside the axis limits")
  out, j, limits = [], list(joints), around(limits, joints)
  r, z, az = cart(j)
  while z < SAFE_Z - 0.5:
    z = min(SAFE_Z, z + 20)
    r = min(r, A1 + math.sqrt(max(0.0, (REACH - 1) ** 2 - z * z)))  # far out the arm can't reach straight up: draw in
    j = solve(j, r, z, az)
    if j:  # at its upper limit J5 lets the tool tip outwards, which lifts the fingertips
      j[4] = min(j[4], limits[4][1])
    if j is None or not inside(j, limits):
      raise End("cannot raise the arm from here, jog it clear first")
    out.append(j)
  return out + [list(map(float, dest))]


def profile(dist, speed, accel, dt):
  """Fractions of dist covered every dt with bounded speed and acceleration, from rest to rest; 1 itself not included."""
  if dist < 1e-9:
    return []
  ramp = speed / accel
  if speed * ramp > dist:  # too short to reach full speed
    ramp = math.sqrt(dist / accel)
    speed = accel * ramp
  total = 2 * ramp + (dist - speed * ramp) / speed
  out, t = [], dt
  while t < total:
    if t < ramp:
      s = accel * t * t / 2
    elif t > total - ramp:
      s = dist - accel * (total - t) ** 2 / 2
    else:
      s = speed * ramp / 2 + speed * (t - ramp)
    out.append(s / dist)
    t += dt
  return out


def trajectory(joints, dest, limits, dt):
  """path() as joint targets dt apart for one firmware stream: straight up with bounded speed and acceleration, a halt,
  then every joint together to dest. Raises End like path()."""
  way = [list(map(float, joints))] + path(joints, dest, limits)
  lift, dest = way[:-1], way[-1]
  out = []
  zs = [cart(j)[1] for j in lift]  # strictly rising, path() makes sure
  for f in profile(zs[-1] - zs[0], LIFT_SPEED, LIFT_ACCEL, dt):  # 20 mm apart, so joint-linear between them is near-vertical
    z = zs[0] + f * (zs[-1] - zs[0])
    i = next(k for k in range(1, len(zs)) if zs[k] >= z)
    w = (z - zs[i - 1]) / (zs[i] - zs[i - 1])
    out.append([a + (b - a) * w for a, b in zip(lift[i - 1], lift[i])])
  if len(lift) > 1:
    out.append(lift[-1])
  top, d = lift[-1], [b - a for a, b in zip(lift[-1], dest)]
  out += [[a + v * f for a, v in zip(top, d)] for f in profile(max(map(abs, d)), TRAVEL_SPEED, TRAVEL_ACCEL, dt)]
  return out + [dest] if max(map(abs, d)) > 1e-9 else out


class Playback:
  """A precomputed trajectory in the shape of a Session, so the server streams it to the firmware like the phone."""
  clamped = False

  def __init__(self, points):
    self.points, self.j, self.ending, self.reason = iter(points), None, False, None

  def check(self, now):
    pass

  def finish(self, reason):
    self.ending, self.reason = True, reason

  def next(self, dt):
    j = None if self.ending else next(self.points, None)
    if j is None:
      self.ending = True
    else:
      self.j = j
    return j


class Follow:
  """Plays a policy's plan in the shape of a Session: plan = [(time, joints)], where the arm should be by then; each
  segment goes to the plan interpolated at clock() (when that segment will end), within each joint's RATE and limits.
  Past the plan's end it holds the last point."""
  clamped, why = False, None

  def __init__(self, joints, limits, clock):
    self.j, self.limits, self.clock = list(joints), limits, clock
    self.plan, self.ending, self.reason = [], False, None

  def check(self, now):
    pass

  def finish(self, reason):
    if not self.ending:
      self.ending, self.reason = True, reason

  def next(self, dt):
    if self.ending or not self.plan:
      return None
    t, times = self.clock(), [p[0] for p in self.plan]
    target = [float(np.interp(t, times, [p[1][i] for p in self.plan])) for i in range(6)]
    self.j = [min(max(a + max(-r * dt, min(r * dt, g - a)), lo), hi)
              for a, g, r, (lo, hi) in zip(self.j, target, RATE, around(self.limits, self.j))]
    return self.j
