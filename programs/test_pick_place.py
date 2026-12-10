"""Self-check without a robot: ../backend/venv/bin/python test_pick_place.py"""
import asyncio

import numpy as np

import pick_place_cubes as p
from console import Abort


def arm(px, angle, lift):
  x, y = (np.array(px) - (960, 1500)) * 0.55
  r, j1 = np.hypot(x, y) / 600, np.degrees(np.arctan2(x, -y))
  return [j1, 60 * r - lift, -30 * r + 5, 0.0, 90 - 30 * r + lift, float(p.wrap90(-angle + j1 + 12))]


rng = np.random.default_rng(1)
pts = [{"pixel": [x, y], "angle": a, "grasp": arm((x, y), a, 0), "above": arm((x, y), a, 8)}
       for (x, y), a in zip([(700, 550), (900, 550), (1150, 560), (700, 720), (930, 700), (1150, 730), (740, 900), (950, 880), (1140, 900)],
                            rng.uniform(0, 90, 9))]
m = p.Model(pts)
for px, a in (((850, 640), 20), ((1080, 820), 77), ((760, 800), 3)):
  for name, lift in (("grasp", 0), ("above", 8)):
    got, want = m.joints(px, a)[name], arm(px, a, lift)
    assert np.abs(np.subtract(got[:5], want[:5])).max() < 0.5, (got, want)
    assert abs(p.wrap90(got[5] - want[5])) < 0.5, (got, want)
assert m.inside((900, 700)) and not m.inside((300, 700))
for bad in (pts[:5], pts[:-1] + [{**pts[-1], "grasp": [40, 0, 0, 0, 0, 0]}]):
  try:
    p.Model(bad)
  except Abort:
    continue
  raise AssertionError("bad teaching accepted")

cube = lambda x, y: {"center": (x, y), "angle": 0}
assert [c["center"] for c in p.choose([cube(800, 650), cube(1000, 800), cube(1030, 830), cube(200, 200)], m, 44)] == [(800, 650)]


class Fake:
  def __init__(self, fail_at=None):
    self.log, self.fail_at = [], fail_at

  async def do(self, what):
    if len(self.log) == self.fail_at:
      raise Abort("stop")
    self.log.append(what)

  async def grip(self, opened):
    await self.do("open" if opened else "close")

  async def move(self, joints, speed, label):
    await self.do(label)


job, d = m.joints((900, 700), 10), {"observe": [0] * 6, "bin": [0] * 6}
f = Fake()
asyncio.run(p.pick(f, d, job, 10, True))
assert f.log == ["open", "Above the cube", "Down to the cube", "close", "Lift", "Observe", "To the box", "open", "Observe"]
f = Fake(fail_at=3)
try:
  asyncio.run(p.pick(f, d, job, 10, True))
except Abort:
  pass
assert len(f.log) == 3  # nothing is sent after a failure
print("ok")
