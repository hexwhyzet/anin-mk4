"""Client of the running AR4 Console: programs move the arm only through it, so its limits, stop and E-stop handling apply."""
import asyncio
import json
import time

import aiohttp
import cv2
import numpy as np

URL = "http://127.0.0.1:8770"
TOLERANCE = 0.4  # deg; more than this after a move means lost steps, an E-stop or a refused command
GUARDED = ("calOff", "CalDir", "PosLim", "NegLim")  # config that moves an axis zero


class Abort(Exception):
  pass


class Console:
  async def __aenter__(self):
    self.http = aiohttp.ClientSession()
    self.ws = await self.http.ws_connect(f"{URL}/ws")
    self.state, self.stamp = None, 0
    self.reader = asyncio.create_task(self._read())
    await self._until(lambda s: True, 5)
    return self

  async def __aexit__(self, *_):
    self.reader.cancel()
    await self.ws.close()
    await self.http.close()

  async def _read(self):
    async for m in self.ws:
      self.state, self.stamp = json.loads(m.data), time.monotonic()
    self.state = None

  async def _until(self, ok, timeout):
    """Wait for a state snapshot newer than this call that satisfies ok."""
    start = time.monotonic()
    while time.monotonic() - start < timeout:
      await asyncio.sleep(0.05)
      if self.reader.done():
        raise Abort("the console disconnected")
      if self.state and self.stamp > start and ok(self.state):
        return self.state
    raise Abort("the console did not respond in time")

  async def fresh(self):
    return await self._until(lambda s: True, 5)

  async def ready(self):
    s = await self.fresh()
    if not s["teensy"] or not s["joints"]:
      raise Abort("Teensy not connected")
    if s["stopped"]:
      raise Abort("STOP is on")
    if s["busy"]:
      raise Abort(f"the console is busy: {s['busy']}")
    bad = [f"J{i + 1}" for i in range(6) if not s["cal"][i]]
    if bad:
      raise Abort(f"calibrate {', '.join(bad)} first")
    return s

  async def _command(self, cmd, done, timeout):
    before = (await self.ready())["log"][-1:]
    await self.ws.send_str(json.dumps(cmd))
    idle = 0

    def finished(s):
      nonlocal idle
      if s["stopped"] or not s["teensy"]:
        raise Abort("STOP or E-stop")
      if s["busy"]:
        idle = 0
        return False
      idle = idle or time.monotonic()
      if done(s):
        return True
      if time.monotonic() - idle > 1.5:
        raise Abort(f"command failed: {s['log'][-1]['msg'] if s['log'][-1:] != before else 'an axis did not reach its target and may have lost steps'}; joints {s['joints']}")
      return False

    return await self._until(finished, timeout)

  async def move(self, joints, speed, label="Program"):
    joints = [float(v) for v in joints]
    await self._command({"op": "move", "joints": joints, "speed": speed, "label": label},
                        lambda s: max(abs(a - b) for a, b in zip(s["joints"], joints)) < TOLERANCE, 130)

  async def grip(self, opened):
    s = await self.fresh()
    angle = int(s["config"]["GripperOpen" if opened else "GripperClosed"])
    await self._command({"op": "gripper", "angle": angle}, lambda s: s["gripper"] == angle, 15)
    await asyncio.sleep(0.8)  # the servo reports nothing, let it travel

  async def zeros(self):
    """Config values that define where the axis zeros are; taught poses are valid only for these."""
    return {k: v for k, v in (await self.fresh())["config"].items()
            if k[1] in "123456" and k[0] == "J" and "Soft" not in k and k.endswith(GUARDED)}

  async def frame(self, camera="Global Shutter Camera"):
    """A settled frame: the camera starts with the first viewer and needs a moment for exposure."""
    timeout = aiohttp.ClientTimeout(total=30)
    async with self.http.get(f"{URL}/cam/{camera}", timeout=timeout) as r:
      if r.status != 200:
        raise Abort(f"camera '{camera}' is unavailable")
      buf, seen, last = b"", 0, None
      while seen < 45:
        chunk = await r.content.read(1 << 18)
        if not chunk:
          raise Abort("the camera stream was interrupted")
        buf += chunk
        *frames, buf = buf.split(b"\xff\xd9")
        seen += len(frames)
        last = frames[-1] if frames else last
    img = cv2.imdecode(np.frombuffer(last[last.index(b"\xff\xd8"):] + b"\xff\xd9", np.uint8), cv2.IMREAD_COLOR)
    if img is None:
      raise Abort("could not decode the frame")
    return img
