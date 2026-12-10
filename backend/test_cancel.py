"""Self-check for calibration cancel with a fake silent Teensy: venv/bin/python test_cancel.py"""
import asyncio
import time

import server

server.CAL_FILE = server.Path("/nonexistent/cal.json")  # never touch the real one


class Silent:
  def __init__(self):
    self.sent, self.closed, self.serial_connection = [], False, self

  def _drain_pending(self):
    pass

  def send_json(self, cmd):
    self.sent.append(cmd["cmd"])

  def stop(self):
    self.sent.append("stop")

  def readline(self):
    time.sleep(0.02)
    return b""

  def disconnect(self):
    self.closed = True


async def check(cancel):
  fake = server.robot = Silent()
  server.state.update(teensy="fake", stopped=False)
  job = asyncio.create_task(server.handle({"op": "calibrate_joint", "joint": 1}))
  while not fake.sent:
    await asyncio.sleep(0.01)
  await server.handle(cancel)
  await asyncio.wait_for(job, 2)
  assert fake.sent == ["calibrate", "stop"] and fake.closed
  s = server.state
  assert server.robot is None and not s["teensy"] and not s["busy"] and not s["homing"] and not s["cal"][0]


for op in ({"op": "calibrate_cancel"}, {"op": "estop", "on": True}):  # the second run also proves restart works
  asyncio.run(check(op))
print("ok")
