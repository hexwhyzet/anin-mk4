"""Self-check for keeping the calibration over a restart: venv/bin/python test_calstore.py"""
import asyncio
import json
import tempfile
from pathlib import Path

import server

tmp = Path(tempfile.mkdtemp())
server.CAL_FILE = tmp / "cal.json"
cfg = server.load_cfg()
server.CONFIG = tmp / "ARconfig.json"
server.CONFIG.write_text(json.dumps(cfg))
J = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def calibrated():
  server.state.update(joints=list(J), cal=[True] * 6 + [False] * 3, calibrated=True, stopped=False, busy=None)
  server.store_calibration(7)


def restart(session=7, joints=J):
  server.state.update(joints=list(joints), cal=[False] * 9, calibrated=False, stopped=False)
  server.restore_calibration(session)
  ok = server.state["calibrated"]
  assert ok == all(server.state["cal"][:6]) == server.state["stopped"] == server.CAL_FILE.exists()
  return ok


calibrated()
assert restart() and restart([7][0], [1.01, *J[1:]])
for bad in ({"session": 8}, {"session": None}, {"joints": [1.2, *J[1:]]}, {"joints": J[:5]}):
  calibrated()
  assert not restart(**bad), bad
  assert not restart()  # forgotten for good
calibrated()
server.CONFIG.write_text(json.dumps({**cfg, "J3calOff": 9}))
assert not restart()
server.CONFIG.write_text(json.dumps(cfg))
server.CAL_FILE.write_text("{")
assert not restart()

calibrated()  # an E-stop, a lost port or a cancelled calibration all end in drop()
server.drop("teensy", "test")
assert not server.CAL_FILE.exists()

server.robot = object()
seen = []
calibrated()
asyncio.run(server.run_job("x", server.robot_exec, lambda: seen.append(server.CAL_FILE.exists())))
assert seen == [False]  # killed in the middle of a move there is nothing to restore

server.teensy_update_params = lambda: None
calibrated()
asyncio.run(server.handle({"op": "save_config", "changes": {"J2calOff": 1.25, "J4SoftPosLim": 100}}))
assert [i for i in range(6) if not server.state["cal"][i]] == [1] and not server.state["calibrated"]
server.teensy_set_position = lambda j: None
calibrated()
asyncio.run(server.handle({"op": "force_position", "which": "rest"}))
assert not any(server.state["cal"])
server.store_calibration(7)
assert not server.CAL_FILE.exists()
print("ok")
