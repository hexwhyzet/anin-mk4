"""Self-check for working limits on a temp config: venv/bin/python test_limits.py"""
import asyncio
import json
import tempfile
from pathlib import Path

import server

server.CAL_FILE = server.Path("/nonexistent/cal.json")  # never touch the real one

cfg = server.load_cfg()
for k in [k for k in cfg if "Soft" in k]:
  del cfg[k]
server.CONFIG = Path(tempfile.mkdtemp()) / "ARconfig.json"
server.CONFIG.write_text(json.dumps(cfg))
assert server.limits(cfg)[0] == [-float(cfg["J1NegLim"]), float(cfg["J1PosLim"])]  # unset: full travel

server.save_config({"J1SoftNegLim": 90, "J1SoftPosLim": 90})
new = server.load_cfg()
assert server.limits(new)[0] == [-90, 90] and new["J1PosLim"] == cfg["J1PosLim"] and new["J1NegLim"] == cfg["J1NegLim"]
for bad in ({"J1SoftPosLim": 200}, {"J1SoftPosLim": -95}):
  try:
    server.save_config(bad)
  except ValueError:
    continue
  raise AssertionError(f"accepted {bad}")

moves = []
server.robot = object()
server.teensy_move = lambda joints, speed: moves.append(joints[0])


def jog(cur, delta):
  moves.clear()
  server.state.update(joints=[cur, 0, 0, 0, 0, 0], stopped=False, busy=None)
  asyncio.run(server.handle({"op": "jog", "joint": 1, "delta": delta}))
  return list(moves)


assert jog(0, 30) == [30] and jog(80, 30) == [90] and jog(-80, -30) == [-90]
assert jog(120, 5) == [120] and jog(120, -5) == [115]
server.save_config({"J1SoftNegLim": -10})  # minimum +10°: Home (0) is outside
moves.clear()
asyncio.run(server.handle({"op": "home"}))
assert moves == []

server.teensy_move = lambda joints, speed: moves.append(joints)
server.save_config({"J1SoftNegLim": 90})


def move(joints):
  moves.clear()
  asyncio.run(server.handle({"op": "move", "joints": joints}))
  return list(moves)


assert move([10, 0, 0, 0, 0, 0]) == [[10, 0, 0, 0, 0, 0]]
assert move([91, 0, 0, 0, 0, 0]) == [] and move([float("nan"), 0, 0, 0, 0, 0]) == [] and move([0] * 5) == []
server.state["stopped"] = True
assert move([0] * 6) == []
print("ok")
