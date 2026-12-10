"""Self-check for save_config on a temp copy of ARconfig.json: venv/bin/python test_config.py"""
import importlib.util
import json
import shutil
import tempfile
from pathlib import Path

spec = importlib.util.spec_from_file_location("server", Path(__file__).parent / "server.py")
server = importlib.util.module_from_spec(spec)
spec.loader.exec_module(server)

tmp = Path(tempfile.mkdtemp()) / "ARconfig.json"
shutil.copy(server.CONFIG, tmp)
server.CONFIG = tmp
before = json.loads(tmp.read_text())

server.save_config({"J1PosLim": 160, "J1NegLim": "150.5", "J2calOff": -1.5, "J3CalDir": "0", "J4CalStatVal": 1})
after = json.loads(tmp.read_text())
assert after["J1PosLim"] == "160" and after["J1NegLim"] == "150.5"
assert after["J2calOff"] == -1.5 and after["J3CalDir"] == "0" and after["J4CalStatVal"] == 1
assert {k: v for k, v in after.items() if k not in ("J1PosLim", "J1NegLim", "J2calOff", "J3CalDir", "J4CalStatVal")} == \
       {k: v for k, v in before.items() if k not in ("J1PosLim", "J1NegLim", "J2calOff", "J3CalDir", "J4CalStatVal")}

for bad in ({"J1DriveMS": 8}, {"J1PosLim": "abc"}, {"J1PosLim": 999}, {"J1CalDir": "2"},
            {"J1CalStatVal": True}, {"J2PosLim": -70, "J2NegLim": 60}, {"J1calOff": float("nan")},
            {"GripperOpen": 46}, {"GripperOpen": 12.5}, {"GripperOpen": 5, "GripperClosed": 5}):
  try:
    server.save_config(bad)
  except ValueError:
    continue
  raise AssertionError(f"accepted {bad}")
assert json.loads(tmp.read_text()) == after  # rejected changes left the file untouched

server.save_config({"GripperClosed": "3", "GripperOpen": 30.0})
grip = json.loads(tmp.read_text())
assert grip["GripperClosed"] == 3 and grip["GripperOpen"] == 30
print("ok")
