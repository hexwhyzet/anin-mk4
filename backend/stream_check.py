"""Manual check, MOVES THE ROBOT: does `stop` interrupt a streamed joint move?

Stop the console first (one program per port), clear the area, keep a hand on the E-stop. J1 turns up to +20° at 5 %.
Run: venv/bin/python stream_check.py
"""
import json
import sys
import time

from serial.tools import list_ports

import server

STEP, SPEED, STOP_AFTER = 20, 5, 2.0  # deg, %, s


def wait(r, ok, timeout):
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    line = server._line(r)
    if line and not r._handle_telemetry(line):
      print("<", line[:160])
      if ok(line):
        return line
  raise TimeoutError("no reply from the Teensy")


port = next((p.device for p in list_ports.comports() if p.vid == server.TEENSY_VID), None) or sys.exit("Teensy not found")
if input(f"J1 will move +{STEP}°. Is the area clear and your hand on the E-stop? [yes] ").strip() != "yes":
  sys.exit("canceled")
server.teensy_connect(port)  # sends the same parameters as the console
r, start = server.robot, list(server.state["joints"])
hi = server.limits(server.load_cfg())[0][1]
if start[0] + STEP > hi:
  sys.exit(f"J1 {start[0]:.1f}° is too close to the {hi}° limit")
target = [start[0] + STEP, *start[1:]]
try:
  r.spline_start()
  wait(r, lambda l: l == "SL", 3)
  r.send_json({"cmd": "move_joints", "q": 1, "j": target + server.state["pose"][6:9], "spd": SPEED, "spd_type": "percent",
               "acc": 10, "dec": 10, "ramp": 10, "loop_mode": "000000"})
  wait(r, lambda l: '"ack"' in l, 3)
  time.sleep(STOP_AFTER)
  t = time.monotonic()
  r.stop()
  line = wait(r, server._is_reply, 10)
  took, j1 = time.monotonic() - t, json.loads(line)["j"][0]
finally:
  r.stop()  # also leaves the stream if anything above failed
  r.disconnect()
moved = j1 - start[0]
print(f"J1 moved {moved:.2f}° of {STEP}°, stop answered in {took:.2f} s")
print("RESULT:", "stop works mid-move" if 0.5 < moved < STEP - 0.5 and took < 0.3 else "NOT confirmed")
