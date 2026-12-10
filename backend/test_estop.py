"""Self-check: an E-stop reply is not taken as a finished move: venv/bin/python test_estop.py"""
import server

server.CAL_FILE = server.Path("/nonexistent/cal.json")  # never touch the real one

closed = []
server.robot = type("R", (), {"disconnect": lambda self: closed.append(1)})()
server.state.update(teensy="fake", joints=[0] * 6, calibrated=True, cal=[True] * 9, stopped=False)
reply = '{"msg":"robot_pos","j":[160,0,0,0,0,0],"pose":[0,0,0,0,0,0,0,0,0],"flag":"%s"}'
try:
  server._apply_reply(reply % "EB")
except RuntimeError:
  pass
else:
  raise AssertionError("E-stop reply accepted")
s = server.state
assert closed and server.robot is None and s["stopped"] and s["joints"] is None and not any(s["cal"])
server._apply_reply(reply % "")
assert s["joints"][0] == 160
print("ok")
