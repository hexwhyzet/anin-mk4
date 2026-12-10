"""Self-check: after J5 calibration the console moves J5 to 0 unless cancelled: venv/bin/python test_j5_home.py"""
import server

server.CAL_FILE = server.Path("/nonexistent/cal.json")  # never touch the real one

moves = []
server._ask_calibration = lambda cmd, timeout: '{"msg":"robot_pos","j":[1,2,3,4,45,6],"pose":[0,0,0,0,0,0,0,0,0]}'
server.teensy_move = lambda joints, speed: moves.append(joints)
j5, j4, none = [0, 0, 0, 0, 1, 0, 0, 0, 0], [0, 0, 0, 1, 0, 0, 0, 0, 0], [0] * 9
server.teensy_calibrate(j5, none)
assert moves == [[1, 2, 3, 4, 0, 6]]
server.teensy_calibrate(j4, none)
server.cal_cancel.set()
server.teensy_calibrate(j5, none)
assert len(moves) == 1

sent = []
server.cal_cancel.clear()
server._ask_calibration = lambda cmd, timeout, reply=server._ask_calibration: sent.append((cmd["cmd"], cmd["calibrate"])) or reply(cmd, timeout)
j6 = [0, 0, 0, 0, 0, 1, 0, 0, 0]
server.teensy_calibrate(j4, j5, j6)
assert sent == [("calibrate", j4), ("calibrate_stage2", j5), ("calibrate_stage2", j6)]
assert len(moves) == 2 and server.state["homing"] is None

# one axis recalibrated after its offset changed completes the set again
import asyncio  # noqa: E402

server.robot = object()
server.state.update(teensy="f", joints=[0.0] * 6, stopped=False, busy=None, cal=[True] * 5 + [False] * 4, calibrated=False)
asyncio.run(server.handle({"op": "calibrate_joint", "joint": 6}))
assert server.state["cal"][5] and server.state["calibrated"]
print("ok")
