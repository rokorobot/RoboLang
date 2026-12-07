# ruff: noqa
"""Check the /cmd_vel watchdog in wbc_g1_ros2 (docs/evidence/isaac-backend-phase2.md, H30). Reads the oracle.

    EXP=backends/isaac_os/scripts/check_watchdog.py bash backends/isaac_os/scripts/run_scene.sh e_park_amr OUT

Publishes vx = 0.3 on /cmd_vel for 3 s, then goes silent (no zero sent, as if the commanding program had died) and
watches the pelvis for 5 s. Passes when the robot has stopped: under 0.05 m moved in the last 2 s. Without the watchdog
the WBC keeps the last command and the robot walks on at about 0.3 m/s. Writes OUT/exp/watchdog.json.
"""
import json, math, sys, time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist

out_run = Path(sys.argv[1])
out = out_run / "exp"
out.mkdir(parents=True, exist_ok=True)


def pelvis():
    o = json.loads((out_run / "oracle.jsonl").read_text())
    return o["sim_time"], o["pelvis"]["pos"][0], o["pelvis"]["pos"][1], o.get("fallen")


rclpy.init()
node = rclpy.create_node("robolang_watchdog_check")
pub = node.create_publisher(Twist, "/cmd_vel", 10)
msg = Twist()
track = []
t_end = time.monotonic() + 3.0
while time.monotonic() < t_end:
    msg.linear.x = 0.3
    pub.publish(msg)
    time.sleep(0.02)
silent_at = pelvis()
t_end = time.monotonic() + 5.0
while time.monotonic() < t_end:  # silent: nothing published
    track.append(pelvis())
    time.sleep(0.1)
last = [p for p in track if p[0] >= track[-1][0] - 2.0]
moved = math.hypot(last[-1][1] - last[0][1], last[-1][2] - last[0][2])
result = {"silent_at": silent_at, "end": track[-1], "moved_last_2s_m": round(moved, 3), "passes": moved < 0.05,
          "fallen": track[-1][3]}
(out / "watchdog.json").write_text(json.dumps(result, indent=1))
print(json.dumps(result), flush=True)
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if result["passes"] else 1)
