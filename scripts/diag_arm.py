"""Diagnostic: connect to SITL via pymavlink and attempt arm.
Prints pre-arm status messages to identify why arming fails.
"""
import time
from pymavlink import mavutil

print("Connecting to SITL tcp:127.0.0.1:5760 ...")
master = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
master.wait_heartbeat()
print(f"Connected! (sysid={master.target_system} compid={master.target_component})")

print("\nWaiting 5s for SITL to settle...")
time.sleep(5)

print("\n--- Pre-arm messages ---")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
    253, 0, 0, 0, 0, 0, 0  # STATUSTEXT
)

deadline = time.time() + 5
while time.time() < deadline:
    msg = master.recv_match(type=["STATUSTEXT", "SYS_STATUS"], blocking=True, timeout=1)
    if msg:
        mtype = msg.get_type()
        if mtype == "STATUSTEXT":
            print(f"  [{msg.severity}] {msg.text}")
        elif mtype == "SYS_STATUS":
            print(f"  SYS_STATUS: onboard_control_sensors_health=0x{msg.onboard_control_sensors_health:08X}")

print("\n--- Setting GUIDED mode ---")
master.set_mode_apm(4)  # GUIDED = 4
time.sleep(2)

print("--- Attempting ARM ---")
master.arducopter_arm()
time.sleep(2)

ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
if ack:
    print(f"ARM ACK: command={ack.command} result={ack.result}")
    if ack.result == 0:
        print(">>> ARM SUCCESS!")
    else:
        print(f">>> ARM REJECTED (result={ack.result})")
else:
    print(">>> No ACK received")

print("\n--- Collecting post-arm messages ---")
deadline = time.time() + 5
while time.time() < deadline:
    msg = master.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
    if msg:
        print(f"  [{msg.severity}] {msg.text}")

print("\nDone.")
