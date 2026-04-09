"""Diagnostic: check what MAVLink messages SITL is actually sending."""
import time
from pymavlink import mavutil

print("Connecting to SITL tcp:127.0.0.1:5760 ...")
master = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
master.wait_heartbeat()
print(f"Connected! (sysid={master.target_system})")

print("\nRequesting data streams...")
master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
)
time.sleep(2)

print("\n--- Collecting messages for 5 seconds ---")
msg_types = {}
deadline = time.time() + 5
while time.time() < deadline:
    msg = master.recv_msg()
    if msg:
        t = msg.get_type()
        msg_types[t] = msg_types.get(t, 0) + 1

print("\nMessage types received:")
for t, count in sorted(msg_types.items(), key=lambda x: -x[1]):
    print(f"  {t:30s}  {count:4d}")

print("\n--- Checking cached messages ---")
for key in ["LOCAL_POSITION_NED", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "SYS_STATUS"]:
    m = master.messages.get(key)
    if m:
        if key == "LOCAL_POSITION_NED":
            print(f"  {key}: x={m.x:.2f} y={m.y:.2f} z={m.z:.2f}")
        elif key == "GLOBAL_POSITION_INT":
            print(f"  {key}: lat={m.lat/1e7:.6f} lon={m.lon/1e7:.6f} alt_rel={m.relative_alt/1000:.1f}m")
        elif key == "GPS_RAW_INT":
            print(f"  {key}: fix_type={m.fix_type} satellites={m.satellites_visible}")
        elif key == "SYS_STATUS":
            print(f"  {key}: battery_remaining={m.battery_remaining}%")
    else:
        print(f"  {key}: NOT RECEIVED")

print("\nDone.")
