"""Read back critical params and GPS/EKF status from SITL."""

import time
from pymavlink import mavutil

print("=== PARAM & STATUS DIAGNOSTIC ===\n")

master = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
master.wait_heartbeat()
print(f"Connected (sysid={master.target_system})\n")

master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
)

PARAMS_TO_CHECK = [
    "EK3_SRC1_POSXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELXY",
    "EK3_SRC1_VELZ", "EK3_SRC1_YAW",
    "ARMING_CHECK", "BATT_MONITOR",
    "INS_USE", "INS_USE2", "INS_USE3", "INS_GYR_CAL",
    "INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z",
    "INS_ACCSCAL_X", "INS_ACCSCAL_Y", "INS_ACCSCAL_Z",
    "COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3",
    "COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z",
    "GPS_TYPE", "GPS_AUTO_CONFIG",
    "FS_THR_ENABLE", "FS_BATT_ENABLE", "FS_GCS_ENABLE",
    "EK3_ENABLE", "AHRS_EKF_TYPE",
]

print("--- Parameter Values ---")
for name in PARAMS_TO_CHECK:
    master.mav.param_request_read_send(
        master.target_system, master.target_component,
        name.encode("ascii"), -1,
    )
    msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    if msg:
        print(f"  {msg.param_id.rstrip(chr(0)):25s} = {msg.param_value}")
    else:
        print(f"  {name:25s} = ??? (no response)")
    time.sleep(0.05)

# Check GPS_RAW_INT
print("\n--- GPS Status ---")
for i in range(5):
    msg = master.recv_match(type="GPS_RAW_INT", blocking=True, timeout=3)
    if msg:
        print(f"  fix={msg.fix_type}  sats={msg.satellites_visible}  "
              f"lat={msg.lat / 1e7:.6f}  lon={msg.lon / 1e7:.6f}  "
              f"hdop={msg.eph}  vdop={msg.epv}")
        break
    print(f"  waiting for GPS_RAW_INT... ({i})")
    time.sleep(1)

# Check SYS_STATUS
print("\n--- SYS_STATUS ---")
msg = master.recv_match(type="SYS_STATUS", blocking=True, timeout=3)
if msg:
    print(f"  onboard_control_sensors_present = 0x{msg.onboard_control_sensors_present:08X}")
    print(f"  onboard_control_sensors_enabled = 0x{msg.onboard_control_sensors_enabled:08X}")
    print(f"  onboard_control_sensors_health  = 0x{msg.onboard_control_sensors_health:08X}")
    health_issues = msg.onboard_control_sensors_enabled & ~msg.onboard_control_sensors_health
    if health_issues:
        print(f"  UNHEALTHY sensors (enabled but not healthy) = 0x{health_issues:08X}")
    else:
        print(f"  All enabled sensors are HEALTHY")

# EKF details
print("\n--- EKF_STATUS_REPORT ---")
for i in range(5):
    msg = master.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=3)
    if msg:
        flags = msg.flags
        print(f"  flags=0x{flags:04X}")
        print(f"    EKF_ATTITUDE           = {bool(flags & 0x01)}")
        print(f"    EKF_VELOCITY_HORIZ     = {bool(flags & 0x02)}")
        print(f"    EKF_VELOCITY_VERT      = {bool(flags & 0x04)}")
        print(f"    EKF_POS_HORIZ_REL      = {bool(flags & 0x08)}")
        print(f"    EKF_POS_HORIZ_ABS      = {bool(flags & 0x10)}")
        print(f"    EKF_POS_VERT_ABS       = {bool(flags & 0x20)}")
        print(f"    EKF_POS_VERT_AGL       = {bool(flags & 0x40)}")
        print(f"    EKF_CONST_POS_MODE     = {bool(flags & 0x80)}")
        print(f"    EKF_PRED_POS_HORIZ_REL = {bool(flags & 0x100)}")
        print(f"    EKF_PRED_POS_HORIZ_ABS = {bool(flags & 0x200)}")
        print(f"  velocity_variance   = {msg.velocity_variance:.4f}")
        print(f"  pos_horiz_variance  = {msg.pos_horiz_variance:.4f}")
        print(f"  pos_vert_variance   = {msg.pos_vert_variance:.4f}")
        print(f"  compass_variance    = {msg.compass_variance:.4f}")
        print(f"  terrain_alt_variance= {msg.terrain_alt_variance:.4f}")
        break
    time.sleep(1)

# Collect STATUSTEXT messages for 5 seconds
print("\n--- Recent STATUSTEXT messages ---")
deadline = time.time() + 5
while time.time() < deadline:
    msg = master.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
    if msg:
        print(f"  [{msg.severity}] {msg.text}")

print("\n=== DONE ===")
