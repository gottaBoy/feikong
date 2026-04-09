"""Full diagnostic: connect → reliable param set → wait EKF → arm → fly."""

import time
from pymavlink import mavutil


SITL_PARAMS = {
    "ARMING_CHECK":    0,
    "FS_THR_ENABLE":   0,
    "FS_BATT_ENABLE":  0,
    "FS_GCS_ENABLE":   0,
    "BATT_MONITOR":    0,
    "BATT_FS_LOW_ACT": 0,
    "BATT_FS_CRT_ACT": 0,
    "EK3_IMU_MASK":    1,
    "INS_USE2":        0,
    "INS_USE3":        0,
    "INS_GYR_CAL":     0,
    "EK3_SRC1_POSXY":  3,
    "EK3_SRC1_POSZ":   1,
    "EK3_SRC1_VELXY":  3,
    "EK3_SRC1_VELZ":   3,
    "EK3_SRC1_YAW":    1,
}


def drain_all(master):
    """Drain all buffered messages."""
    while master.recv_match(blocking=False):
        pass


def set_param_reliable(master, name: str, value: float) -> bool:
    """Set param and verify by name-matched readback."""
    for attempt in range(3):
        drain_all(master)
        master.mav.param_set_send(
            master.target_system,
            master.target_component,
            name.encode("ascii"),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        deadline = time.time() + 2
        while time.time() < deadline:
            msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg and msg.param_id.rstrip("\0") == name:
                if abs(msg.param_value - value) < 0.01:
                    return True
                break
    return False


def read_param_reliable(master, name: str) -> float | None:
    """Read param with name-matched verification."""
    for attempt in range(3):
        drain_all(master)
        master.mav.param_request_read_send(
            master.target_system, master.target_component,
            name.encode("ascii"), -1,
        )
        deadline = time.time() + 2
        while time.time() < deadline:
            msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg and msg.param_id.rstrip("\0") == name:
                return msg.param_value
    return None


def collect_acks(master, seconds=2):
    results = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        msg = master.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=0.5)
        if msg is None:
            continue
        if msg.get_type() == "COMMAND_ACK":
            results.append(f"ACK: cmd={msg.command} result={msg.result}")
        elif msg.get_type() == "STATUSTEXT":
            results.append(f"STATUS: [{msg.severity}] {msg.text}")
    return results


# ──────────────────────────────────────
print("=" * 50)
print("  FULL SITL DIAGNOSTIC")
print("=" * 50)

# 1. Connect
print("\n1. Connecting tcp:127.0.0.1:5760 ...")
master = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
master.wait_heartbeat()
print(f"   OK  sysid={master.target_system}")

master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
)

# Wait for initial param broadcast to settle
print("   Waiting 10s for initial broadcast to settle ...")
time.sleep(10)
drain_all(master)

# 2. Set all SITL params reliably
print("\n2. Setting SITL params (with name-verified ACK) ...")
for name, value in SITL_PARAMS.items():
    ok = set_param_reliable(master, name, value)
    print(f"   {name:20s} = {value:4g}  {'OK' if ok else 'FAIL'}")

# 3. Force EKF reinit by toggling AHRS_EKF_TYPE (3→2→3)
# This makes EKF3 re-read EK3_SRC1_POSXY and reinitialize its lanes.
print("\n3. Forcing EKF reinit (AHRS_EKF_TYPE 3→2→3) ...")
set_param_reliable(master, "AHRS_EKF_TYPE", 2)
print("   Switched to DCM, waiting 3s ...")
time.sleep(3)
set_param_reliable(master, "AHRS_EKF_TYPE", 3)
print("   Switched back to EKF3, waiting 5s ...")
time.sleep(5)
drain_all(master)

# Verify critical params
print("\n   Verifying params ...")
for name in ["ARMING_CHECK", "EK3_SRC1_POSXY", "EK3_SRC1_POSZ", "EK3_IMU_MASK", "BATT_MONITOR"]:
    val = read_param_reliable(master, name)
    print(f"   {name:20s} = {val}")

# 4. Wait for GPS fix
print("\n4. Waiting for GPS fix ...")
home_lat = home_lon = None
t0 = time.time()
for i in range(120):
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
    if msg and abs(msg.lat) > 1000:
        home_lat = msg.lat / 1e7
        home_lon = msg.lon / 1e7
        elapsed = time.time() - t0
        print(f"   GPS OK  ({elapsed:.0f}s)  home=({home_lat:.6f}, {home_lon:.6f})")
        break
    if i % 10 == 0:
        print(f"   waiting ... {i}s")
else:
    print("   FAILED: no GPS after 120s")
    exit(1)

# 5. Wait for EKF convergence
EKF_GOOD = 0x3F
print(f"\n5. Waiting for EKF convergence (need 0x{EKF_GOOD:04X}) ...")
t0 = time.time()
for i in range(120):
    ekf = master.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=2)
    flags = ekf.flags if ekf else 0
    if (flags & EKF_GOOD) == EKF_GOOD:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_GET_HOME_POSITION, 0,
            0, 0, 0, 0, 0, 0, 0,
        )
        hp = master.recv_match(type="HOME_POSITION", blocking=True, timeout=2)
        if hp and abs(hp.latitude) > 1000:
            elapsed = time.time() - t0
            print(f"   EKF converged  ({elapsed:.0f}s)  flags=0x{flags:04X}")
            break
    if i % 5 == 0:
        bits = []
        if flags & 0x01: bits.append("ATT")
        if flags & 0x02: bits.append("VH")
        if flags & 0x04: bits.append("VV")
        if flags & 0x08: bits.append("PH_REL")
        if flags & 0x10: bits.append("PH_ABS")
        if flags & 0x20: bits.append("PV_ABS")
        if flags & 0x80: bits.append("CONST_POS")
        print(f"   {i}s  flags=0x{flags:04X}  [{' '.join(bits)}]")
else:
    print(f"   WARNING: EKF timeout (flags=0x{flags:04X})")

# Show state
hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
if hb:
    print(f"   State: mode={hb.custom_mode}  armed={bool(hb.base_mode & 128)}")

# 6. GUIDED mode
print("\n6. Setting GUIDED mode ...")
master.set_mode_apm(4)
time.sleep(2)
hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
if hb:
    print(f"   mode={hb.custom_mode}  (4=GUIDED)")

# 7. Arm
print("\n7a. Normal arm ...")
drain_all(master)
master.arducopter_arm()
acks = collect_acks(master, seconds=3)
for a in acks:
    print(f"   {a}")
hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
armed = bool(hb.base_mode & 128) if hb else False
print(f"   armed={armed}")

if not armed:
    print("\n7b. Force arm ...")
    drain_all(master)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1, 21196, 0, 0, 0, 0, 0,
    )
    acks = collect_acks(master, seconds=3)
    for a in acks:
        print(f"   {a}")
    hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
    armed = bool(hb.base_mode & 128) if hb else False
    print(f"   armed={armed}")

if not armed:
    print("\n*** ARM FAILED ***")
    exit(1)

# 8. Takeoff
print("\n8. Takeoff to 5m ...")
drain_all(master)
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
    0, 0, 0, 0, 0, 0, 5,
)
acks = collect_acks(master, seconds=2)
for a in acks:
    print(f"   {a}")

# 9. Monitor altitude
print("\n9. Monitoring altitude ...")
for i in range(15):
    time.sleep(1)
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
    if msg:
        alt_rel = msg.relative_alt / 1000.0
        d_n = (msg.lat / 1e7 - home_lat) * 111320
        d_e = (msg.lon / 1e7 - home_lon) * 111320 * 0.857
        print(f"   t={i + 1:2d}s  alt={alt_rel:5.1f}m  N={d_n:6.1f}m  E={d_e:6.1f}m")

# 10. Goto
print("\n10. Goto: 6m north, 4m east, 5m alt ...")
target_lat = home_lat + 6.0 / 111320
target_lon = home_lon + 4.0 / (111320 * 0.857)
target_lat_int = int(target_lat * 1e7)
target_lon_int = int(target_lon * 1e7)
print(f"   target=({target_lat:.6f}, {target_lon:.6f})")

# 11. Fly to target (re-send position target each second)
print("\n11. Monitoring flight ...")
for i in range(20):
    master.mav.set_position_target_global_int_send(
        0,
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        target_lat_int, target_lon_int, 5.0,
        0, 0, 0,
        0, 0, 0,
        0, 0,
    )
    time.sleep(1)
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
    if msg:
        alt_rel = msg.relative_alt / 1000.0
        d_n = (msg.lat / 1e7 - home_lat) * 111320
        d_e = (msg.lon / 1e7 - home_lon) * 111320 * 0.857
        print(f"   t={i + 1:2d}s  alt={alt_rel:5.1f}m  N={d_n:6.1f}m  E={d_e:6.1f}m")
    # print STATUSTEXT if available
    while True:
        st = master.recv_match(type="STATUSTEXT", blocking=False)
        if not st:
            break
        print(f"   STATUS: [{st.severity}] {st.text}")

# 12. Land
print("\n12. Landing ...")
master.set_mode_apm(9)
time.sleep(5)

print("\n=== DONE ===")
