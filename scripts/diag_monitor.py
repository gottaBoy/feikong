"""Monitor GPS + EKF convergence over time."""

import time
from pymavlink import mavutil

master = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
master.wait_heartbeat()
print(f"Connected (sysid={master.target_system})")

master.mav.request_data_stream_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1,
)

t0 = time.time()
last_status = ""

print(f"{'t':>5s}  {'GPS':>4s}  {'sats':>4s}  {'lat':>12s}  {'lon':>12s}  {'EKF':>6s}  {'pvar':>8s}  notes")
print("-" * 80)

for _ in range(300):
    t = time.time() - t0

    gps = master.recv_match(type="GPS_RAW_INT", blocking=True, timeout=1)
    ekf = master.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1)

    gps_fix = gps.fix_type if gps else "?"
    sats = gps.satellites_visible if gps else "?"
    lat = f"{gps.lat / 1e7:.6f}" if gps and gps.lat != 0 else "0"
    lon = f"{gps.lon / 1e7:.6f}" if gps and gps.lon != 0 else "0"
    flags = f"0x{ekf.flags:04X}" if ekf else "?"
    pvar = f"{ekf.pos_horiz_variance:.4f}" if ekf else "?"

    notes = ""
    if ekf:
        f = ekf.flags
        if (f & 0x18) == 0x18:
            notes += "POS_OK "
        if f & 0x80:
            notes += "CONST_POS "

    # Collect any STATUSTEXT
    while True:
        st = master.recv_match(type="STATUSTEXT", blocking=False)
        if st is None:
            break
        status = st.text.rstrip()
        if status != last_status:
            notes += f"| {status} "
            last_status = status

    print(f"{t:5.0f}s  {str(gps_fix):>4s}  {str(sats):>4s}  {lat:>12s}  {lon:>12s}  {flags:>6s}  {str(pvar):>8s}  {notes}")

    if ekf and (ekf.flags & 0x3F) == 0x3F:
        print("\n*** EKF FULLY CONVERGED ***")
        break

    time.sleep(2)

print("\nDone.")
