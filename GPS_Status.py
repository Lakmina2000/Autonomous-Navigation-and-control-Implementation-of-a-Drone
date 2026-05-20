import time
from pymavlink import mavutil

# ----------------- CONFIG -----------------
PORT = "COM11"
BAUD = 115200
UPDATE_RATE = 0.5  # 2 Hz

# ----------------- CONNECT -----------------
print("Connecting to PX4...")
master = mavutil.mavlink_connection(PORT, baud=BAUD)

# -------- SAFE HEARTBEAT WAIT --------
print("Waiting for heartbeat...")
while True:
    try:
        msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
        if msg:
            print("Heartbeat received! Connected to PX4")
            break
    except Exception as e:
        print("Waiting for heartbeat...", e)
        time.sleep(1)

print("\n--- GPS + Magnetometer Monitor ---")
print("Press CTRL+C to stop\n")

# ----------------- MONITOR LOOP -----------------
try:
    while True:
        # ----- GPS -----
        gps_msg = master.recv_match(type='GPS_RAW_INT', blocking=False)
        if gps_msg:
            fix_type = getattr(gps_msg,'fix_type',0)
            sats = getattr(gps_msg,'satellites_visible',0)
            lat = getattr(gps_msg,'lat',0)/1e7
            lon = getattr(gps_msg,'lon',0)/1e7
            alt = getattr(gps_msg,'alt',0)/1000
            print(f"GPS | FixType:{fix_type} Satellites:{sats} Lat:{lat:.6f} Lon:{lon:.6f} Alt:{alt:.2f} m")

        # ----- Magnetometer -----
        mag_msg = master.recv_match(type='SCALED_IMU2', blocking=False)
        if mag_msg:
            mag_x = getattr(mag_msg,'xmag', None)
            mag_y = getattr(mag_msg,'ymag', None)
            mag_z = getattr(mag_msg,'zmag', None)
            if mag_x is not None:
                print(f"Magnetometer | X:{mag_x} Y:{mag_y} Z:{mag_z}")

        time.sleep(UPDATE_RATE)

except KeyboardInterrupt:
    print("\nMonitoring stopped")
