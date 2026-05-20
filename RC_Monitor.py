import time
from pymavlink import mavutil

PORT = "COM11"
BAUD = 115200 #57600

print("Connecting to PX4...")

master = mavutil.mavlink_connection(
    PORT,
    baud=BAUD,
    autoreconnect=True,
    robust_parsing=True
)

# -------- SAFE HEARTBEAT WAIT --------
print("Waiting for heartbeat...")
while True:
    msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
    if msg:
        break

print("Connected to PX4")
print("\n--- RC + Motor + Status Monitor ---")
print("Move RC sticks to see live values")
print("Press CTRL+C to stop\n")

try:
    while True:
        # RC Input
        rc_msg = master.recv_match(type='RC_CHANNELS', blocking=False)
        # ESC Output
        servo_msg = master.recv_match(type='SERVO_OUTPUT_RAW', blocking=False)
        # Attitude: Roll, Pitch, Yaw (rad)
        attitude_msg = master.recv_match(type='ATTITUDE', blocking=False)
        # Position and Altitude
        gps_msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        # VFR_HUD: Airspeed, Groundspeed, Heading, Throttle
        hud_msg = master.recv_match(type='VFR_HUD', blocking=False)

        if rc_msg:
            print(
                f"RC IN | "
                f"Roll(CH1): {rc_msg.chan1_raw:4d}  "
                f"Pitch(CH2): {rc_msg.chan2_raw:4d}  "
                f"Throttle(CH3): {rc_msg.chan3_raw:4d}  "
                f"Yaw(CH4): {rc_msg.chan4_raw:4d}"
            )

        if servo_msg:
            print(
                f"ESC PWM | "
                f"M1:{servo_msg.servo1_raw:4d} "
                f"M2:{servo_msg.servo2_raw:4d} "
                f"M3:{servo_msg.servo3_raw:4d} "
                f"M4:{servo_msg.servo4_raw:4d}"
            )

        if attitude_msg:
            # Convert rad → deg for easier reading
            roll_deg  = attitude_msg.roll * 180 / 3.14159
            pitch_deg = attitude_msg.pitch * 180 / 3.14159
            yaw_deg   = attitude_msg.yaw * 180 / 3.14159
            print(f"ATTITUDE | Roll:{roll_deg:6.2f}° Pitch:{pitch_deg:6.2f}° Yaw:{yaw_deg:6.2f}°")

        if gps_msg:
            altitude_m = gps_msg.relative_alt / 1000.0  # mm → m
            lat  = gps_msg.lat / 1e7
            lon  = gps_msg.lon / 1e7
            print(f"POSITION | Lat:{lat:.6f} Lon:{lon:.6f} Alt:{altitude_m:.2f} m")

        if hud_msg:
            print(f"HUD | Throttle:{hud_msg.throttle}% Heading:{hud_msg.heading}° Groundspeed:{hud_msg.groundspeed} m/s")

        time.sleep(0.005)  # 20 Hz update rate

except KeyboardInterrupt:
    print("\nMonitoring stopped")
