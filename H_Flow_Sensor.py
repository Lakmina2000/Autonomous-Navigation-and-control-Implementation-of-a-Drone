#!/usr/bin/env python3
"""
Holybro H-Flow Sensor Test Tool
================================
Reads ALL available sensor data from the H-Flow connected to Pixhawk:
  - OPTICAL_FLOW_RAD  : Flow X/Y, integrated gyro, quality, distance
  - DISTANCE_SENSOR   : ToF distance (AFBR-S50LV85D)
  - SCALED_IMU2       : Onboard IMU (ICM-42688-P) accel + gyro
  - SYS_STATUS        : Sensor health/enabled flags

Requirements:
    pip install pymavlink

Usage:
    python hflow_sensor_test.py
    Then select COM port and baud rate.
"""

import sys
import time
import threading
from datetime import datetime

try:
    from pymavlink import mavutil
except ImportError:
    print("ERROR: pymavlink not installed.")
    print("Run: pip install pymavlink")
    sys.exit(1)

# ============================================================================
# CONFIGURATION
# ============================================================================

# MAVLink message request rates (Hz)
FLOW_RATE_HZ     = 25
DISTANCE_RATE_HZ = 25
IMU_RATE_HZ      = 25
STATUS_RATE_HZ   = 2

# Display refresh rate
DISPLAY_RATE_HZ  = 10

# ============================================================================
# DATA STORE - holds latest values from all messages
# ============================================================================

class SensorData:
    def __init__(self):
        # --- OPTICAL_FLOW_RAD ---
        self.flow_timestamp_us    = 0       # us since boot
        self.flow_integration_time_us = 0   # Integration window
        self.flow_integrated_x    = 0.0     # Radians around X (roll)
        self.flow_integrated_y    = 0.0     # Radians around Y (pitch)
        self.flow_integrated_xgyro = 0.0    # Gyro X integrated (rad)
        self.flow_integrated_ygyro = 0.0    # Gyro Y integrated (rad)
        self.flow_integrated_zgyro = 0.0    # Gyro Z integrated (rad)
        self.flow_temperature_cdeg = 0      # Temperature (centi-deg C)
        self.flow_quality         = 0       # 0=bad, 255=best
        self.flow_ground_distance = 0.0     # Distance to ground (m)
        self.flow_time_delta_distance_us = 0
        self.flow_sensor_id       = 0
        self.flow_received        = False
        self.flow_last_time       = 0.0
        self.flow_hz              = 0.0

        # --- DISTANCE_SENSOR ---
        self.dist_timestamp_ms    = 0
        self.dist_min_distance_cm = 0       # Sensor min range
        self.dist_max_distance_cm = 0       # Sensor max range
        self.dist_current_distance_cm = 0   # Measured distance
        self.dist_type            = 0       # Sensor type enum
        self.dist_id              = 0
        self.dist_orientation     = 0       # MAV_SENSOR_ORIENTATION
        self.dist_covariance      = 0
        self.dist_received        = False
        self.dist_last_time       = 0.0
        self.dist_hz              = 0.0

        # --- SCALED_IMU2 (H-Flow onboard IMU) ---
        self.imu_timestamp_ms     = 0
        self.imu_xacc             = 0       # mg (milli-g)
        self.imu_yacc             = 0
        self.imu_zacc             = 0
        self.imu_xgyro            = 0       # mrad/s
        self.imu_ygyro            = 0
        self.imu_zgyro            = 0
        self.imu_xmag             = 0       # mgauss
        self.imu_ymag             = 0
        self.imu_zmag             = 0
        self.imu_temperature_cdeg = 0
        self.imu_received         = False
        self.imu_last_time        = 0.0
        self.imu_hz               = 0.0

        # --- SYS_STATUS ---
        self.sys_sensors_present  = 0       # Bitmask present
        self.sys_sensors_enabled  = 0       # Bitmask enabled
        self.sys_sensors_health   = 0       # Bitmask healthy
        self.sys_received         = False

        # Hz counters
        self._flow_count  = 0
        self._dist_count  = 0
        self._imu_count   = 0
        self._hz_last_time = time.time()

    def update_hz(self):
        now = time.time()
        dt = now - self._hz_last_time
        if dt >= 1.0:
            self.flow_hz = self._flow_count / dt
            self.dist_hz = self._dist_count / dt
            self.imu_hz  = self._imu_count  / dt
            self._flow_count = 0
            self._dist_count = 0
            self._imu_count  = 0
            self._hz_last_time = now


data = SensorData()
running = True

# ============================================================================
# CONNECTION SETUP
# ============================================================================

def get_connection():
    print("\n" + "="*65)
    print("  HOLYBRO H-FLOW SENSOR TEST TOOL")
    print("="*65)
    print("\nConnection type:")
    print("  1. USB Serial (Pixhawk via USB)")
    print("  2. UDP Simulator")
    choice = input("\nSelect (1/2) [1]: ").strip() or "1"

    if choice == "2":
        port = input("UDP port [14550]: ").strip() or "14550"
        return f"udpin:localhost:{port}", 0

    # Serial
    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        if ports:
            print("\nAvailable COM ports:")
            for i, p in enumerate(ports, 1):
                print(f"  {i}. {p.device}  -  {p.description}")
            sel = input(f"\nSelect port (1-{len(ports)}): ").strip()
            if sel.isdigit() and 1 <= int(sel) <= len(ports):
                com = ports[int(sel)-1].device
            else:
                com = input("Enter COM port: ").strip()
        else:
            com = input("Enter COM port (e.g. COM3 or /dev/ttyUSB0): ").strip()
    except ImportError:
        com = input("Enter COM port (e.g. COM3 or /dev/ttyUSB0): ").strip()

    print("\nBaud rate:")
    print("  1. 57600  (default Pixhawk TELEM)")
    print("  2. 115200")
    print("  3. 921600 (fast)")
    b = input("Select [1]: ").strip() or "1"
    baud = {"1": 57600, "2": 115200, "3": 921600}.get(b, 57600)

    return com, baud


# ============================================================================
# REQUEST SENSOR STREAMS FROM PIXHAWK
# ============================================================================

def request_streams(master):
    """Ask Pixhawk to send sensor data at desired rates"""
    print("\nRequesting sensor data streams...")

    def req(msg_id, rate):
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            int(1e6 / rate),  # interval in microseconds
            0, 0, 0, 0, 0
        )
        time.sleep(0.05)

    # OPTICAL_FLOW_RAD  (ID 106)
    req(106, FLOW_RATE_HZ)
    # DISTANCE_SENSOR   (ID 132)
    req(132, DISTANCE_RATE_HZ)
    # SCALED_IMU2       (ID 116)
    req(116, IMU_RATE_HZ)
    # SYS_STATUS        (ID  1)
    req(1,   STATUS_RATE_HZ)

    print(f"  ✓ OPTICAL_FLOW_RAD  → {FLOW_RATE_HZ}Hz")
    print(f"  ✓ DISTANCE_SENSOR   → {DISTANCE_RATE_HZ}Hz")
    print(f"  ✓ SCALED_IMU2       → {IMU_RATE_HZ}Hz")
    print(f"  ✓ SYS_STATUS        → {STATUS_RATE_HZ}Hz")


# ============================================================================
# MESSAGE RECEIVER THREAD
# ============================================================================

def receiver_thread(master):
    global running, data

    while running:
        try:
            msg = master.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue

            mtype = msg.get_type()

            # ---- Optical Flow ----
            if mtype == 'OPTICAL_FLOW_RAD':
                data.flow_timestamp_us         = msg.time_usec
                data.flow_integration_time_us  = msg.integration_time_us
                data.flow_integrated_x         = msg.integrated_x
                data.flow_integrated_y         = msg.integrated_y
                data.flow_integrated_xgyro     = msg.integrated_xgyro
                data.flow_integrated_ygyro     = msg.integrated_ygyro
                data.flow_integrated_zgyro     = msg.integrated_zgyro
                data.flow_temperature_cdeg     = msg.temperature
                data.flow_quality              = msg.quality
                data.flow_ground_distance      = msg.distance
                data.flow_time_delta_distance_us = msg.time_delta_distance_us
                data.flow_sensor_id            = msg.sensor_id
                data.flow_received             = True
                data.flow_last_time            = time.time()
                data._flow_count              += 1

            # ---- Distance Sensor ----
            elif mtype == 'DISTANCE_SENSOR':
                data.dist_timestamp_ms         = msg.time_boot_ms
                data.dist_min_distance_cm      = msg.min_distance
                data.dist_max_distance_cm      = msg.max_distance
                data.dist_current_distance_cm  = msg.current_distance
                data.dist_type                 = msg.type
                data.dist_id                   = msg.id
                data.dist_orientation          = msg.orientation
                data.dist_covariance           = msg.covariance
                data.dist_received             = True
                data.dist_last_time            = time.time()
                data._dist_count              += 1

            # ---- IMU2 (H-Flow onboard IMU) ----
            elif mtype == 'SCALED_IMU2':
                data.imu_timestamp_ms          = msg.time_boot_ms
                data.imu_xacc                  = msg.xacc
                data.imu_yacc                  = msg.yacc
                data.imu_zacc                  = msg.zacc
                data.imu_xgyro                 = msg.xgyro
                data.imu_ygyro                 = msg.ygyro
                data.imu_zgyro                 = msg.zgyro
                data.imu_xmag                  = msg.xmag
                data.imu_ymag                  = msg.ymag
                data.imu_zmag                  = msg.zmag
                try:
                    data.imu_temperature_cdeg  = msg.temperature
                except AttributeError:
                    pass
                data.imu_received              = True
                data.imu_last_time             = time.time()
                data._imu_count               += 1

            # ---- System Status ----
            elif mtype == 'SYS_STATUS':
                data.sys_sensors_present       = msg.onboard_control_sensors_present
                data.sys_sensors_enabled       = msg.onboard_control_sensors_enabled
                data.sys_sensors_health        = msg.onboard_control_sensors_health
                data.sys_received              = True

        except Exception as e:
            if running:
                pass  # Silently ignore transient errors


# ============================================================================
# DISPLAY
# ============================================================================

SENSOR_BITS = {
    0x00000001: "3D_GYRO",
    0x00000002: "3D_ACCEL",
    0x00000004: "3D_MAG",
    0x00000020: "GPS",
    0x00000040: "OPTICAL_FLOW",
    0x00000080: "VISION_POS",
    0x00000100: "LASER_POS",
    0x00000200: "EXT_GROUNDTRUTH",
    0x00000400: "ANGULAR_RATE_CTRL",
    0x00000800: "ATTITUDE_STABILIZATION",
    0x00001000: "YAW_POSITION",
    0x00002000: "Z_ALTITUDE_CTRL",
    0x00004000: "XY_POSITION_CTRL",
    0x00008000: "MOTOR_OUTPUTS",
    0x00010000: "RC_RECEIVER",
    0x00020000: "3D_GYRO2",
    0x00040000: "3D_ACCEL2",
    0x00080000: "3D_MAG2",
    0x00100000: "GEOFENCE",
    0x00200000: "AHRS",
    0x00400000: "TERRAIN",
    0x00800000: "REVERSE_MOTOR",
    0x01000000: "LOGGING",
    0x02000000: "BATTERY",
    0x04000000: "PROXIMITY",
    0x08000000: "SATCOM",
    0x10000000: "PREARM_CHECK",
    0x20000000: "OBSTACLE_AVOIDANCE",
    0x40000000: "PROPULSION",
}

def decode_sensor_bits(bitmask):
    active = [name for bit, name in SENSOR_BITS.items() if bitmask & bit]
    return active

def quality_bar(q):
    """Visual quality bar 0-255"""
    filled = int((q / 255) * 20)
    bar = "█" * filled + "░" * (20 - filled)
    return f"[{bar}] {q}/255"

def flow_status(q):
    if q >= 200: return "EXCELLENT"
    if q >= 150: return "GOOD     "
    if q >= 100: return "FAIR     "
    if q >= 50:  return "POOR     "
    return              "BAD      "

def stale(last_time, threshold=1.0):
    return "  ⚠ STALE" if (time.time() - last_time) > threshold else ""

def display_loop():
    global running, data
    interval = 1.0 / DISPLAY_RATE_HZ

    while running:
        t0 = time.time()
        data.update_hz()

        # Clear screen
        print("\033[2J\033[H", end="")

        now_str = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        print("="*65)
        print(f"  HOLYBRO H-FLOW SENSOR TEST   |   {now_str}")
        print("="*65)

        # ── OPTICAL FLOW ──────────────────────────────────────────────
        print(f"\n┌─ OPTICAL FLOW (PAA3905E1) ──────────── {data.flow_hz:.1f} Hz {stale(data.flow_last_time) if data.flow_received else ''}")
        if data.flow_received:
            int_time_ms = data.flow_integration_time_us / 1000.0
            # Convert integrated flow to deg/s
            if data.flow_integration_time_us > 0:
                flow_x_deg_s = (data.flow_integrated_x /
                                (data.flow_integration_time_us * 1e-6))
                flow_y_deg_s = (data.flow_integrated_y /
                                (data.flow_integration_time_us * 1e-6))
            else:
                flow_x_deg_s = flow_y_deg_s = 0.0

            print(f"│  Sensor ID        : {data.flow_sensor_id}")
            print(f"│  Integration Time : {int_time_ms:.2f} ms")
            print(f"│  Flow X (integrated) : {data.flow_integrated_x:+.6f} rad  →  {flow_x_deg_s:+.2f} deg/s")
            print(f"│  Flow Y (integrated) : {data.flow_integrated_y:+.6f} rad  →  {flow_y_deg_s:+.2f} deg/s")
            print(f"│  Gyro X (integrated) : {data.flow_integrated_xgyro:+.6f} rad")
            print(f"│  Gyro Y (integrated) : {data.flow_integrated_ygyro:+.6f} rad")
            print(f"│  Gyro Z (integrated) : {data.flow_integrated_zgyro:+.6f} rad")
            print(f"│  Ground Distance  : {data.flow_ground_distance:.3f} m  ({data.flow_ground_distance*100:.1f} cm)")
            print(f"│  Temperature      : {data.flow_temperature_cdeg / 100.0:.1f} °C")
            print(f"│  Quality          : {quality_bar(data.flow_quality)}  {flow_status(data.flow_quality)}")
        else:
            print("│  ✗ No data received yet — check DroneCAN/CAN wiring")
        print("└" + "─"*63)

        # ── DISTANCE SENSOR ───────────────────────────────────────────
        print(f"\n┌─ DISTANCE SENSOR / ToF (AFBR-S50LV85D) ── {data.dist_hz:.1f} Hz {stale(data.dist_last_time) if data.dist_received else ''}")
        if data.dist_received:
            dist_m = data.dist_current_distance_cm / 100.0
            min_m  = data.dist_min_distance_cm / 100.0
            max_m  = data.dist_max_distance_cm / 100.0
            orient_map = {0:"Down", 24:"Up", 25:"Forward"}
            orient_str = orient_map.get(data.dist_orientation, f"ID {data.dist_orientation}")
            print(f"│  Sensor ID        : {data.dist_id}")
            print(f"│  Orientation      : {orient_str}")
            print(f"│  Current Distance : {dist_m:.3f} m  ({data.dist_current_distance_cm} cm)")
            print(f"│  Min Range        : {min_m:.2f} m")
            print(f"│  Max Range        : {max_m:.2f} m")
            print(f"│  Covariance       : {data.dist_covariance}")
            # Range bar
            if max_m > 0:
                pct = min(dist_m / max_m, 1.0)
                filled = int(pct * 30)
                bar = "█" * filled + "░" * (30 - filled)
                print(f"│  Range Bar  0m [{bar}] {max_m:.0f}m")
        else:
            print("│  ✗ No data received yet")
        print("└" + "─"*63)

        # ── IMU ────────────────────────────────────────────────────────
        print(f"\n┌─ ONBOARD IMU (ICM-42688-P) ─────────── {data.imu_hz:.1f} Hz {stale(data.imu_last_time) if data.imu_received else ''}")
        if data.imu_received:
            ax = data.imu_xacc  / 1000.0  # mg → g
            ay = data.imu_yacc  / 1000.0
            az = data.imu_zacc  / 1000.0
            gx = data.imu_xgyro / 1000.0  # mrad/s → rad/s
            gy = data.imu_ygyro / 1000.0
            gz = data.imu_zgyro / 1000.0
            print(f"│  Accel X : {ax:+.4f} g  ({data.imu_xacc:+6d} mg)")
            print(f"│  Accel Y : {ay:+.4f} g  ({data.imu_yacc:+6d} mg)")
            print(f"│  Accel Z : {az:+.4f} g  ({data.imu_zacc:+6d} mg)")
            print(f"│  Gyro  X : {gx:+.4f} rad/s  ({data.imu_xgyro:+6d} mrad/s)")
            print(f"│  Gyro  Y : {gy:+.4f} rad/s  ({data.imu_ygyro:+6d} mrad/s)")
            print(f"│  Gyro  Z : {gz:+.4f} rad/s  ({data.imu_zgyro:+6d} mrad/s)")
            print(f"│  Mag   X : {data.imu_xmag:+6d} mgauss")
            print(f"│  Mag   Y : {data.imu_ymag:+6d} mgauss")
            print(f"│  Mag   Z : {data.imu_zmag:+6d} mgauss")
            print(f"│  Temperature : {data.imu_temperature_cdeg / 100.0:.1f} °C")
        else:
            print("│  ✗ No data received yet")
        print("└" + "─"*63)

        # ── SYSTEM STATUS ──────────────────────────────────────────────
        print(f"\n┌─ SYSTEM STATUS / SENSOR HEALTH ──────────────────────────────")
        if data.sys_received:
            flow_bit  = 0x00000040
            of_present = bool(data.sys_sensors_present & flow_bit)
            of_enabled = bool(data.sys_sensors_enabled & flow_bit)
            of_healthy = bool(data.sys_sensors_health  & flow_bit)
            print(f"│  Optical Flow  →  Present: {'✓' if of_present else '✗'}  "
                  f"Enabled: {'✓' if of_enabled else '✗'}  "
                  f"Healthy: {'✓' if of_healthy else '✗'}")

            healthy_sensors = decode_sensor_bits(data.sys_sensors_health)
            print(f"│  Healthy sensors ({len(healthy_sensors)}): {', '.join(healthy_sensors[:6])}")
            if len(healthy_sensors) > 6:
                print(f"│    + {', '.join(healthy_sensors[6:])}")
        else:
            print("│  ✗ No data received yet")
        print("└" + "─"*63)

        print("\n  Press Ctrl+C to exit")

        elapsed = time.time() - t0
        sleep_t = max(0, interval - elapsed)
        time.sleep(sleep_t)


# ============================================================================
# MAIN
# ============================================================================

def main():
    global running

    conn_str, baud = get_connection()

    print(f"\nConnecting to {conn_str} @ {baud if baud else 'UDP'}...")
    try:
        if baud:
            # Serial connection — pymavlink wants port string + baud kwarg
            master = mavutil.mavlink_connection(conn_str, baud=baud)
        else:
            # UDP
            master = mavutil.mavlink_connection(conn_str)
    except Exception as e:
        print(f"✗ Connection failed: {e}")
        sys.exit(1)

    print("Waiting for heartbeat...")
    hb = master.wait_heartbeat(timeout=10)
    if hb is None:
        print("✗ No heartbeat received. Check connection.")
        sys.exit(1)

    print(f"✓ Heartbeat from system {master.target_system} "
          f"component {master.target_component}")

    request_streams(master)

    # Start receiver thread
    rx = threading.Thread(target=receiver_thread, args=(master,), daemon=True)
    rx.start()

    print("\nStarting display... (Ctrl+C to stop)\n")
    time.sleep(0.5)

    try:
        display_loop()
    except KeyboardInterrupt:
        print("\n\nStopping...")
    finally:
        running = False
        rx.join(timeout=2.0)
        master.close()
        print("✓ Disconnected. Goodbye.")


if __name__ == "__main__":
    main()