#!/usr/bin/env python3
"""
ArUco-Guided Drone Control — Jetson Nano On-Board Version
----------------------------------------------------------
Hardware:
  - Jetson Nano attached to drone
  - Camera connected directly to Jetson Nano (index 0)
  - Pixhawk connected to Jetson Nano via USB  ->  serial:///dev/ttyACM0:57600

Mission sequence:
  1. Connect to Pixhawk via USB (serial)
  2. Arm and take off to user-defined altitude
  3. Search for ArUco marker ID 42 while hovering
  4. When marker detected -> center drone (X, Y, Yaw full PID)
  5. When centered for CENTER_HOLD_SECS -> land
  6. Disarm automatically when altitude <= DISARM_ALT_M

CSV logging:
  One row written per second alongside the existing terminal status print.
  Columns: timestamp, elapsed_s, state,
           err_forward_m, err_right_m, err_yaw_deg,
           cmd_fwd_ms, cmd_right_ms, cmd_down_ms, cmd_yaw_degs,
           altitude_m, alt_source
  Saved to the same folder as this script.
"""

import csv
import os
import cv2
import numpy as np
import time
import asyncio
import threading
from dataclasses import dataclass
from typing import Optional


# ============================================================================
# MISSION CONFIGURATION
# ============================================================================

TAKEOFF_ALTITUDE_M    = 2.0
MARKER_ID             = 17
MARKER_SIZE_M         = 0.2    # printed marker physical size (metres)
CAMERA_INDEX          = 0

CENTER_XY_THRESH_M    = 0.05    # +- 5 cm
CENTER_YAW_THRESH_DEG = 5.0     # +- 5 deg
CENTER_HOLD_SECS      = 2.0     # hold centered this long before landing

DISARM_ALT_M          = 0.5     # auto-disarm altitude
SEARCH_YAW_RATE       = 0.0    # deg/s rotation while searching

CONNECTION_STRING     = "serial:///dev/ttyACM0:57600"

# CSV file saved next to this script
_SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
CSV_PATH     = os.path.join(_SCRIPT_DIR, "flight_log.csv")
CSV_COLUMNS  = [
    "timestamp",        # wall-clock ISO string
    "elapsed_s",        # seconds since mission loop started
    "state",            # SEARCH / CENTER / LAND
    "err_forward_m",    # pose.y_m  (forward error, metres)
    "err_right_m",      # pose.x_m  (right error, metres)
    "err_yaw_deg",      # yaw error (degrees)
    "cmd_fwd_ms",       # forward velocity command (m/s)
    "cmd_right_ms",     # right velocity command (m/s)
    "cmd_down_ms",      # down velocity command (m/s, NED)
    "cmd_yaw_degs",     # yaw rate command (deg/s)
    "altitude_m",       # current altitude reading
    "alt_source",       # "hflow" or "baro"
    "raw_distance_m",   # raw ToF sensor reading (metres)
    "true_altitude_m",  # tilt-corrected altitude (metres)
    "target_altitude_m",# mission target altitude (metres)
    "roll_deg",         # current roll angle (degrees)
    "pitch_deg",        # current pitch angle (degrees)
    "cos_tilt",         # cos(roll)*cos(pitch) tilt factor
    "error_alt",        # altitude error = cur_alt - target_altitude_m
    "mtf_distance_mm",  # MTF-01 raw distance (mm) via distance_sensor() — same as raw_distance_m*1000
    "mtf_flow_vel_x",   # MTF-01 optical flow X via MAVSDK optical_flow() (rad/s)
    "mtf_flow_vel_y",   # MTF-01 optical flow Y via MAVSDK optical_flow() (rad/s)
]


# ============================================================================
# GENERIC PID CONTROLLER
# ============================================================================

class PIDController:
    def __init__(self, kp: float, ki: float, kd: float,
                 max_output: float,
                 deadzone:   float = 0.0,
                 windup:     float = 1.0):
        self.kp         = kp
        self.ki         = ki
        self.kd         = kd
        self.max_output = max_output
        self.deadzone   = deadzone
        self.windup     = windup
        self._integral  = 0.0
        self._prev_err  = 0.0
        self._prev_t    = time.time()

    def reset(self):
        self._integral = 0.0
        self._prev_err = 0.0
        self._prev_t   = time.time()

    def compute(self, error: float) -> float:
        now = time.time()
        dt  = max(now - self._prev_t, 0.001)
        self._prev_t = now

        if abs(error) < self.deadzone:
            error          = 0.0
            self._integral = 0.0

        self._integral = float(np.clip(
            self._integral + error * dt, -self.windup, self.windup))
        deriv          = (error - self._prev_err) / dt
        self._prev_err = error

        cmd = self.kp * error + self.ki * self._integral + self.kd * deriv
        return float(np.clip(cmd, -self.max_output, self.max_output))


# ============================================================================
# SHARED ALTITUDE STATE  (H-Flow tilt-corrected ToF)
# ============================================================================

@dataclass
class AltitudeData:
    raw_distance_m:  float = 0.0
    true_altitude_m: float = 0.0
    roll_rad:        float = 0.0
    pitch_rad:       float = 0.0
    distance_ok:     bool  = False
    attitude_ok:     bool  = False
    last_update:     float = 0.0
    flow_vel_x:      float = 0.0   # MTF-01 optical flow X (rad/s, via MAVSDK)
    flow_vel_y:      float = 0.0   # MTF-01 optical flow Y (rad/s, via MAVSDK)
    flow_ok:         bool  = False


_alt      = AltitudeData()
_alt_lock = threading.Lock()


def _recompute_tilt():
    cos_tilt = np.cos(_alt.roll_rad) * np.cos(_alt.pitch_rad)
    if cos_tilt > 0.5:
        _alt.true_altitude_m = _alt.raw_distance_m * cos_tilt


def get_alt() -> AltitudeData:
    import copy
    with _alt_lock:
        return copy.copy(_alt)


# ============================================================================
# ALTITUDE THREAD — isolated OS thread + asyncio loop
# ============================================================================

class AltitudeThread:
    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self._thread: Optional[threading.Thread] = None
        self._stop   = threading.Event()
        self.ready   = threading.Event()

    def start(self):
        self._thread = threading.Thread(
            target=self._run, daemon=True, name="alt-thread")
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)

    def _run(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._async_main())
        except Exception as e:
            print(f"[AltThread] crashed: {e}")
        finally:
            loop.close()

    async def _async_main(self):
        from mavsdk import System
        drone = System()
        await drone.connect(system_address=self.connection_string)
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("[AltThread] connected")
                break
        await self._set_rates(drone)
        asyncio.ensure_future(self._stream_distance(drone))
        asyncio.ensure_future(self._stream_attitude(drone))
        asyncio.ensure_future(self._stream_optical_flow(drone))
        asyncio.ensure_future(self._keepalive(drone))
        while not self._stop.is_set():
            await asyncio.sleep(0.1)

    async def _set_rates(self, drone):
        try:
            await drone.telemetry.set_rate_distance_sensor(50.0)
            await drone.telemetry.set_rate_attitude_euler(50.0)
            await drone.telemetry.set_rate_optical_flow(50.0)
        except Exception:
            pass

    async def _keepalive(self, drone):
        while not self._stop.is_set():
            await asyncio.sleep(2.0)
            await self._set_rates(drone)

    async def _stream_distance(self, drone):
        global _alt
        try:
            async for ds in drone.telemetry.distance_sensor():
                with _alt_lock:
                    _alt.raw_distance_m = ds.current_distance_m
                    _alt.distance_ok    = True
                    _alt.last_update    = time.time()
                    _recompute_tilt()
                self.ready.set()
                if self._stop.is_set():
                    break
        except Exception as e:
            if not self._stop.is_set():
                print(f"[AltThread] distance error: {e}")

    async def _stream_attitude(self, drone):
        global _alt
        try:
            async for att in drone.telemetry.attitude_euler():
                with _alt_lock:
                    _alt.roll_rad    = np.radians(att.roll_deg)
                    _alt.pitch_rad   = np.radians(att.pitch_deg)
                    _alt.attitude_ok = True
                    if _alt.distance_ok:
                        _recompute_tilt()
                if self._stop.is_set():
                    break
        except Exception as e:
            if not self._stop.is_set():
                print(f"[AltThread] attitude error: {e}")

    async def _stream_optical_flow(self, drone):
        global _alt
        try:
            async for of in drone.telemetry.optical_flow():
                with _alt_lock:
                    _alt.flow_vel_x = of.flow_compensated_angle_x
                    _alt.flow_vel_y = of.flow_compensated_angle_y
                    _alt.flow_ok    = True
                if self._stop.is_set():
                    break
        except Exception as e:
            if not self._stop.is_set():
                print(f"[AltThread] optical flow error: {e}")


# ============================================================================
# ARUCO DETECTOR
# ============================================================================

@dataclass
class MarkerPose:
    detected:   bool  = False
    x_m:        float = 0.0    # lateral  (right  = +ve)
    y_m:        float = 0.0    # forward  (forward = +ve)
    z_m:        float = 0.0
    yaw_deg:    float = 0.0
    distance_m: float = 0.0
    timestamp:  float = 0.0


class ArucoDetector:
    def __init__(self, camera_index=0, marker_id=17,
                 marker_size=MARKER_SIZE_M):
        self.marker_id   = marker_id
        self.marker_size = marker_size

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50)
        self.detector   = cv2.aruco.ArucoDetector(
            self.aruco_dict, cv2.aruco.DetectorParameters())

        self.camera_index = camera_index
        self.cap          = None
        self.frame_width  = 1920
        self.frame_height = 1080

        fx = fy = self.frame_width * 1.2
        self.camera_matrix = np.array(
            [[fx,  0,  self.frame_width  / 2],
             [ 0, fy,  self.frame_height / 2],
             [ 0,  0,  1]], dtype=float)
        self.dist_coeffs = np.zeros((5, 1))

        self.running         = False
        self.thread          = None
        self.lock            = threading.Lock()
        self.current_pose    = MarkerPose()
        self.frame_count     = 0
        self.detection_count = 0

    def start(self):
        print("\n" + "=" * 70)
        print("CAMERA INITIALIZATION")
        print("=" * 70)
        self.cap = cv2.VideoCapture(self.camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open camera index {self.camera_index}")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS,          30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE,    1)
        self.cap.set(cv2.CAP_PROP_FOURCC,
                     cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))

        for _ in range(10):
            self.cap.read()
            time.sleep(0.05)

        self.frame_width  = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.frame_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"  Camera : {self.frame_width}x{self.frame_height}")
        print(f"  Marker : ID {self.marker_id}  "
              f"({self.marker_size*100:.0f} cm)")
        print("=" * 70)

        self.running = True
        self.thread  = threading.Thread(
            target=self._loop, daemon=True, name="aruco-thread")
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=2.0)
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()

    def _loop(self):
        while self.running:
            ret, frame = self.cap.read()
            if not ret or frame is None:
                time.sleep(0.01)
                continue

            self.frame_count += 1
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)

            cx, cy = self.frame_width // 2, self.frame_height // 2
            cv2.line(frame, (cx-20, cy), (cx+20, cy), (0,255,0), 1)
            cv2.line(frame, (cx, cy-20), (cx, cy+20), (0,255,0), 1)

            pose = MarkerPose(timestamp=time.time())

            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for i, corner in enumerate(corners):
                    if ids[i][0] != self.marker_id:
                        continue
                    self.detection_count += 1

                    obj_pts = np.array([
                        [-self.marker_size/2,  self.marker_size/2, 0],
                        [ self.marker_size/2,  self.marker_size/2, 0],
                        [ self.marker_size/2, -self.marker_size/2, 0],
                        [-self.marker_size/2, -self.marker_size/2, 0]
                    ], dtype=np.float32)

                    ok, rvec, tvec = cv2.solvePnP(
                        obj_pts, corner[0],
                        self.camera_matrix, self.dist_coeffs,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE)

                    if ok:
                        cv2.drawFrameAxes(
                            frame, self.camera_matrix, self.dist_coeffs,
                            rvec, tvec, self.marker_size*0.5)
                        R, _  = cv2.Rodrigues(rvec)
                        Rc2m  = R.T
                        t     = -Rc2m @ tvec
                        yaw   = np.degrees(np.arctan2(Rc2m[1,0], Rc2m[0,0]))

                        pose.detected   = True
                        pose.x_m        = float(t[0][0])
                        pose.y_m        = float(t[1][0])
                        pose.z_m        = float(t[2][0])
                        pose.yaw_deg    = float(yaw)
                        pose.distance_m = float(np.linalg.norm(t))
                        self._draw_hud(frame, pose)
                        break

            if not pose.detected:
                cv2.putText(frame, f"Searching marker {self.marker_id}...",
                            (10,30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0,0,255), 2)

            with self.lock:
                self.current_pose = pose

            cv2.imshow("ArUco Mission", frame)
            cv2.waitKey(1)

    def _draw_hud(self, frame, pose):
        ov = frame.copy()
        cv2.rectangle(ov, (5,5), (450,130), (230,245,255), -1)
        cv2.rectangle(ov, (5,5), (450,130), (180,200,220),  2)
        frame[:] = cv2.addWeighted(ov, 0.8, frame, 0.2, 0)
        cv2.putText(frame, f"Marker {self.marker_id} DETECTED",
                    (10,25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,120,0), 2)
        cv2.putText(frame,
                    f"  X:{pose.x_m:+.3f}m  Y:{pose.y_m:+.3f}m  "
                    f"Z:{pose.z_m:+.3f}m",
                    (10,50), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,0,180), 1)
        cv2.putText(frame,
                    f"  Dist:{pose.distance_m:.3f}m  "
                    f"Yaw:{pose.yaw_deg:+.1f}deg",
                    (10,72), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,0,139), 1)
        ad = get_alt()
        cv2.putText(frame,
                    f"  HFlow:{ad.true_altitude_m:.3f}m"
                    if ad.distance_ok else "  HFlow:N/A",
                    (10,95), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,128,0), 1)

    def get_pose(self) -> MarkerPose:
        with self.lock:
            return self.current_pose


# ============================================================================
# CSV LOGGER
# ============================================================================

class CSVLogger:
    """
    Opens (or appends to) flight_log.csv next to the script.
    Call log_row() once per second — it is thread-safe and flushes
    immediately so the file is readable even if the script crashes.
    """

    def __init__(self, path: str):
        self.path = path
        # Open in append mode so multiple runs accumulate in one file.
        # If the file is new, write the header first.
        file_exists = os.path.isfile(path)
        self._f = open(path, "a", newline="")
        self._writer = csv.DictWriter(self._f, fieldnames=CSV_COLUMNS)
        if not file_exists or os.path.getsize(path) == 0:
            self._writer.writeheader()
            self._f.flush()
        print(f"  CSV log  : {path}")

    def log_row(self, elapsed_s: float, state: str,
                err_fwd: float, err_right: float, err_yaw: float,
                cmd_fwd: float, cmd_right: float,
                cmd_down: float, cmd_yaw: float,
                altitude: float, alt_source: str,
                raw_distance_m: float, true_altitude_m: float,
                target_altitude_m: float, roll_deg: float,
                pitch_deg: float, cos_tilt: float, error_alt: float,
                mtf_distance_mm: int, mtf_flow_vel_x: int,
                mtf_flow_vel_y: int):
        row = {
            "timestamp":         time.strftime("%Y-%m-%dT%H:%M:%S"),
            "elapsed_s":         f"{elapsed_s:.1f}",
            "state":             state,
            "err_forward_m":     f"{err_fwd:.4f}",
            "err_right_m":       f"{err_right:.4f}",
            "err_yaw_deg":       f"{err_yaw:.4f}",
            "cmd_fwd_ms":        f"{cmd_fwd:.4f}",
            "cmd_right_ms":      f"{cmd_right:.4f}",
            "cmd_down_ms":       f"{cmd_down:.4f}",
            "cmd_yaw_degs":      f"{cmd_yaw:.4f}",
            "altitude_m":        f"{altitude:.4f}",
            "alt_source":        alt_source,
            "raw_distance_m":    f"{raw_distance_m:.4f}",
            "true_altitude_m":   f"{true_altitude_m:.4f}",
            "target_altitude_m": f"{target_altitude_m:.4f}",
            "roll_deg":          f"{roll_deg:.4f}",
            "pitch_deg":         f"{pitch_deg:.4f}",
            "cos_tilt":          f"{cos_tilt:.6f}",
            "error_alt":         f"{error_alt:.4f}",
            "mtf_distance_mm":   str(mtf_distance_mm),
            "mtf_flow_vel_x":    str(mtf_flow_vel_x),
            "mtf_flow_vel_y":    str(mtf_flow_vel_y),
        }
        self._writer.writerow(row)
        self._f.flush()   # write to disk immediately every second

    def close(self):
        self._f.close()


# ============================================================================
# MAIN MISSION
# ============================================================================

async def run_mission(target_altitude_m: float):
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

    pid_fwd = PIDController(
        kp=0.4, ki=0.01, kd=0.4,
        max_output=0.6,
        deadzone=0.02,
        windup=0.5)

    pid_right = PIDController(
        kp=0.4, ki=0.01, kd=0.4,
        max_output=0.6,
        deadzone=0.02,
        windup=0.5)

    pid_yaw = PIDController(
        kp=0.4, ki=0.01, kd=0.40,
        max_output=15.0,
        deadzone=2.0,
        windup=20.0)

    pid_alt = PIDController(
        kp=1.2, ki=0.01, kd=0.35,
        max_output=0.3,
        deadzone=0.02,
        windup=1.0)

    # ── CSV logger ────────────────────────────────────────────────────────
    csv_log = CSVLogger(CSV_PATH)

    # ── Camera ────────────────────────────────────────────────────────────
    detector = ArucoDetector(
        camera_index=CAMERA_INDEX,
        marker_id=MARKER_ID,
        marker_size=MARKER_SIZE_M)
    detector.start()

    # ── Connect ───────────────────────────────────────────────────────────
    print("\n" + "=" * 70)
    print("CONNECTING TO PIXHAWK")
    print("=" * 70)
    drone = System()
    print(f"Connecting to {CONNECTION_STRING}...")
    await drone.connect(system_address=CONNECTION_STRING)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("  Pixhawk connected")
            break

    # ── Altitude thread ───────────────────────────────────────────────────
    alt_thread = AltitudeThread(CONNECTION_STRING)
    alt_thread.start()
    print("Waiting for H-Flow...")
    if alt_thread.ready.wait(timeout=10.0):
        ad = get_alt()
        print(f"  H-Flow: {ad.true_altitude_m:.3f} m  "
              f"(raw {ad.raw_distance_m*100:.0f} cm)")
    else:
        print("  H-Flow not ready — using barometer")

    # ── Wait for vehicle to be ready to arm ──────────────────────────────
    print("\nWaiting for vehicle to be ready to arm...")
    ARM_TIMEOUT_S = 60          # give up after this many seconds
    t_arm_wait = time.time()
    async for health in drone.telemetry.health():
        elapsed_wait = time.time() - t_arm_wait
        ok_to_arm = health.is_armable
        gps_ok    = health.is_global_position_ok
        home_ok   = health.is_home_position_ok
        print(f"  [{elapsed_wait:.0f}s] armable={ok_to_arm}  "
              f"gps={gps_ok}  home={home_ok}", end='\r')
        if ok_to_arm:
            print(f"\n  Vehicle ready after {elapsed_wait:.1f}s")
            break
        if elapsed_wait > ARM_TIMEOUT_S:
            print(f"\n  Health check timed out after {ARM_TIMEOUT_S}s — aborting")
            detector.stop()
            alt_thread.stop()
            csv_log.close()
            return

    # ── Arm ───────────────────────────────────────────────────────────────
    print("\nArming...")
    await drone.action.arm()
    print("  Armed")
    await asyncio.sleep(1.0)

    # ── Takeoff ───────────────────────────────────────────────────────────
    print(f"\nTaking off to {target_altitude_m} m...")
    await drone.action.set_takeoff_altitude(target_altitude_m)
    await drone.action.takeoff()

    t0 = time.time()
    alt = 0.0
    while time.time() - t0 < 30:
        ad = get_alt()
        if ad.distance_ok:
            alt = ad.true_altitude_m
            print(f"  H-Flow: {alt:.3f} m / {target_altitude_m} m", end='\r')
        else:
            async for pos in drone.telemetry.position():
                alt = pos.relative_altitude_m
                print(f"  Baro: {alt:.2f} m / {target_altitude_m} m", end='\r')
                break
        if alt >= target_altitude_m * 0.95:
            print(f"\n  Takeoff complete: {alt:.2f} m")
            break
        await asyncio.sleep(0.05)
    else:
        print("\n  Takeoff timeout — continuing")

    print("Stabilizing 2 seconds...")
    await asyncio.sleep(2.0)

    pid_fwd.reset()
    pid_right.reset()
    pid_yaw.reset()
    pid_alt.reset()

    # ── Offboard ──────────────────────────────────────────────────────────
    print("\nStarting Offboard mode...")
    await drone.offboard.set_velocity_body(
        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
    try:
        await drone.offboard.start()
        print("  Offboard ACTIVE")
    except OffboardError as e:
        print(f"  Offboard failed: {e}")
        await drone.action.return_to_launch()
        detector.stop()
        alt_thread.stop()
        csv_log.close()
        return

    # ── State machine ─────────────────────────────────────────────────────
    STATE_SEARCH = "SEARCH"
    STATE_CENTER = "CENTER"
    STATE_LAND   = "LAND"

    state          = STATE_SEARCH
    centered_since = None
    fwd_cmd = right_cmd = yaw_cmd = down_cmd = 0.0
    err_forward = err_right = err_yaw = 0.0     # kept in scope for CSV

    print("\n" + "=" * 70)
    print("MISSION STARTED")
    print(f"  SEARCH  : yaw scan at {SEARCH_YAW_RATE} deg/s")
    print(f"  CENTER  : XY <={CENTER_XY_THRESH_M*100:.0f} cm  "
          f"Yaw <={CENTER_YAW_THRESH_DEG} deg  "
          f"hold {CENTER_HOLD_SECS} s")
    print(f"  LAND    : auto-land, disarm at <={DISARM_ALT_M} m")
    print("  Ctrl+C to abort")
    print("=" * 70 + "\n")

    loop_t  = time.time()
    last_st = time.time()

    try:
        while state != STATE_LAND:
            pose = detector.get_pose()
            ad   = get_alt()

            # Current altitude
            if ad.distance_ok:
                cur_alt    = ad.true_altitude_m
                alt_source = "hflow"
            else:
                async for pos in drone.telemetry.position():
                    cur_alt = pos.relative_altitude_m
                    break
                alt_source = "baro"

            # Altitude PID — always running
            down_cmd = pid_alt.compute(cur_alt - target_altitude_m)

            # ── SEARCH ────────────────────────────────────────────────────
            if state == STATE_SEARCH:
                pid_fwd.reset()
                pid_right.reset()
                pid_yaw.reset()
                # Errors are undefined while searching — log as zeros
                err_forward = err_right = err_yaw = 0.0
                fwd_cmd = right_cmd = yaw_cmd = 0.0

                if pose.detected:
                    print(f"\n  Marker found  "
                          f"X:{pose.x_m:+.3f}m  Y:{pose.y_m:+.3f}m  "
                          f"Yaw:{pose.yaw_deg:+.1f}deg")
                    print("  -> CENTER\n")
                    state = STATE_CENTER
                    centered_since = None
                else:
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = 0.0,
                            right_m_s      = 0.0,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = SEARCH_YAW_RATE))

            # ── CENTER ────────────────────────────────────────────────────
            elif state == STATE_CENTER:
                if not pose.detected:
                    print("\n  Marker lost -> SEARCH")
                    state          = STATE_SEARCH
                    centered_since = None
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                else:
                    err_right   = pose.x_m
                    err_forward = pose.y_m
                    err_yaw     = pose.yaw_deg

                    while err_yaw >  180: err_yaw -= 360
                    while err_yaw < -180: err_yaw += 360

                    fwd_cmd   = pid_fwd.compute(err_forward)
                    right_cmd = pid_right.compute(err_right)
                    yaw_cmd   = pid_yaw.compute(err_yaw)

                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = fwd_cmd,
                            right_m_s      = right_cmd,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = yaw_cmd))

                    xy_ok  = (abs(err_forward) < CENTER_XY_THRESH_M and
                              abs(err_right)   < CENTER_XY_THRESH_M)
                    yaw_ok = abs(err_yaw) < CENTER_YAW_THRESH_DEG

                    if xy_ok and yaw_ok:
                        if centered_since is None:
                            centered_since = time.time()
                            print(f"\n  Centered! Holding {CENTER_HOLD_SECS}s...")
                        elif time.time() - centered_since >= CENTER_HOLD_SECS:
                            print("\n  Hold complete -> LANDING")
                            state = STATE_LAND
                    else:
                        centered_since = None

            # ── Status print + CSV row every 1s ───────────────────────────
            now = time.time()
            if now - last_st >= 1.0:
                elapsed   = now - loop_t
                alt_str   = (f"HFlow:{cur_alt:.3f}m"
                             if ad.distance_ok else f"Baro:{cur_alt:.2f}m")

                # Terminal print (unchanged from original)
                if pose.detected:
                    print(f"[{elapsed:.0f}s] {state} | "
                          f"errFwd:{pose.y_m:+.3f} "
                          f"errRt:{pose.x_m:+.3f} "
                          f"errYaw:{pose.yaw_deg:+.1f} | "
                          f"Fwd:{fwd_cmd:+.2f} Rt:{right_cmd:+.2f} "
                          f"Dn:{down_cmd:+.2f} Yaw:{yaw_cmd:+.1f} | "
                          f"{alt_str}")
                else:
                    print(f"[{elapsed:.0f}s] {state} | "
                          f"No marker | Dn:{down_cmd:+.2f} | {alt_str}")

                # Derive the new extra fields from the AltitudeData snapshot
                _cos_tilt  = float(np.cos(ad.roll_rad) * np.cos(ad.pitch_rad))
                _error_alt = cur_alt - target_altitude_m

                # CSV row — written every second regardless of state
                csv_log.log_row(
                    elapsed_s         = elapsed,
                    state             = state,
                    err_fwd           = err_forward,
                    err_right         = err_right,
                    err_yaw           = err_yaw,
                    cmd_fwd           = fwd_cmd,
                    cmd_right         = right_cmd,
                    cmd_down          = down_cmd,
                    cmd_yaw           = yaw_cmd,
                    altitude          = cur_alt,
                    alt_source        = alt_source,
                    raw_distance_m    = ad.raw_distance_m,
                    true_altitude_m   = ad.true_altitude_m,
                    target_altitude_m = target_altitude_m,
                    roll_deg          = float(np.degrees(ad.roll_rad)),
                    pitch_deg         = float(np.degrees(ad.pitch_rad)),
                    cos_tilt          = _cos_tilt,
                    error_alt         = _error_alt,
                    mtf_distance_mm   = int(ad.raw_distance_m * 1000),
                    mtf_flow_vel_x    = ad.flow_vel_x,
                    mtf_flow_vel_y    = ad.flow_vel_y,
                )

                last_st = now

            await asyncio.sleep(0.04)   # 25 Hz

    except KeyboardInterrupt:
        print("\n\n  Aborted by user")
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.5)
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await drone.action.return_to_launch()
        detector.stop()
        alt_thread.stop()
        csv_log.close()
        return

    # ── LANDING ───────────────────────────────────────────────────────────
    print("\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)

    for _ in range(12):
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.04)

    try:
        await drone.offboard.stop()
        print("  Offboard stopped")
    except Exception as e:
        print(f"  {e}")

    await drone.action.land()
    print("  Land command sent")

    print(f"  Will disarm at <= {DISARM_ALT_M} m\n")
    async for pos in drone.telemetry.position():
        ad  = get_alt()
        alt = ad.true_altitude_m if ad.distance_ok else pos.relative_altitude_m
        print(f"  Altitude: {alt:.3f} m", end='\r')
        if alt <= DISARM_ALT_M:
            print(f"\n  Disarming...")
            try:
                await drone.action.disarm()
                print("  DISARMED")
            except Exception as e:
                print(f"  Disarm: {e}")
            break
        await asyncio.sleep(0.1)

    print("\n" + "=" * 70)
    print("MISSION COMPLETE")
    print(f"  CSV saved to: {CSV_PATH}")
    print("=" * 70)
    detector.stop()
    alt_thread.stop()
    csv_log.close()


# ============================================================================
# ENTRY POINT
# ============================================================================

if __name__ == "__main__":
    print("\n" + "=" * 70)
    print("ARUCO-GUIDED DRONE  —  JETSON NANO")
    print("=" * 70)
    print(f"  Connection : {CONNECTION_STRING}")
    print(f"  Camera     : index {CAMERA_INDEX}")
    print(f"  Marker     : ID {MARKER_ID}  ({MARKER_SIZE_M*100:.0f} cm)")
    print(f"  Disarm alt : <= {DISARM_ALT_M} m")
    print(f"  CSV log    : {CSV_PATH}")
    print("\n  pip install mavsdk opencv-python numpy")
    print("  PX4 params : COM_RCL_EXCEPT=4  EKF2_RNG_CTRL=1")
    print("=" * 70)

    if (input("\nReady? (y/n) [y]: ").strip().lower() or 'y') != 'y':
        print("Cancelled")
        exit()

    while True:
        try:
            h = input(f"\nTakeoff height (0.5-10.0 m) "
                      f"[{TAKEOFF_ALTITUDE_M}]: ").strip()
            target_height = float(h) if h else TAKEOFF_ALTITUDE_M
            if 0.5 <= target_height <= 10.0:
                print(f"  Takeoff altitude: {target_height} m")
                break
            print("  Must be 0.5-10.0 m")
        except ValueError:
            print("  Invalid number")

    try:
        asyncio.run(run_mission(target_height))
    except KeyboardInterrupt:
        print("\n\nInterrupted")
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()