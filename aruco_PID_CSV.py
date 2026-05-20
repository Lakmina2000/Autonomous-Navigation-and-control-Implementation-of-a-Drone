#!/usr/bin/env python3
"""
ArUco-Guided Drone Control — Jetson Nano On-Board Version
----------------------------------------------------------
Hardware:
  - Jetson Nano attached to drone
  - Camera connected directly to Jetson Nano (index 0)
  - Pixhawk connected to Jetson Nano via USB  →  serial:///dev/ttyUSB0:57600
  - H-Flow / ToF distance sensor on Pixhawk

Mission sequence:
  1. Connect to Pixhawk via USB (serial)
  2. Wait for GPS fix + home position
  3. Arm and take off to 2 m (user-configurable)
  4. Search for ArUco marker ID 42 while hovering
  5. When marker detected → center drone (X, Y, Yaw PID)
  6. When centered (all errors within threshold) → land
  7. Disarm automatically when altitude ≤ 0.5 m

Control:
  - Offboard VelocityBodyYawspeed at 25 Hz
  - Altitude held by PID on H-Flow (tilt-corrected ToF)
  - Horizontal centering by P-control on ArUco X/Y offsets
  - Yaw correction by P-control on ArUco yaw error
"""

import csv                          # ← CSV ADDITION
import os                           # ← CSV ADDITION
import cv2
import numpy as np
import time
import asyncio
import threading
from dataclasses import dataclass
from typing import Optional


# ============================================================================
# MISSION CONFIGURATION  — edit here
# ============================================================================

TAKEOFF_ALTITUDE_M  = 2.0        # metres — override from terminal at runtime
MARKER_ID           = 17
MARKER_SIZE_M       = 0.1       # physical size of printed marker (metres)
CAMERA_INDEX        = 0          # Jetson Nano CSI/USB camera index

# Centering thresholds — drone considered "centered" when ALL are within these
CENTER_XY_THRESH_M  = 0.05       # ±5 cm horizontal error
CENTER_YAW_THRESH_DEG = 5.0      # ±5 deg yaw error
CENTER_HOLD_SECS    = 2.0        # must stay centered for this long before landing

# Disarm altitude threshold
DISARM_ALT_M        = 0.5        # disarm when altitude drops below this

# Search behaviour when marker not detected
SEARCH_YAW_RATE     = 15.0       # deg/s slow rotation while searching

# Connection — Jetson Nano USB to Pixhawk
CONNECTION_STRING   = "serial:///dev/ttyACM0:57600" #"udp://:14550" # #

# ── CSV ADDITION ──────────────────────────────────────────────────────────
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CSV_PATH    = os.path.join(_SCRIPT_DIR, "flight_log.csv")
CSV_COLUMNS = [
    "timestamp",
    "elapsed_s",
    "state",
    "err_forward_m",
    "err_right_m",
    "err_yaw_deg",
    "cmd_fwd_ms",
    "cmd_right_ms",
    "cmd_down_ms",
    "cmd_yaw_degs",
    "altitude_m",
    "alt_source",
    "raw_distance_m",
    "true_altitude_m",
    "target_altitude_m",
    "roll_deg",
    "pitch_deg",
    "cos_tilt",
    "error_alt",
    "mtf_distance_mm",
    "mtf_flow_vel_x",
    "mtf_flow_vel_y",
]
# ── END CSV ADDITION ──────────────────────────────────────────────────────


# ============================================================================
# SHARED ALTITUDE STATE  (H-Flow tilt-corrected)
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
    flow_vel_x:      float = 0.0   # ← CSV ADDITION (needed by log_row, defaults 0.0)
    flow_vel_y:      float = 0.0   # ← CSV ADDITION


_alt      = AltitudeData()
_alt_lock = threading.Lock()


def _recompute_tilt():
    """Call only while holding _alt_lock."""
    cos_tilt = np.cos(_alt.roll_rad) * np.cos(_alt.pitch_rad)
    if cos_tilt > 0.5:
        _alt.true_altitude_m = _alt.raw_distance_m * cos_tilt


def get_alt() -> AltitudeData:
    import copy
    with _alt_lock:
        return copy.copy(_alt)


# ============================================================================
# ALTITUDE THREAD  — own OS thread + own asyncio loop
# Streams H-Flow distance + attitude from Pixhawk at 50 Hz.
# Completely isolated from main flight loop.
# ============================================================================

class AltitudeThread:
    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self._thread: Optional[threading.Thread] = None
        self._stop   = threading.Event()
        self.ready   = threading.Event()   # set on first distance reading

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
                print("[AltThread] ✓ Connected")
                break

        await self._set_rates(drone)
        asyncio.ensure_future(self._stream_distance(drone))
        asyncio.ensure_future(self._stream_attitude(drone))
        asyncio.ensure_future(self._keepalive(drone))

        while not self._stop.is_set():
            await asyncio.sleep(0.1)

    async def _set_rates(self, drone):
        try:
            await drone.telemetry.set_rate_distance_sensor(50.0)
            await drone.telemetry.set_rate_attitude_euler(50.0)
        except Exception:
            pass

    async def _keepalive(self, drone):
        """Re-request 50 Hz every 2 s — PX4 resets rates on mode changes."""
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


# ============================================================================
# ARUCO DETECTOR  — runs in its own thread, shares latest pose
# ============================================================================

@dataclass
class MarkerPose:
    detected:   bool  = False
    x_m:        float = 0.0    # lateral offset  (right = +)
    y_m:        float = 0.0    # forward offset  (forward = +)
    z_m:        float = 0.0    # vertical offset
    yaw_deg:    float = 0.0
    distance_m: float = 0.0
    timestamp:  float = 0.0


class ArucoDetector:
    def __init__(self, camera_index=0, marker_id=42,
                 marker_size=MARKER_SIZE_M):
        self.marker_id   = marker_id
        self.marker_size = marker_size

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50)
        self.detector   = cv2.aruco.ArucoDetector(
            self.aruco_dict, cv2.aruco.DetectorParameters())

        self.camera_index  = camera_index
        self.cap           = None
        self.frame_width   = 640
        self.frame_height  = 480

        fx = fy = self.frame_width * 1.2
        self.camera_matrix = np.array(
            [[fx,  0,  self.frame_width  / 2],
             [ 0, fy,  self.frame_height / 2],
             [ 0,  0,  1]], dtype=float)
        self.dist_coeffs = np.zeros((5, 1))

        self.running          = False
        self.thread           = None
        self.lock             = threading.Lock()
        self.current_pose     = MarkerPose()
        self.frame_count      = 0
        self.detection_count  = 0

    def start(self):
        print("\n" + "=" * 70)
        print("CAMERA INITIALIZATION  (Jetson Nano)")
        print("=" * 70)

        self.cap = cv2.VideoCapture(self.camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Cannot open camera at index {self.camera_index}. "
                "Check that the camera is connected to the Jetson Nano.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS,          30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE,    1)
        self.cap.set(cv2.CAP_PROP_FOURCC,
                     cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))

        print("Warming up camera...")
        for _ in range(10):
            self.cap.read()
            time.sleep(0.05)

        self.frame_width  = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.frame_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"✓ Camera ready: {self.frame_width}×{self.frame_height}")
        print(f"✓ Tracking ArUco marker ID: {self.marker_id}  "
              f"({self.marker_size*100:.0f} cm)")
        print("=" * 70)

        self.running = True
        self.thread  = threading.Thread(
            target=self._loop, daemon=True, name="aruco-thread")
        self.thread.start()
        print("✓ Detection thread started\n")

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

            # Draw crosshair at frame centre
            cx, cy = self.frame_width // 2, self.frame_height // 2
            cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (0, 255, 0), 1)
            cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (0, 255, 0), 1)

            pose = MarkerPose(timestamp=time.time())

            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for i, corner in enumerate(corners):
                    if ids[i][0] != self.marker_id:
                        continue
                    self.detection_count += 1

                    obj_pts = np.array([
                        [-self.marker_size / 2,  self.marker_size / 2, 0],
                        [ self.marker_size / 2,  self.marker_size / 2, 0],
                        [ self.marker_size / 2, -self.marker_size / 2, 0],
                        [-self.marker_size / 2, -self.marker_size / 2, 0]
                    ], dtype=np.float32)

                    ok, rvec, tvec = cv2.solvePnP(
                        obj_pts, corner[0],
                        self.camera_matrix, self.dist_coeffs,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE)

                    if ok:
                        cv2.drawFrameAxes(
                            frame, self.camera_matrix, self.dist_coeffs,
                            rvec, tvec, self.marker_size * 0.5)

                        R, _  = cv2.Rodrigues(rvec)
                        Rc2m  = R.T
                        t     = -Rc2m @ tvec

                        yaw = np.degrees(
                            np.arctan2(Rc2m[1, 0], Rc2m[0, 0]))

                        pose.detected   = True
                        pose.x_m        = float(t[0][0])
                        pose.y_m        = float(t[1][0])
                        pose.z_m        = float(t[2][0])
                        pose.yaw_deg    = float(yaw)
                        pose.distance_m = float(np.linalg.norm(t))

                        self._draw_hud(frame, pose)
                        break

            if not pose.detected:
                cv2.putText(
                    frame,
                    f"Searching marker {self.marker_id}...",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.65, (0, 0, 255), 2)

            with self.lock:
                self.current_pose = pose

            cv2.imshow("ArUco Mission", frame)
            cv2.waitKey(1)

    def _draw_hud(self, frame, pose):
        ov = frame.copy()
        cv2.rectangle(ov, (5, 5), (440, 120), (230, 245, 255), -1)
        cv2.rectangle(ov, (5, 5), (440, 120), (180, 200, 220),  2)
        frame[:] = cv2.addWeighted(ov, 0.8, frame, 0.2, 0)

        cv2.putText(frame, f"Marker {self.marker_id} DETECTED",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 120, 0), 2)
        cv2.putText(frame,
                    f"  X:{pose.x_m:+.3f}m  Y:{pose.y_m:+.3f}m  "
                    f"Z:{pose.z_m:+.3f}m",
                    (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (0, 0, 180), 1)
        cv2.putText(frame,
                    f"  Dist:{pose.distance_m:.3f}m  "
                    f"Yaw:{pose.yaw_deg:+.1f}°",
                    (10, 72), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (0, 0, 139), 1)

        ad = get_alt()
        alt_str = (f"  HFlow:{ad.true_altitude_m:.3f}m"
                   if ad.distance_ok else "  HFlow:N/A")
        cv2.putText(frame, alt_str,
                    (10, 95), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (0, 128, 0), 1)

    def get_pose(self) -> MarkerPose:
        with self.lock:
            return self.current_pose


# ============================================================================
# ALTITUDE PID
# ============================================================================

class AltitudePID:
    def __init__(self, kp=1.5, ki=0.08, kd=0.04,
                 max_vel=0.3, deadzone=0.02):
        self.kp       = kp
        self.ki       = ki
        self.kd       = kd
        self.max_vel  = max_vel
        self.deadzone = deadzone
        self._integral  = 0.0
        self._prev_err  = 0.0
        self._prev_t    = time.time()

    def reset(self):
        self._integral = 0.0
        self._prev_err = 0.0
        self._prev_t   = time.time()

    def compute(self, current_alt: float, target_alt: float) -> float:
        """Returns down_m_s in NED (+ve = descend, -ve = climb)."""
        now = time.time()
        dt  = max(now - self._prev_t, 0.001)
        self._prev_t = now

        err = current_alt - target_alt   # +ve = too high → need to descend
        if abs(err) < self.deadzone:
            err            = 0.0
            self._integral = 0.0

        self._integral = np.clip(self._integral + err * dt, -1.0, 1.0)
        deriv = (err - self._prev_err) / dt
        self._prev_err = err

        cmd = (self.kp * err
               + self.ki * self._integral
               + self.kd * deriv)
        return float(np.clip(cmd, -self.max_vel, self.max_vel))


# ============================================================================
# HORIZONTAL PID  ← PID ADDITION (replaces inline P-only math)
# Ki=0, Kd=0 — only Kp is active; update Ki/Kd here when ready to tune
# ============================================================================

class HorizontalPID:
    """
    Full PID for a single horizontal or yaw axis.
    Ki and Kd are set to 0.0 so behaviour is identical to the original
    P-only control until you fill in values for further study.
    """
    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 max_output: float = 0.5, deadzone: float = 0.03,
                 windup: float = 1.0):
        self.kp         = kp
        self.ki         = ki          # 0.0 — update when ready
        self.kd         = kd          # 0.0 — update when ready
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

        cmd = (self.kp * error
               + self.ki * self._integral
               + self.kd * deriv)
        return float(np.clip(cmd, -self.max_output, self.max_output))

# ── END PID ADDITION ──────────────────────────────────────────────────────


# ============================================================================
# CSV LOGGER  ← CSV ADDITION (entire class)
# ============================================================================

class CSVLogger:
    """
    Opens (or appends to) flight_log.csv next to this script.
    Flushes immediately after every row — safe even on crash.
    """
    def __init__(self, path: str):
        self.path    = path
        file_exists  = os.path.isfile(path)
        self._f      = open(path, "a", newline="")
        self._writer = csv.DictWriter(self._f, fieldnames=CSV_COLUMNS)
        if not file_exists or os.path.getsize(path) == 0:
            self._writer.writeheader()
            self._f.flush()
        print(f"  CSV log : {path}")

    def log_row(self, elapsed_s, state,
                err_fwd, err_right, err_yaw,
                cmd_fwd, cmd_right, cmd_down, cmd_yaw,
                altitude, alt_source,
                raw_distance_m, true_altitude_m, target_altitude_m,
                roll_deg, pitch_deg, cos_tilt, error_alt,
                mtf_distance_mm, mtf_flow_vel_x, mtf_flow_vel_y):
        self._writer.writerow({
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
        })
        self._f.flush()

    def close(self):
        self._f.close()

# ── END CSV ADDITION ──────────────────────────────────────────────────────


# ============================================================================
# MAIN MISSION
# ============================================================================

async def run_mission(target_altitude_m: float):
    """
    Full mission:
      Connect (USB) → Arm → Takeoff → Search ArUco →
      Center (XY + Yaw) → Land → Disarm
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

    # ── Horizontal gains ──────────────────────────────────────────────────
    # Kp values unchanged from original.
    # Ki=0.0 and Kd=0.0 so output is identical to original P-only control.
    # Fill in Ki/Kd here when ready to tune further.
    KP_FORWARD  = 0.8    # gain on Y error  → forward/backward
    KI_FORWARD  = 0.01   # integral gain on forward/backward error  ← PID ADDITION
    KD_FORWARD  = 0.00011    # derivative gain on forward/backward error  ← PID ADDITION

    KP_RIGHT    = 0.8    # gain on X error  → right/left  
    KI_RIGHT    = 0.012   # integral gain on right/left error  ← PID ADDITION
    KD_RIGHT    = 0.00015    # derivative gain on right/left error  ← PID ADDITION   

    KP_YAW      = 0.5    # gain on yaw error → yaw rate  
    KI_YAW      = 0.15    # integral gain on yaw error  ← PID ADDITION
    KD_YAW      = 0.000012    # derivative gain on yaw error  ← PID ADDITION   

    MAX_HORIZ   = 0.8    # m/s                                  
    MAX_YAW     = 15.0   # deg/s                                 

    # ── PID ADDITION — one controller per axis, Ki=Kd=0 ──────────────────
    pid_fwd   = HorizontalPID(kp=KP_FORWARD, ki=KI_FORWARD, kd=KD_FORWARD,
                               max_output=MAX_HORIZ)
    pid_right = HorizontalPID(kp=KP_RIGHT,   ki=KI_RIGHT, kd=KD_RIGHT,
                               max_output=MAX_HORIZ)
    pid_yaw   = HorizontalPID(kp=KP_YAW,     ki=KI_YAW, kd=KD_YAW,
                               max_output=MAX_YAW)
    # ── END PID ADDITION ──────────────────────────────────────────────────

    alt_pid = AltitudePID(kp=1.5, ki=0.08, kd=0.04,
                          max_vel=0.3, deadzone=0.02)

    # ── CSV ADDITION — create logger ──────────────────────────────────────
    csv_log = CSVLogger(CSV_PATH)
    # ── END CSV ADDITION ──────────────────────────────────────────────────

    # ── Start camera + detector ───────────────────────────────────────────
    detector = ArucoDetector(
        camera_index=CAMERA_INDEX,
        marker_id=MARKER_ID,
        marker_size=MARKER_SIZE_M)
    detector.start()

    # ── Connect to Pixhawk via USB ────────────────────────────────────────
    print("\n" + "=" * 70)
    print("CONNECTING TO PIXHAWK  (USB)")
    print("=" * 70)
    drone = System()
    print(f"Connecting to {CONNECTION_STRING}...")
    await drone.connect(system_address=CONNECTION_STRING)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Pixhawk connected via USB")
            break

    # ── Start altitude thread ─────────────────────────────────────────────
    alt_thread = AltitudeThread(CONNECTION_STRING)
    alt_thread.start()

    print("Waiting for H-Flow data...")
    if alt_thread.ready.wait(timeout=10.0):
        ad = get_alt()
        print(f"✓ H-Flow ready: {ad.true_altitude_m:.3f} m  "
              f"(raw {ad.raw_distance_m*100:.0f} cm)")
    else:
        print("⚠  H-Flow not responding — will use PX4 barometer altitude")

    # ── Wait for GPS fix ──────────────────────────────────────────────────
    print("\nWaiting for GPS fix + home position...")
    #async for health in drone.telemetry.health():
        #print(f"  GPS:{health.is_global_position_ok}  "
              #f"Home:{health.is_home_position_ok}  "
              #f"Local:{health.is_local_position_ok}", end='\r')
        #if health.is_global_position_ok and health.is_home_position_ok:
            #print("\n✓ GPS fix OK, home set")
            #break
        #await asyncio.sleep(0.5)

    # ── Arm ───────────────────────────────────────────────────────────────
    print("\nArming...")
    await drone.action.arm()
    print("✓ Armed")
    await asyncio.sleep(1.0)

    # ── Takeoff ───────────────────────────────────────────────────────────
    print(f"\nTaking off to {target_altitude_m} m...")
    await drone.action.set_takeoff_altitude(target_altitude_m)
    await drone.action.takeoff()

    # Monitor climb — prefer H-Flow, fall back to PX4 barometer
    print("Monitoring takeoff altitude...")
    t0 = time.time()
    while time.time() - t0 < 30:
        ad = get_alt()
        if ad.distance_ok:
            alt = ad.true_altitude_m
            print(f"  H-Flow: {alt:.3f} m / {target_altitude_m} m", end='\r')
        else:
            async for pos in drone.telemetry.position():
                alt = pos.relative_altitude_m
                print(f"  PX4 baro: {alt:.2f} m / {target_altitude_m} m",
                      end='\r')
                break

        if alt >= target_altitude_m * 0.95:
            print(f"\n✓ Takeoff complete — altitude: {alt:.2f} m")
            break
        await asyncio.sleep(0.05)
    else:
        print("\n⚠  Takeoff timeout — continuing")

    print("Stabilizing for 2 seconds...")
    await asyncio.sleep(2.0)
    alt_pid.reset()
    # ── PID ADDITION — reset horizontal PIDs after takeoff transient ──────
    pid_fwd.reset()
    pid_right.reset()
    pid_yaw.reset()
    # ── END PID ADDITION ──────────────────────────────────────────────────

    # ── Switch to Offboard mode ───────────────────────────────────────────
    print("\nStarting Offboard mode...")
    await drone.offboard.set_velocity_body(
        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))

    try:
        await drone.offboard.start()
        print("✓ Offboard ACTIVE")
    except OffboardError as e:
        print(f"✗ Offboard failed: {e}")
        print("  Check: COM_RCL_EXCEPT=4  COM_OF_LOSS_T=2.0")
        await drone.action.return_to_launch()
        detector.stop()
        alt_thread.stop()
        csv_log.close()          # ← CSV ADDITION
        return

    # ── Mission states ────────────────────────────────────────────────────
    STATE_SEARCH  = "SEARCH"
    STATE_CENTER  = "CENTER"
    STATE_LAND    = "LAND"

    state          = STATE_SEARCH
    centered_since = None

    # ── CSV ADDITION — variables in scope for log_row ─────────────────────
    err_forward = err_right = err_yaw = 0.0
    fwd_cmd = right_cmd = yaw_cmd = 0.0
    cur_alt    = 0.0
    alt_source = "baro"
    # ── END CSV ADDITION ──────────────────────────────────────────────────

    print("\n" + "=" * 70)
    print("MISSION STARTED")
    print(f"  Phase 1 : SEARCH  — rotating at {SEARCH_YAW_RATE} deg/s")
    print(f"  Phase 2 : CENTER  — XY thresh ±{CENTER_XY_THRESH_M*100:.0f} cm  "
          f"Yaw thresh ±{CENTER_YAW_THRESH_DEG}°")
    print(f"  Phase 3 : LAND   — auto-land when centered for "
          f"{CENTER_HOLD_SECS} s")
    print("Press Ctrl+C to abort")
    print("=" * 70 + "\n")

    loop_t  = time.time()
    last_st = time.time()

    try:
        while state != STATE_LAND:
            pose = detector.get_pose()
            ad   = get_alt()

            # ── Current altitude ──────────────────────────────────────────
            if ad.distance_ok:
                cur_alt    = ad.true_altitude_m
                alt_source = "hflow"             # ← CSV ADDITION
            else:
                async for pos in drone.telemetry.position():
                    cur_alt = pos.relative_altitude_m
                    break
                alt_source = "baro"              # ← CSV ADDITION

            # ── Altitude PID (runs in all states) ─────────────────────────
            down_cmd = alt_pid.compute(cur_alt, target_altitude_m)

            # ── STATE: SEARCH ─────────────────────────────────────────────
            if state == STATE_SEARCH:
                # ── CSV ADDITION — zero errors while searching ─────────────
                err_forward = err_right = err_yaw = 0.0
                fwd_cmd = right_cmd = yaw_cmd = 0.0
                # ── END CSV ADDITION ──────────────────────────────────────
                # ── PID ADDITION — reset integrators on re-entry ──────────
                pid_fwd.reset()
                pid_right.reset()
                pid_yaw.reset()
                # ── END PID ADDITION ──────────────────────────────────────

                if pose.detected:
                    print(f"\n✓ Marker detected!  "
                          f"X:{pose.x_m:+.3f}m  Y:{pose.y_m:+.3f}m  "
                          f"Yaw:{pose.yaw_deg:+.1f}°")
                    print("→ Switching to CENTER phase\n")
                    state          = STATE_CENTER
                    centered_since = None
                else:
                    # Slow yaw rotation to scan
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = 0.0,
                            right_m_s      = 0.0,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = 0.0 # SEARCH_YAW_RATE
                        )
                    )

            # ── STATE: CENTER ─────────────────────────────────────────────
            elif state == STATE_CENTER:
                if not pose.detected:
                    # Marker lost — go back to search
                    print("\n⚠  Marker lost → back to SEARCH")
                    state          = STATE_SEARCH
                    centered_since = None
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                else:
                    err_right   =  pose.x_m       # +ve → move right
                    err_forward =  pose.y_m        # +ve → move forward
                    err_yaw     =  pose.yaw_deg    # +ve → rotate CW

                    # Normalise yaw error to [-180, 180]
                    while err_yaw >  180: err_yaw -= 360
                    while err_yaw < -180: err_yaw += 360

                    # ── PID ADDITION — replaces inline np.clip(KP*err) ────
                    # With Ki=Kd=0 this is mathematically identical to the
                    # original: fwd_cmd = clip(KP_FORWARD * err_forward, ±MAX)
                    fwd_cmd   = pid_fwd.compute(err_forward)
                    right_cmd = pid_right.compute(err_right)
                    yaw_cmd   = pid_yaw.compute(err_yaw)
                    # ── END PID ADDITION ──────────────────────────────────

                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = fwd_cmd,
                            right_m_s      = right_cmd,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = yaw_cmd
                        )
                    )

                    # Check if centered
                    xy_ok  = (abs(err_forward) < CENTER_XY_THRESH_M and
                              abs(err_right)   < CENTER_XY_THRESH_M)
                    yaw_ok = abs(err_yaw) < CENTER_YAW_THRESH_DEG

                    if xy_ok and yaw_ok:
                        if centered_since is None:
                            centered_since = time.time()
                            print(f"\n✓ Centered!  Holding for "
                                  f"{CENTER_HOLD_SECS} s...")
                        elif time.time() - centered_since >= CENTER_HOLD_SECS:
                            print("\n✓ Center hold complete → LANDING")
                            state = STATE_LAND
                    else:
                        centered_since = None   # reset if drifted out

            # ── Periodic status print ─────────────────────────────────────
            now = time.time()
            if now - last_st >= 1.0:
                alt_str = (f"HFlow:{cur_alt:.3f}m"
                           if ad.distance_ok else f"Baro:{cur_alt:.2f}m")
                if pose.detected:
                    print(f"[{now-loop_t:.0f}s] {state:6s} | "
                          f"X:{pose.x_m:+.3f} Y:{pose.y_m:+.3f} "
                          f"Yaw:{pose.yaw_deg:+.1f}° | "
                          f"Fwd:{fwd_cmd if state==STATE_CENTER else 0.0:+.2f} "
                          f"Rt:{right_cmd if state==STATE_CENTER else 0.0:+.2f} "
                          f"Dn:{down_cmd:+.2f} | {alt_str}")
                else:
                    print(f"[{now-loop_t:.0f}s] {state:6s} | "
                          f"No marker | {alt_str}")

                # ── CSV ADDITION — write one row per second ───────────────
                elapsed    = now - loop_t
                _cos_tilt  = float(np.cos(ad.roll_rad) * np.cos(ad.pitch_rad))
                _error_alt = cur_alt - target_altitude_m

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
                # ── END CSV ADDITION ──────────────────────────────────────

                last_st = now

            await asyncio.sleep(0.04)   # 25 Hz

    except KeyboardInterrupt:
        print("\n\n⚠  Aborted by user")
        print("Stopping offboard and RTL...")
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
        csv_log.close()          # ← CSV ADDITION
        return

    # ── LANDING SEQUENCE ──────────────────────────────────────────────────
    print("\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)

    # Stop lateral movement — hold position
    print("Stopping lateral movement...")
    for _ in range(25):
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.04)

    # Stop offboard, hand back to PX4 land mode
    print("Stopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except Exception as e:
        print(f"⚠  {e}")

    print("Commanding land...")
    await drone.action.land()
    print("✓ Land command sent")

    # Monitor descent and disarm at DISARM_ALT_M
    print(f"Monitoring descent — will disarm at ≤ {DISARM_ALT_M} m ...\n")
    async for pos in drone.telemetry.position():
        alt = pos.relative_altitude_m
        ad  = get_alt()
        display_alt = ad.true_altitude_m if ad.distance_ok else alt

        print(f"  Altitude: {display_alt:.3f} m", end='\r')

        if display_alt <= DISARM_ALT_M:
            print(f"\n✓ Altitude ≤ {DISARM_ALT_M} m — disarming")
            try:
                await drone.action.disarm()
                print("✓ DISARMED")
            except Exception as e:
                print(f"⚠  Disarm: {e}")
            break

        await asyncio.sleep(0.1)

    print("\n" + "=" * 70)
    print("MISSION COMPLETE")
    print(f"  CSV saved to: {CSV_PATH}")   # ← CSV ADDITION
    print("=" * 70)

    detector.stop()
    alt_thread.stop()
    csv_log.close()          # ← CSV ADDITION


# ============================================================================
# ENTRY POINT
# ============================================================================

if __name__ == "__main__":
    print("\n" + "=" * 70)
    print("ARUCO-GUIDED DRONE  —  JETSON NANO ON-BOARD")
    print("=" * 70)
    print(f"  Connection  : {CONNECTION_STRING}")
    print(f"  Camera      : index {CAMERA_INDEX}")
    print(f"  Marker ID   : {MARKER_ID}  ({MARKER_SIZE_M*100:.0f} cm)")
    print(f"  Disarm alt  : ≤ {DISARM_ALT_M} m")
    print(f"  CSV log     : {CSV_PATH}")   # ← CSV ADDITION
    print("\n  Requirements:")
    print("    pip install mavsdk opencv-python numpy")
    print("    PX4 params: COM_RCL_EXCEPT=4  EKF2_RNG_CTRL=1")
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
                print(f"✓ Takeoff altitude: {target_height} m")
                break
            print("⚠  Must be 0.5–10.0 m")
        except ValueError:
            print("⚠  Invalid number")

    print("\n" + "=" * 70)
    print("STARTING MISSION")
    print("=" * 70)

    try:
        asyncio.run(run_mission(target_height))
    except KeyboardInterrupt:
        print("\n\nInterrupted")
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()