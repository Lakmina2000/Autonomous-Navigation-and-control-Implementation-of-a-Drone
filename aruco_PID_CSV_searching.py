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
  4. Search for ArUco marker ID 42 while hovering (square-spiral search)
  5. When marker detected for the FIRST time → centering algorithm takes over
  6. If marker lost during centering → reverse last velocity command to
     bring marker back into frame (NO square-spiral re-search)
  7. When centered (all errors within threshold) → land
  8. Disarm automatically when altitude ≤ 0.5 m

Control:
  - Offboard VelocityBodyYawspeed at 25 Hz
  - Altitude held by PID on H-Flow (tilt-corrected ToF)
  - Horizontal centering by PID on ArUco X/Y offsets
  - Yaw correction by PID on ArUco yaw error
"""

import csv                          # ← CSV ADDITION
import os                           # ← CSV ADDITION
import cv2
import numpy as np
import time
import asyncio
import threading
from dataclasses import dataclass, field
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
    flow_vel_x:      float = 0.0
    flow_vel_y:      float = 0.0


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

        err = current_alt - target_alt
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
# HORIZONTAL PID
# ============================================================================

class HorizontalPID:
    """
    Full PID for a single horizontal or yaw axis.
    """
    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 max_output: float = 0.5, deadzone: float = 0.03,
                 windup: float = 1.0):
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

        cmd = (self.kp * error
               + self.ki * self._integral
               + self.kd * deriv)
        return float(np.clip(cmd, -self.max_output, self.max_output))


# ============================================================================
# CSV LOGGER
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


# ============================================================================
# SQUARE-SPIRAL SEARCH PATTERN
# ─────────────────────────────────────────────────────────────────────────────
# Used ONLY for the initial search before the marker has ever been seen.
# Once the marker is detected for the first time this class is never used again.
#
# Step sequence:
#   0 → turn  45°  then move 1 s      (entry step)
#   1 → turn  45°  then move 2 s  ┐
#   2 → turn  90°  then move 2 s  │  repeating square
#   3 → turn  90°  then move 2 s  │
#   4 → turn  90°  then move 2 s  ┘  → loops back to step 1
# ============================================================================

SEARCH_FWD_SPEED = 0.3      # m/s forward speed during move phase
SEARCH_YAW_SPEED = 30.0     # deg/s yaw rate during turn phase

_SEARCH_STEPS = [
    (45.0, 1.0),   # step 0 — entry: turn 45°, move 1 s
    (45.0, 2.0),   # step 1 — turn 45°, move 2 s  ← repeat starts here
    (90.0, 2.0),   # step 2
    (90.0, 2.0),   # step 3
    (90.0, 2.0),   # step 4
]
_SEARCH_REPEAT_FROM = 1


class SearchPattern:
    """
    Stateful square-spiral search sequencer.
    Call reset() on re-entry. Call tick() every control loop — returns
    (forward_m_s, yaw_deg_s).  Altitude is handled externally.
    """

    PHASE_YAW  = "YAW"
    PHASE_MOVE = "MOVE"

    def __init__(self):
        self._step_idx    = 0
        self._phase       = self.PHASE_YAW
        self._phase_start = time.time()

    def reset(self):
        self._step_idx    = 0
        self._phase       = self.PHASE_YAW
        self._phase_start = time.time()
        print("[SEARCH] Pattern reset — starting step 0")

    def tick(self) -> tuple:
        """Returns (forward_m_s, yaw_deg_s)."""
        now     = time.time()
        elapsed = now - self._phase_start
        turn_deg, move_secs = _SEARCH_STEPS[self._step_idx]

        if self._phase == self.PHASE_YAW:
            yaw_duration = turn_deg / SEARCH_YAW_SPEED
            if elapsed >= yaw_duration:
                self._phase       = self.PHASE_MOVE
                self._phase_start = now
                print(f"[SEARCH] Step {self._step_idx} — "
                      f"yaw {turn_deg:.0f}° done → moving {move_secs:.1f} s")
            return (0.0, SEARCH_YAW_SPEED)

        else:  # PHASE_MOVE
            if elapsed >= move_secs:
                next_idx = self._step_idx + 1
                if next_idx >= len(_SEARCH_STEPS):
                    next_idx = _SEARCH_REPEAT_FROM
                self._step_idx    = next_idx
                self._phase       = self.PHASE_YAW
                self._phase_start = now
                next_turn, next_move = _SEARCH_STEPS[next_idx]
                print(f"[SEARCH] Step {next_idx} — "
                      f"turning {next_turn:.0f}° then move {next_move:.1f} s")
            return (SEARCH_FWD_SPEED, 0.0)


# ============================================================================
# REVERSE-RECOVERY  (used AFTER first detection, instead of re-searching)
# ─────────────────────────────────────────────────────────────────────────────
# When the marker disappears from the camera frame during centering, this class
# replays the INVERSE of the velocity commands that were sent just before the
# marker was lost.  This nudges the drone back so the marker re-enters frame.
#
# How it works:
#   1.  While centering, the main loop continuously calls record() with the
#       current velocity commands.  We keep a short rolling window of the last
#       RECOVER_HISTORY_SECS seconds of commands.
#   2.  The moment the marker is lost, start() is called — it snapshots the
#       stored history and computes the mean forward / right / yaw that caused
#       the loss.
#   3.  tick() then commands the exact opposite velocities (clamped to
#       RECOVER_MAX_SPEED) for RECOVER_DURATION_SECS seconds.
#   4.  After the recovery duration the caller switches back to CENTER so the
#       centering PIDs take over the moment the marker is visible again.
# ============================================================================

RECOVER_HISTORY_SECS = 0.5   # how many seconds of command history to average
RECOVER_DURATION_SECS = 1.2  # how long to apply the reverse command
RECOVER_MAX_SPEED     = 0.25  # m/s cap on reverse velocity (gentler than fwd)
RECOVER_MAX_YAW       = 10.0  # deg/s cap on reverse yaw rate


class ReverseRecovery:
    """
    Records the last N seconds of centering velocity commands and, when the
    marker is lost, issues the reverse command to bring it back into frame.
    """

    def __init__(self):
        # Rolling buffer: list of (timestamp, fwd, right, yaw)
        self._history: list = []
        # Snapshot taken at loss moment
        self._rev_fwd   = 0.0
        self._rev_right = 0.0
        self._rev_yaw   = 0.0
        self._start_t   = None   # time when recovery began

    # ── called every centering tick ──────────────────────────────────────
    def record(self, fwd_cmd: float, right_cmd: float, yaw_cmd: float):
        """Store the latest velocity command with its timestamp."""
        now = time.time()
        self._history.append((now, fwd_cmd, right_cmd, yaw_cmd))
        # Prune entries older than the history window
        cutoff = now - RECOVER_HISTORY_SECS
        self._history = [e for e in self._history if e[0] >= cutoff]

    # ── called the moment the marker disappears ───────────────────────────
    def start(self, last_fwd: float, last_right: float, last_yaw: float):
        """
        Compute the reverse command from stored history (or the last known
        command if history is empty) and arm the recovery timer.
        """
        if self._history:
            avg_fwd   = float(np.mean([e[1] for e in self._history]))
            avg_right = float(np.mean([e[2] for e in self._history]))
            avg_yaw   = float(np.mean([e[3] for e in self._history]))
        else:
            # Fallback: use the single last command we received
            avg_fwd, avg_right, avg_yaw = last_fwd, last_right, last_yaw

        # Reverse and clamp
        self._rev_fwd   = float(np.clip(-avg_fwd,   -RECOVER_MAX_SPEED, RECOVER_MAX_SPEED))
        self._rev_right = float(np.clip(-avg_right, -RECOVER_MAX_SPEED, RECOVER_MAX_SPEED))
        self._rev_yaw   = float(np.clip(-avg_yaw,   -RECOVER_MAX_YAW,   RECOVER_MAX_YAW))
        self._start_t   = time.time()
        self._history.clear()   # fresh slate for next centering session

        print(f"[RECOVER] Marker lost — reversing: "
              f"fwd={self._rev_fwd:+.3f} m/s  "
              f"right={self._rev_right:+.3f} m/s  "
              f"yaw={self._rev_yaw:+.1f} deg/s  "
              f"for {RECOVER_DURATION_SECS:.1f} s")

    # ── called every recovery tick ────────────────────────────────────────
    def tick(self) -> tuple:
        """Returns (fwd_m_s, right_m_s, yaw_deg_s, finished: bool)."""
        elapsed  = time.time() - self._start_t
        finished = elapsed >= RECOVER_DURATION_SECS
        return (self._rev_fwd, self._rev_right, self._rev_yaw, finished)

    def clear_history(self):
        """Call when entering CENTER fresh so old history doesn't linger."""
        self._history.clear()


# ============================================================================
# MAIN MISSION
# ============================================================================

async def run_mission(target_altitude_m: float):
    """
    Full mission:
      Connect (USB) → Arm → Takeoff →
      SEARCH (square-spiral, initial only) →
      CENTER (PID centering) →
      RECOVER (reverse-nudge if marker lost post-first-detection) →
      LAND → Disarm
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

    # ── Horizontal gains — unchanged ──────────────────────────────────────
    KP_FORWARD  = 0.8
    KI_FORWARD  = 0.01
    KD_FORWARD  = 0.000012

    KP_RIGHT    = 0.8
    KI_RIGHT    = 0.012
    KD_RIGHT    = 0.000015

    KP_YAW      = 0.5
    KI_YAW      = 0.0105
    KD_YAW      = 0.0000102

    MAX_HORIZ   = 0.5    # m/s
    MAX_YAW     = 15.0   # deg/s

    pid_fwd   = HorizontalPID(kp=KP_FORWARD, ki=KI_FORWARD, kd=KD_FORWARD,
                               max_output=MAX_HORIZ)
    pid_right = HorizontalPID(kp=KP_RIGHT,   ki=KI_RIGHT,   kd=KD_RIGHT,
                               max_output=MAX_HORIZ)
    pid_yaw   = HorizontalPID(kp=KP_YAW,     ki=KI_YAW,     kd=KD_YAW,
                               max_output=MAX_YAW)

    alt_pid = AltitudePID(kp=1.5, ki=0.08, kd=0.04,
                          max_vel=0.3, deadzone=0.02)

    # ── Search + recovery helpers ─────────────────────────────────────────
    search_pattern   = SearchPattern()
    reverse_recovery = ReverseRecovery()

    # ── CSV logger ────────────────────────────────────────────────────────
    csv_log = CSVLogger(CSV_PATH)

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
    pid_fwd.reset()
    pid_right.reset()
    pid_yaw.reset()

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
        csv_log.close()
        return

    # ── Mission states ────────────────────────────────────────────────────
    #
    #   SEARCH  — square-spiral pattern; used ONLY before first detection
    #   CENTER  — PID centering on marker; used after first detection
    #   RECOVER — reverse-nudge after marker lost; leads back to CENTER
    #   LAND    — terminal state
    #
    # Key flag:
    #   marker_ever_detected  — becomes True the moment the marker is first
    #                           seen; after that SEARCH is never entered again.
    #
    STATE_SEARCH  = "SEARCH"
    STATE_CENTER  = "CENTER"
    STATE_RECOVER = "RECOVER"
    STATE_LAND    = "LAND"

    state                = STATE_SEARCH
    centered_since       = None
    marker_ever_detected = False   # ← gates whether we use SEARCH or RECOVER

    # CSV logging variables
    err_forward = err_right = err_yaw = 0.0
    fwd_cmd = right_cmd = yaw_cmd = 0.0
    cur_alt    = 0.0
    alt_source = "baro"

    # Initialise search pattern
    search_pattern.reset()

    print("\n" + "=" * 70)
    print("MISSION STARTED")
    print(f"  Phase 1 : SEARCH   — square-spiral (initial, one-time only)")
    print(f"  Phase 2 : CENTER   — PID centering on marker")
    print(f"  Phase 2b: RECOVER  — reverse-nudge if marker lost post-detection")
    print(f"  Phase 3 : LAND     — auto-land after {CENTER_HOLD_SECS} s centred")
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
                alt_source = "hflow"
            else:
                async for pos in drone.telemetry.position():
                    cur_alt = pos.relative_altitude_m
                    break
                alt_source = "baro"

            # ── Altitude PID (runs in all states) ─────────────────────────
            down_cmd = alt_pid.compute(cur_alt, target_altitude_m)

            # =================================================================
            # STATE: SEARCH  (square-spiral — only until first detection)
            # =================================================================
            if state == STATE_SEARCH:
                err_forward = err_right = err_yaw = 0.0

                if pose.detected:
                    # ── First-ever detection ──────────────────────────────
                    marker_ever_detected = True
                    print(f"\n✓ Marker detected for the FIRST TIME!  "
                          f"X:{pose.x_m:+.3f}m  Y:{pose.y_m:+.3f}m  "
                          f"Yaw:{pose.yaw_deg:+.1f}°")
                    print("→ Switching to CENTER — square-spiral search DONE\n")
                    # Stop all movement before handing to centering PIDs
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                    pid_fwd.reset()
                    pid_right.reset()
                    pid_yaw.reset()
                    reverse_recovery.clear_history()
                    fwd_cmd = right_cmd = yaw_cmd = 0.0
                    state          = STATE_CENTER
                    centered_since = None

                else:
                    # ── Execute square-spiral step ─────────────────────────
                    srch_fwd, srch_yaw = search_pattern.tick()
                    fwd_cmd   = srch_fwd
                    right_cmd = 0.0
                    yaw_cmd   = srch_yaw
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = fwd_cmd,
                            right_m_s      = right_cmd,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = yaw_cmd
                        )
                    )

            # =================================================================
            # STATE: CENTER  (PID centering — marker should be visible)
            # =================================================================
            elif state == STATE_CENTER:
                if not pose.detected:
                    # ── Marker lost ───────────────────────────────────────
                    print("\n⚠  Marker lost during centering")
                    # Arm the reverse-recovery using the last issued commands
                    reverse_recovery.start(fwd_cmd, right_cmd, yaw_cmd)
                    # Stop immediately before reverse starts
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                    state          = STATE_RECOVER
                    centered_since = None

                else:
                    # ── Normal centering ──────────────────────────────────
                    err_right   =  pose.x_m
                    err_forward =  pose.y_m
                    err_yaw     =  pose.yaw_deg

                    while err_yaw >  180: err_yaw -= 360
                    while err_yaw < -180: err_yaw += 360

                    fwd_cmd   = pid_fwd.compute(err_forward)
                    right_cmd = pid_right.compute(err_right)
                    yaw_cmd   = pid_yaw.compute(err_yaw)

                    # Record every command so recovery can reverse it
                    reverse_recovery.record(fwd_cmd, right_cmd, yaw_cmd)

                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = fwd_cmd,
                            right_m_s      = right_cmd,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = yaw_cmd
                        )
                    )

                    # Check if centred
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
                        centered_since = None

            # =================================================================
            # STATE: RECOVER  (reverse-nudge to bring marker back into frame)
            # =================================================================
            elif state == STATE_RECOVER:
                if pose.detected:
                    # ── Marker reappeared — go straight back to CENTER ─────
                    print("\n✓ Marker reacquired — resuming CENTER\n")
                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                    pid_fwd.reset()
                    pid_right.reset()
                    pid_yaw.reset()
                    reverse_recovery.clear_history()
                    fwd_cmd = right_cmd = yaw_cmd = 0.0
                    state          = STATE_CENTER
                    centered_since = None

                else:
                    # ── Apply reverse velocity ─────────────────────────────
                    rv_fwd, rv_right, rv_yaw, finished = reverse_recovery.tick()

                    fwd_cmd   = rv_fwd
                    right_cmd = rv_right
                    yaw_cmd   = rv_yaw

                    await drone.offboard.set_velocity_body(
                        VelocityBodyYawspeed(
                            forward_m_s    = fwd_cmd,
                            right_m_s      = right_cmd,
                            down_m_s       = down_cmd,
                            yawspeed_deg_s = yaw_cmd
                        )
                    )

                    if finished:
                        # Recovery window expired — hover and wait a moment
                        # to let the camera stabilise before checking again.
                        # Then go back to CENTER (which immediately detects
                        # loss again and will retry if marker still not visible).
                        print("[RECOVER] Recovery window expired — hovering "
                              "briefly then resuming CENTER")
                        await drone.offboard.set_velocity_body(
                            VelocityBodyYawspeed(0.0, 0.0, down_cmd, 0.0))
                        await asyncio.sleep(0.5)
                        pid_fwd.reset()
                        pid_right.reset()
                        pid_yaw.reset()
                        reverse_recovery.clear_history()
                        fwd_cmd = right_cmd = yaw_cmd = 0.0
                        state          = STATE_CENTER
                        centered_since = None

            # ── Periodic status print ─────────────────────────────────────
            now = time.time()
            if now - last_st >= 1.0:
                alt_str = (f"HFlow:{cur_alt:.3f}m"
                           if ad.distance_ok else f"Baro:{cur_alt:.2f}m")
                if pose.detected:
                    print(f"[{now-loop_t:.0f}s] {state:7s} | "
                          f"X:{pose.x_m:+.3f} Y:{pose.y_m:+.3f} "
                          f"Yaw:{pose.yaw_deg:+.1f}° | "
                          f"Fwd:{fwd_cmd:+.2f} "
                          f"Rt:{right_cmd:+.2f} "
                          f"Dn:{down_cmd:+.2f} | {alt_str}")
                else:
                    print(f"[{now-loop_t:.0f}s] {state:7s} | "
                          f"No marker | {alt_str}")

                # ── CSV log ───────────────────────────────────────────────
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
        csv_log.close()
        return

    # ── LANDING SEQUENCE ──────────────────────────────────────────────────
    print("\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)

    print("Stopping lateral movement...")
    for _ in range(25):
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.04)

    print("Stopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except Exception as e:
        print(f"⚠  {e}")

    print("Commanding land...")
    await drone.action.land()
    print("✓ Land command sent")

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
    print("ARUCO-GUIDED DRONE  —  JETSON NANO ON-BOARD")
    print("=" * 70)
    print(f"  Connection  : {CONNECTION_STRING}")
    print(f"  Camera      : index {CAMERA_INDEX}")
    print(f"  Marker ID   : {MARKER_ID}  ({MARKER_SIZE_M*100:.0f} cm)")
    print(f"  Disarm alt  : ≤ {DISARM_ALT_M} m")
    print(f"  CSV log     : {CSV_PATH}")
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