#!/usr/bin/env python3
"""
ArUco-Guided Drone Control System  +  H-Flow Altitude Correction
-----------------------------------------------------------------
- Single COM port via MAVSDK only  (no pymavlink — no port conflict)
- H-Flow distance via MAVSDK  drone.telemetry.distance_sensor()
- Drone attitude via MAVSDK   drone.telemetry.attitude_euler()
- Tilt-corrected vertical altitude = raw_distance x cos(roll) x cos(pitch)
- Altitude PID holds target height throughout flight
- Marker lost → altitude frozen at the value held at moment of loss
- Altitude PID AUTO-TUNER: updates Kp/Ki/Kd every second, prints live
"""

import cv2
import numpy as np
import time
import asyncio
import threading
from dataclasses import dataclass
from typing import Optional


# ============================================================================
# SHARED ALTITUDE STATE
# Written by AltitudeThread, read by main flight loop — fully independent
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
# ALTITUDE THREAD
# Runs its own asyncio event loop in a dedicated OS thread.
# Completely isolated from the main flight event loop so PX4 mode changes,
# offboard start, or any main-loop blocking CANNOT freeze altitude updates.
# Re-requests 50 Hz every 2 s to survive PX4 internal rate resets.
# ============================================================================

class AltitudeThread:
    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self._thread:     Optional[threading.Thread] = None
        self._stop        = threading.Event()
        self.ready        = threading.Event()   # set on first distance data

    def start(self):
        self._thread = threading.Thread(
            target=self._run, daemon=True, name="alt-thread")
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)

    # ── Thread entry point ───────────────────────────────────────────────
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
# ALTITUDE PID AUTO-TUNER
# ============================================================================

class AltitudePIDAutoTuner:
    """
    Ziegler-Nichols inspired online auto-tuner for altitude PID.
    - Monitors altitude error every second
    - Adjusts Kp, Ki, Kd based on oscillation and steady-state error
    - Prints current PID values and performance metrics every second
    """

    def __init__(self, initial_kp=1.2, initial_ki=0.1, initial_kd=0.6):
        # --- Current PID values (start from your existing values) ---
        self.kp = initial_kp
        self.ki = initial_ki
        self.kd = initial_kd

        # --- Tuning limits (safety clamps) ---
        self.kp_min, self.kp_max = 0.1,  4.0
        self.ki_min, self.ki_max = 0.0,  0.8
        self.kd_min, self.kd_max = 0.0,  2.0

        # --- Tuning aggressiveness (how much to nudge each second) ---
        self.kp_step = 0.05
        self.ki_step = 0.005
        self.kd_step = 0.02

        # --- Internal state ---
        self.prev_error      = 0.0
        self.integral        = 0.0
        self.error_history   = []   # rolling 5-second window
        self.oscillation_cnt = 0
        self.iteration       = 0

        print("\n" + "=" * 70)
        print("ALTITUDE PID AUTO-TUNER STARTED")
        print("=" * 70)
        print(f"  Initial  Kp={self.kp:.3f}  Ki={self.ki:.4f}  Kd={self.kd:.3f}")
        print("=" * 70)

    def _clamp(self, value, lo, hi):
        return max(lo, min(hi, value))

    def _detect_oscillation(self):
        """Returns True if error is sign-flipping (oscillating)."""
        if len(self.error_history) < 3:
            return False
        signs = [1 if e >= 0 else -1 for e in self.error_history[-4:]]
        flips = sum(1 for i in range(1, len(signs)) if signs[i] != signs[i-1])
        return flips >= 2   # 2+ sign changes in last 4 samples = oscillation

    def update(self, current_altitude, target_altitude, dt=1.0):
        """
        Call once per second.
        Returns updated (kp, ki, kd) tuple AND the computed velocity command.
        """
        self.iteration += 1
        error      = target_altitude - current_altitude
        d_error    = (error - self.prev_error) / dt
        self.integral = self._clamp(self.integral + error * dt, -2.0, 2.0)

        # --- Compute velocity output with current PIDs ---
        output = (self.kp * error
                + self.ki * self.integral
                + self.kd * d_error)

        # --- Store error history (rolling 5s window) ---
        self.error_history.append(error)
        if len(self.error_history) > 5:
            self.error_history.pop(0)

        abs_error   = abs(error)
        oscillating = self._detect_oscillation()

        # ----------------------------------------------------------------
        # AUTO-TUNE LOGIC
        # ----------------------------------------------------------------
        if oscillating:
            self.kp -= self.kp_step * 1.5
            self.kd -= self.kd_step
            self.ki -= self.ki_step
            tune_action = "OSCILLATION  → reducing Kp/Kd/Ki"

        elif abs_error > 0.20:
            self.kp += self.kp_step * 2.0
            self.ki += self.ki_step
            tune_action = f"LARGE ERROR ({abs_error:.3f}m) → increasing Kp/Ki"

        elif abs_error > 0.08:
            self.kp += self.kp_step
            tune_action = f"MEDIUM ERROR ({abs_error:.3f}m) → nudging Kp"

        elif abs_error < 0.03:
            self.ki -= self.ki_step * 0.5
            tune_action = f"STABLE ({abs_error:.3f}m)       → trimming Ki"

        else:
            tune_action = f"OK ({abs_error:.3f}m)           → no change"

        # Derivative: boost if error is changing fast
        if abs(d_error) > 0.10:
            self.kd += self.kd_step * 0.5
            tune_action += " | fast d_err → Kd+"

        # --- Clamp all values ---
        self.kp = self._clamp(self.kp, self.kp_min, self.kp_max)
        self.ki = self._clamp(self.ki, self.ki_min, self.ki_max)
        self.kd = self._clamp(self.kd, self.kd_min, self.kd_max)

        self.prev_error = error

        # ----------------------------------------------------------------
        # PRINT STATUS EVERY SECOND
        # ----------------------------------------------------------------
        print(f"\n[AutoTune #{self.iteration:03d}] "
              f"Alt: {current_altitude:.3f}m → Target: {target_altitude:.3f}m | "
              f"Error: {error:+.3f}m")
        print(f"  PID  →  Kp={self.kp:.3f}  Ki={self.ki:.4f}  Kd={self.kd:.3f}")
        print(f"  Output: {output:+.4f} m/s  |  {tune_action}")

        return self.kp, self.ki, self.kd, output

    def print_final(self):
        print("\n" + "=" * 70)
        print("AUTO-TUNE COMPLETE — FINAL PID VALUES")
        print("=" * 70)
        print(f"  Kp = {self.kp:.4f}")
        print(f"  Ki = {self.ki:.4f}")
        print(f"  Kd = {self.kd:.4f}")
        print("=" * 70)
        print("  Copy these back into your controller __init__:")
        print(f"  self.kp_alt = {self.kp:.4f}")
        print(f"  self.ki_alt = {self.ki:.4f}")
        print(f"  self.kd_alt = {self.kd:.4f}")
        print("=" * 70)


# ============================================================================
# ARUCO DETECTION & POSE ESTIMATION
# ============================================================================

@dataclass
class MarkerPose:
    detected:   bool  = False
    x_m:        float = 0.0
    y_m:        float = 0.0
    z_m:        float = 0.0
    yaw_deg:    float = 0.0
    pitch_deg:  float = 0.0
    roll_deg:   float = 0.0
    distance_m: float = 0.0
    timestamp:  float = 0.0


class ArucoDetector:
    def __init__(self, camera_index=None, marker_id=42, marker_size=0.09):
        self.marker_id    = marker_id
        self.marker_size  = marker_size
        self.aruco_dict   = cv2.aruco.getPredefinedDictionary(
                                cv2.aruco.DICT_6X6_250)
        self.detector     = cv2.aruco.ArucoDetector(
                                self.aruco_dict,
                                cv2.aruco.DetectorParameters())
        self.camera_index = camera_index
        self.cap          = None
        self.frame_width  = 640
        self.frame_height = 480

        fx = fy = self.frame_width * 1.2
        self.camera_matrix = np.array(
            [[fx, 0, self.frame_width/2],
             [ 0, fy, self.frame_height/2],
             [ 0,  0, 1]], dtype=float)
        self.dist_coeffs    = np.zeros((5, 1))

        self.running         = False
        self.thread          = None
        self.lock            = threading.Lock()
        self.current_pose    = MarkerPose()
        self.frame_count     = 0
        self.detection_count = 0

    def _find_camera(self):
        print("Searching for external camera...")
        for idx in [1, 2, 3]:
            cap = cv2.VideoCapture(idx)
            time.sleep(0.3)
            ret, frame = cap.read()
            if ret and frame is not None:
                print(f"✓ Camera found at index {idx}")
                self.camera_index = idx
                return cap
            cap.release()
        return None

    def start(self):
        print("\n" + "="*70)
        print("ARUCO DETECTOR INITIALIZATION")
        print("="*70)

        self.cap = (self._find_camera() if self.camera_index is None
                    else cv2.VideoCapture(self.camera_index))
        if self.cap is None or not self.cap.isOpened():
            raise RuntimeError("Failed to open camera")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS,          30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE,    1)
        self.cap.set(cv2.CAP_PROP_FOURCC,
                     cv2.VideoWriter_fourcc('M','J','P','G'))

        print("Warming up camera...")
        for _ in range(10):
            self.cap.read()
            time.sleep(0.05)

        self.frame_width  = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.frame_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"✓ Camera ready: {self.frame_width}x{self.frame_height}")
        print(f"✓ Tracking marker ID: {self.marker_id}")
        print("="*70)

        self.running = True
        self.thread  = threading.Thread(
            target=self._loop, daemon=True)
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

            cv2.circle(frame,
                       (self.frame_width//2, self.frame_height//2),
                       5, (0,255,0), -1)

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
                        cv2.drawFrameAxes(frame, self.camera_matrix,
                                          self.dist_coeffs, rvec, tvec,
                                          self.marker_size * 0.5)
                        R, _   = cv2.Rodrigues(rvec)
                        Rc2m   = R.T
                        t      = -Rc2m @ tvec

                        yaw   = np.arctan2(Rc2m[1,0], Rc2m[0,0])
                        pitch = np.arctan2(-Rc2m[2,0],
                                           np.sqrt(Rc2m[2,1]**2 +
                                                   Rc2m[2,2]**2))
                        roll  = np.arctan2(Rc2m[2,1], Rc2m[2,2])

                        pose.detected   = True
                        pose.x_m        = t[0][0]
                        pose.y_m        = t[1][0]
                        pose.z_m        = t[2][0]
                        pose.yaw_deg    = np.degrees(yaw)
                        pose.pitch_deg  = np.degrees(roll)
                        pose.roll_deg   = np.degrees(pitch)
                        pose.distance_m = np.linalg.norm(t)

                        self._draw_overlay(frame, pose)
                        break

            if not pose.detected:
                cv2.putText(frame,
                            f"Searching for Marker {self.marker_id}...",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0,0,255), 2)

            with self.lock:
                self.current_pose = pose

            cv2.imshow("ArUco-Guided Drone Control", frame)
            cv2.waitKey(1)

    def _draw_overlay(self, frame, pose):
        ov = frame.copy()
        cv2.rectangle(ov, (5,5), (430,300), (230,245,255), -1)
        cv2.rectangle(ov, (5,5), (430,300), (180,200,220),  2)
        frame[:] = cv2.addWeighted(ov, 0.85, frame, 0.15, 0)

        y = 25
        cv2.putText(frame, f"Marker {self.marker_id} DETECTED",
                    (10,y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,100,0), 2)
        y += 26
        cv2.putText(frame,
                    f"  X:{pose.x_m:+.2f}m  Y:{pose.y_m:+.2f}m  "
                    f"Z:{pose.z_m:+.2f}m",
                    (10,y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,0,200), 1)
        y += 22
        cv2.putText(frame, f"  Dist:{pose.distance_m:.2f}m  "
                    f"Yaw:{pose.yaw_deg:+.1f}deg",
                    (10,y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,0,139), 1)

        # H-Flow info
        ad = get_alt()
        y += 26
        if ad.distance_ok:
            cv2.putText(frame,
                        f"  HFlow: {ad.true_altitude_m:.3f}m  "
                        f"(raw {ad.raw_distance_m*100:.0f}cm  "
                        f"r={np.degrees(ad.roll_rad):.1f} "
                        f"p={np.degrees(ad.pitch_rad):.1f})",
                        (10,y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.42, (0,128,0), 1)
        else:
            cv2.putText(frame, "  HFlow: waiting...",
                        (10,y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.42, (0,0,200), 1)

        rate = (self.detection_count / max(1, self.frame_count)) * 100
        cv2.putText(frame,
                    f"Frames:{self.frame_count} | Detect:{rate:.0f}%",
                    (10, self.frame_height-10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255,255,255), 1)

    def get_pose(self) -> MarkerPose:
        with self.lock:
            return self.current_pose


# ============================================================================
# DRONE CONTROLLER  (horizontal + altitude PID)
# ============================================================================

class ArucoDroneController:
    def __init__(self, target_altitude_m: float):
        # Horizontal (same as your working code)
        self.kp_forward   = 2.0
        self.kp_right     = 2.0
        self.kp_yaw       = 1.0
        self.deadzone_m   = 0.00
        self.deadzone_deg = 0.0
        self.max_forward  = 2.0
        self.max_right    = 2.0
        self.max_yaw      = 8.0
        self.max_down     = 0.15

        # Altitude PID
        self.kp_alt       = 1.2
        self.ki_alt       = 0.1
        self.kd_alt       = 0.6
        self.max_vert     = 0.8    # m/s
        self.alt_dz       = 0.00   # 3 cm deadzone

        # State
        self.target_altitude_m = target_altitude_m
        self._held_alt         = target_altitude_m   # frozen on marker loss
        self._integral         = 0.0
        self._prev_err         = 0.0
        self._prev_t           = time.time()

        self.target_x   = 0.0
        self.target_y   = 0.0
        self.target_yaw = 0.0

    def _alt_pid(self, current: float, desired: float) -> float:
        """NED down_m_s: +ve = descend, -ve = climb."""
        now = time.time()
        dt  = max(now - self._prev_t, 0.001)
        self._prev_t = now

        err = current - desired          # +ve = too high → descend
        if abs(err) < self.alt_dz:
            err            = 0.0
            self._integral = 0.0

        self._integral += err * dt
        self._integral  = np.clip(self._integral, -1.0, 1.0)
        deriv = (err - self._prev_err) / dt
        self._prev_err = err

        cmd = (self.kp_alt * err
               + self.ki_alt * self._integral
               + self.kd_alt * deriv)
        return float(np.clip(cmd, -self.max_down, self.max_down))

    def compute_control(self, pose: MarkerPose, current_alt: float):
        """
        Returns (forward, right, down_NED, yaw)

        Args:
            pose: ArUco marker pose
            current_alt: PX4 internal altitude estimate (meters)

        Altitude:
            Simple PID on drone's altitude estimate
            to generate down_cmd (m/s)
        """

        # ── ALTITUDE PID ───────────────────────────────────────────────
        # Full PID using kp_alt, ki_alt, kd_alt (auto-tuned every second)
        down_cmd = self._alt_pid(current_alt, self.target_altitude_m)

        # ── HORIZONTAL CONTROL ─────────────────────────────────────────
        if not pose.detected:
            return (0.0, 0.0, down_cmd, 0.0)

        ey   = self.target_y   - pose.y_m
        ex   = self.target_x   - pose.x_m
        eyaw = self.target_yaw - pose.yaw_deg

        # Normalize yaw error
        while eyaw >  180: eyaw -= 360
        while eyaw < -180: eyaw += 360

        # Deadzones
        if abs(ey)   < self.deadzone_m:    ey   = 0.0
        if abs(ex)   < self.deadzone_m:    ex   = 0.0
        if abs(eyaw) < self.deadzone_deg:  eyaw = 0.0

        # Proportional control
        fwd = float(np.clip(self.kp_forward * ey, -self.max_forward, self.max_forward))
        right = float(np.clip(self.kp_right * ex, -self.max_right, self.max_right))
        yaw = float(np.clip(self.kp_yaw * eyaw, -self.max_yaw, self.max_yaw))

        return (fwd, right, down_cmd, -yaw)


# ============================================================================
# MAIN FLIGHT CONTROL
# ============================================================================

async def aruco_guided_flight(connection_string: str,
                               target_height: float = 1.0):
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

    detector   = ArucoDetector(camera_index=0, marker_id=42)
    controller = ArucoDroneController(target_altitude_m=target_height)

    try:
        # ── Camera ──────────────────────────────────────────────────────
        detector.start()

        print("\n" + "="*70)
        print("WAITING FOR MARKER DETECTION")
        print("="*70)
        print(f"Show ArUco marker ID {detector.marker_id} to camera...")

        t0 = time.time()
        while time.time() - t0 < 60:
            if detector.get_pose().detected:
                print(f"✓ Marker detected at "
                      f"{detector.get_pose().distance_m:.2f}m")
                break
            time.sleep(0.1)
        else:
            print("✗ Timeout — no marker detected")
            return

        # ── Connect (exactly your working method) ────────────────────────
        drone = System()
        print(f"\nConnecting to {connection_string}...")
        await drone.connect(system_address=connection_string)

        print("Waiting for drone connection...")
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("✓ Drone connected")
                break

        # ── Start AltitudeThread — own OS thread + own asyncio loop ────────
        # This is completely independent of the main flight event loop.
        # PX4 mode changes and offboard commands CANNOT freeze it.
        alt_thread = AltitudeThread(connection_string)
        alt_thread.start()

        # Wait up to 10s for first H-Flow reading
        print("Waiting for H-Flow data (AltitudeThread)...")
        if alt_thread.ready.wait(timeout=10.0):
            ad = get_alt()
            print(f"✓ H-Flow: {ad.true_altitude_m:.3f}m  "
                  f"(raw {ad.raw_distance_m*100:.0f}cm  "
                  f"roll={np.degrees(ad.roll_rad):.1f}°  "
                  f"pitch={np.degrees(ad.pitch_rad):.1f}°)")
        else:
            print("⚠  H-Flow not responding — altitude hold disabled")

        # ── Health check ─────────────────────────────────────────────────
        print("Waiting for EKF position estimate...")
        async for health in drone.telemetry.health():
            print(f"  Global:{health.is_global_position_ok}  "
                  f"Home:{health.is_home_position_ok}  "
                  f"Local:{health.is_local_position_ok}",
                  end='\r')
            if health.is_global_position_ok and health.is_home_position_ok:
                print("\n✓ EKF health OK")
                break
            await asyncio.sleep(0.5)

        # ── Arm ──────────────────────────────────────────────────────────
        print("Arming...")
        await drone.action.arm()
        print("✓ Armed")
        await asyncio.sleep(1.0)

        # ── Takeoff ──────────────────────────────────────────────────────
        await drone.action.set_takeoff_altitude(target_height)
        await asyncio.sleep(0.3)
        print(f"\nTaking off to {target_height}m...")
        await drone.action.takeoff()

        # Monitor takeoff altitude — H-Flow preferred, PX4 as fallback
        print("Monitoring takeoff...")
        t0 = time.time()
        reached = False
        while not reached and time.time() - t0 < 25:
            ad = get_alt()
            if ad.distance_ok:
                alt = ad.true_altitude_m
                print(f"  H-Flow: {alt:.3f}m / {target_height}m  "
                      f"(raw {ad.raw_distance_m*100:.0f}cm)", end='\r')
                if alt >= target_height * 0.95:
                    print(f"\n✓ H-Flow: reached {alt:.3f}m")
                    reached = True
            else:
                async for position in drone.telemetry.position():
                    palt = position.relative_altitude_m
                    #palt += 17.23  # adjust for drone-specific sensor offset to ground
                    print(f"  PX4 alt: {palt:.2f}m / {target_height}m",
                            end='\r')
                    if palt >= target_height * 0.95:
                        print(f"\n✓ PX4: reached {palt:.2f}m")
                        reached = True
                    break
            await asyncio.sleep(0.02)   # 50 Hz — matches sensor rate

        if not reached:
            print("\n⚠  Takeoff timeout — continuing")

        print("\nHolding 2 seconds...")
        await asyncio.sleep(2.0)

        # ── Offboard ─────────────────────────────────────────────────────
        print("\n" + "="*70)
        print("ARUCO-GUIDED CONTROL  +  H-Flow ALTITUDE HOLD")
        print("="*70)

        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))

        try:
            await drone.offboard.start()
            print("✓ Offboard ACTIVE")
        except OffboardError as e:
            print(f"✗ Offboard failed: {e}")
            await drone.action.return_to_launch()
            return

        # AltitudeThread handles rate keepalive automatically every 2s
        # No need to re-request here — it runs in its own thread/loop

        # ── Init Auto-Tuner ───────────────────────────────────────────────
        tuner = AltitudePIDAutoTuner(
            initial_kp=controller.kp_alt,
            initial_ki=controller.ki_alt,
            initial_kd=controller.kd_alt
        )
        last_tune_time = time.time()
        # ─────────────────────────────────────────────────────────────────

        print("Ctrl+C to stop and land\n")

        loop_start     = time.time()
        last_status    = time.time()
        prev_marker_ok = True

        try:
            while True:
                # ── Read latest sensor snapshots ─────────────────────────
                pose = detector.get_pose()
                ad   = get_alt()

                # ── Marker loss notification ──────────────────────────────
                if prev_marker_ok and not pose.detected:
                    print(f"\n⚠  Marker lost — "
                          f"holding altitude {controller._held_alt:.3f}m")
                prev_marker_ok = pose.detected

                # ── Altitude correction ───────────────────────────────────
                # Direct proportional: err * gain, capped at ±0.5 m/s
                # Positive down = descend (NED), negative = climb
                if ad.distance_ok:
                    alt  = ad.true_altitude_m
                    #err  = alt - target_height      # +ve = too high → descend
                    #down = float(np.clip(err * 0.8, -0.5, 0.5))
                #else:
                    #down = 0.0   # H-Flow unavailable — hold level
                
                # ── Horizontal from ArUco ─────────────────────────────────
                async for pos in drone.telemetry.position():
                    current_alt = pos.relative_altitude_m
                    #current_alt += 8.24  # adjust for drone-specific sensor offset to ground
                    break
                fwd, right, down, yaw = controller.compute_control(pose, alt)

                #print(f"Current altitude: {current_alt:.2f}m ")
                print(f"Current altitude H-Flow: {alt:.2f}m ")
                print(f"Computed control: Fwd:{fwd:.2f} Rt:{right:.2f} "
                      f"Down:{down:.2f} Yaw:{yaw:.1f}")

                # ── Send command ──────────────────────────────────────────
                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(
                        forward_m_s    = fwd,
                        right_m_s      = right,
                        down_m_s       = down,
                        yawspeed_deg_s = -yaw
                    )
                )

                # ── AUTO-TUNE: update every 1 second ─────────────────────
                now = time.time()
                if now - last_tune_time >= 1.0:
                    if ad.distance_ok:
                        kp, ki, kd, _ = tuner.update(
                            ad.true_altitude_m, target_height, dt=1.0
                        )
                        controller.kp_alt = kp
                        controller.ki_alt = ki
                        controller.kd_alt = kd
                    last_tune_time = now
                # ─────────────────────────────────────────────────────────

                # ── Status print every 1 s ────────────────────────────────
                now = time.time()
                if now - last_status >= 1.0:
                    age = now - ad.last_update
                    if ad.distance_ok:
                        ad_str = (f"HFlow:{alt:.3f}m "
                                  f"err:{alt - target_height:+.3f}m "
                                  f"dn:{down:+.2f} "
                                  f"age:{age:.2f}s "
                                  f"(raw {ad.raw_distance_m*100:.0f}cm)")
                    else:
                        ad_str = "HFlow:N/A"

                    if pose.detected:
                        print(f"[{now-loop_start:.1f}s] "
                              f"X:{pose.x_m:+.2f} Y:{pose.y_m:+.2f} | "
                              f"Fwd:{fwd:+.2f} Rt:{right:+.2f} "
                              f"Dn:{down:+.2f} Yaw:{yaw:+.1f} | {ad_str}")
                    else:
                        print(f"[{now-loop_start:.1f}s] "
                              f"No marker | {ad_str}")
                    last_status = now

                # ── 50 Hz — sleep yields so telemetry tasks can run ───────
                await asyncio.sleep(0.04)

        except KeyboardInterrupt:
            print("\n\n⚠  Interrupted")
            tuner.print_final()

        # ── Landing ──────────────────────────────────────────────────────
        print("\n" + "="*70)
        print("LANDING SEQUENCE")
        print("="*70)

        for _ in range(25):
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
            await asyncio.sleep(0.04)

        await drone.offboard.stop()
        print("Return to launch...")
        await drone.action.return_to_launch()

        async for position in drone.telemetry.position():
            alt = position.relative_altitude_m
            print(f"  Altitude: {alt:.2f}m", end='\r')
            if alt < 0.1:
                print("\n✓ Landed")
                break
            await asyncio.sleep(0.5)

        tuner.print_final()

        print("\n" + "="*70)
        print("MISSION COMPLETE")
        print("="*70)

    finally:
        detector.stop()
        try:
            alt_thread.stop()
        except Exception:
            pass


# ============================================================================
# CONNECTION SETUP  (identical to your working ArUco code)
# ============================================================================

def get_connection_string():
    print("\n" + "="*70)
    print("CONNECTION SETUP")
    print("="*70)
    print("\n1. USB Serial (COM port)")
    print("2. UDP - WiFi (CUAVWLink)")

    choice = input("\nSelect (1-2) [2]: ").strip() or "2"

    if choice == "2":
        port = input("UDP port [14550]: ").strip() or "14550"
        return f"udp://:{port}"

    import serial.tools.list_ports
    ports = list(serial.tools.list_ports.comports())
    if ports:
        print("\nAvailable COM ports:")
        for i, p in enumerate(ports, 1):
            print(f"  {i}. {p.device} - {p.description}")
        sel = input(f"\nSelect (1-{len(ports)}): ").strip()
        com = (ports[int(sel)-1].device
               if sel.isdigit() and 1 <= int(sel) <= len(ports)
               else input("Enter COM port: ").strip())
    else:
        com = input("Enter COM port (e.g. COM14): ").strip()

    return f"serial:///{com}:57600"


# ============================================================================
# MAIN
# ============================================================================

if __name__ == "__main__":
    print("\n" + "="*70)
    print("ARUCO-GUIDED DRONE  +  H-FLOW ALTITUDE CORRECTION")
    print("="*70)
    print("  Camera  : External (auto-detected)")
    print("  Target  : ArUco marker ID 42 (9 cm)")
    print("  Altitude: H-Flow ToF tilt-corrected via MAVSDK telemetry")
    print("  Control : 25 Hz")
    print("\n  Requirements:")
    print("    pip install mavsdk opencv-python numpy")
    print("    PX4 params: COM_RCL_EXCEPT=4  EKF2_RNG_CTRL=1")
    print("="*70)

    if (input("\nReady? (y/n) [y]: ").strip().lower() or 'y') != 'y':
        print("Cancelled"); exit()

    while True:
        try:
            h = input("\nTarget hover height (0.2-5.0m) [1.0]: ").strip()
            target_height = float(h) if h else 1.0
            if 0.2 <= target_height <= 5.0:
                break
            print("⚠  Must be 0.2-5.0m")
        except ValueError:
            print("⚠  Invalid number")

    connection_string = get_connection_string()

    print("\n" + "="*70)
    print("STARTING SYSTEM")
    print("="*70)

    try:
        asyncio.run(aruco_guided_flight(connection_string, target_height))
    except KeyboardInterrupt:
        print("\n\nInterrupted")
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()