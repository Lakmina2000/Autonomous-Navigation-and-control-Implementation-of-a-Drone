"""
ArUco Marker Guided Drone Centering — BENCH TEST (No Props / No Takeoff)
=========================================================================
ARCHITECTURE FIX:
  - Camera + cv2.imshow  →  MAIN THREAD  (required on Windows)
  - Drone offboard loop  →  BACKGROUND THREAD (asyncio.run)

Flow:
  1. Camera window opens immediately — you see live ArUco feed
  2. Drone connects, arms, enters offboard in background
  3. Centering loop runs at 50 Hz — commands printed on HUD and console
  4. ESC / q in camera window → stop offboard → disarm → exit

Axis swap (camera facing DOWN — do NOT change):
  yaw_err   = yaw_raw
  pitch_err = roll_raw + 180    → controls forward / back
  roll_err  = pitch_raw         → controls left  / right

PX4 params required:
  COM_RCL_EXCEPT = 4
  COM_OF_LOSS_T  = 1.0

pip install mavsdk opencv-python numpy
"""

import time
import sys
import asyncio
import threading
import cv2
import numpy as np


# ─────────────────────────────────────────────────────────────────────────────
#  TUNING
# ─────────────────────────────────────────────────────────────────────────────

MARKER_LENGTH           = 0.09          # marker physical size in metres
ARUCO_DICT_ID           = cv2.aruco.DICT_6X6_250
TARGET_MARKER_ID        = 42
CAMERA_INDEX            = 1             # change to 0 if camera doesn't open
CAM_WIDTH               = 1920
CAM_HEIGHT              = 1080

YAW_GAIN                = 0.04          # deg-error  → yaw-rate  (deg/s)
PITCH_GAIN              = 0.03          # deg-error  → forward   (m/s)
ROLL_GAIN               = 0.03          # deg-error  → right     (m/s)

MAX_YAW_RATE            = 15.0          # deg/s
MAX_LINEAR_VEL          = 0.5           # m/s

CENTER_THRESH_YAW       = 3.0           # degrees
CENTER_THRESH_PITCH     = 3.0
CENTER_THRESH_ROLL      = 3.0

CENTERED_FRAMES_NEEDED  = 30            # ~0.6 s at 50 Hz
CONTROL_HZ              = 50
CONTROL_DT              = 1.0 / CONTROL_HZ


# ─────────────────────────────────────────────────────────────────────────────
#  SHARED STATE  (main thread writes, drone thread reads)
# ─────────────────────────────────────────────────────────────────────────────

class SharedState:
    def __init__(self):
        self.lock            = threading.Lock()
        self.marker_detected = False
        self.yaw_error       = None     # degrees
        self.pitch_error     = None     # degrees (forward/back)
        self.roll_error      = None     # degrees (left/right)
        self.abort           = False    # set True to stop everything
        self.drone_status    = "WAITING TO CONNECT"

shared = SharedState()


# ─────────────────────────────────────────────────────────────────────────────
#  DRONE LOOP  (runs in a background thread via asyncio.run)
# ─────────────────────────────────────────────────────────────────────────────

async def drone_loop(connection_string: str):
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

    def set_status(msg):
        with shared.lock:
            shared.drone_status = msg
        print(f"[DRONE] {msg}")

    drone = System()

    # ── Connect ───────────────────────────────────────────────────────────────
    set_status(f"Connecting to {connection_string} ...")
    await drone.connect(system_address=connection_string)
    async for state in drone.core.connection_state():
        if state.is_connected:
            set_status("Connected!")
            break

    await asyncio.sleep(1.0)

    # ── Arm ───────────────────────────────────────────────────────────────────
    set_status("Arming ...")
    for attempt in range(1, 6):
        with shared.lock:
            if shared.abort:
                return
        try:
            await drone.action.arm()
            set_status(f"Armed (attempt {attempt})")
            break
        except Exception as e:
            set_status(f"Arm attempt {attempt} failed: {e}")
            if attempt == 5:
                set_status("CANNOT ARM — check QGC pre-arm errors")
                with shared.lock:
                    shared.abort = True
                return
            await asyncio.sleep(2.0)

    await asyncio.sleep(1.0)

    # ── Start Offboard ────────────────────────────────────────────────────────
    set_status("Starting OFFBOARD ...")
    await drone.offboard.set_velocity_body(
        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
    )
    try:
        await drone.offboard.start()
        set_status("OFFBOARD ACTIVE — centering")
    except OffboardError as e:
        set_status(f"Offboard failed: {e}  |  Set COM_RCL_EXCEPT=4")
        await drone.action.disarm()
        with shared.lock:
            shared.abort = True
        return

    # ── Centering Loop ────────────────────────────────────────────────────────
    centered_count = 0
    loop_count     = 0
    t0             = time.time()

    try:
        while True:
            t_loop = time.time()

            with shared.lock:
                do_abort  = shared.abort
                detected  = shared.marker_detected
                yaw_err   = shared.yaw_error
                pitch_err = shared.pitch_error
                roll_err  = shared.roll_error

            if do_abort:
                break

            if not detected or yaw_err is None:
                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                centered_count = 0
                if loop_count % 50 == 0:
                    set_status("No marker — holding")

            else:
                cmd_yaw   = float(np.clip(-yaw_err   * YAW_GAIN,
                                          -MAX_YAW_RATE,   MAX_YAW_RATE))
                cmd_fwd   = float(np.clip(-pitch_err * PITCH_GAIN,
                                          -MAX_LINEAR_VEL, MAX_LINEAR_VEL))
                cmd_right = float(np.clip(-roll_err  * ROLL_GAIN,
                                          -MAX_LINEAR_VEL, MAX_LINEAR_VEL))

                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(
                        forward_m_s    = cmd_fwd,
                        right_m_s      = cmd_right,
                        down_m_s       = 0.0,           # altitude hold
                        yawspeed_deg_s = cmd_yaw
                    )
                )

                all_ok = (abs(yaw_err)   < CENTER_THRESH_YAW   and
                          abs(pitch_err) < CENTER_THRESH_PITCH  and
                          abs(roll_err)  < CENTER_THRESH_ROLL)
                centered_count = centered_count + 1 if all_ok else 0

                if loop_count % 25 == 0:
                    elapsed = time.time() - t0
                    status  = (f"Yaw {yaw_err:+5.1f}->{cmd_yaw:+4.1f}d/s | "
                               f"Fwd {pitch_err:+5.1f}->{cmd_fwd:+5.3f}m/s | "
                               f"Rgt {roll_err:+5.1f}->{cmd_right:+5.3f}m/s | "
                               f"C:{centered_count}/{CENTERED_FRAMES_NEEDED}")
                    set_status(status)

                if centered_count >= CENTERED_FRAMES_NEEDED:
                    set_status("CENTRED — objective complete!")
                    break

            loop_count += 1
            dt = time.time() - t_loop
            if CONTROL_DT - dt > 0:
                await asyncio.sleep(CONTROL_DT - dt)

    except Exception as e:
        set_status(f"Loop error: {e}")

    # ── Clean stop ────────────────────────────────────────────────────────────
    set_status("Stopping offboard ...")
    try:
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.3)
        await drone.offboard.stop()
    except Exception:
        pass
    try:
        await drone.action.disarm()
        set_status("Disarmed. Done.")
    except Exception:
        set_status("Done (disarm skipped).")


def run_drone_thread(connection_string: str):
    """Entry point for the background drone thread."""
    asyncio.run(drone_loop(connection_string))


# ─────────────────────────────────────────────────────────────────────────────
#  MAIN — camera + display runs here (must be main thread on Windows)
# ─────────────────────────────────────────────────────────────────────────────

def run_camera_and_display(connection_string: str):
    """
    Opens webcam, shows live ArUco feed, and writes errors to shared state.
    Blocks until ESC / q is pressed.
    """
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_ID)
    detector   = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    # Try the requested index, fall back to 0
    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        print(f"[CAM] Index {CAMERA_INDEX} failed — trying index 0")
        cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[CAM] ERROR: no camera found — exiting")
        with shared.lock:
            shared.abort = True
        return

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_HEIGHT)

    W = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    H = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[CAM] Opened  {W}x{H}")

    fx = fy = W * 1.2
    camera_matrix = np.array([[fx,  0, W/2],
                               [ 0, fy, H/2],
                               [ 0,  0,   1]], dtype=float)
    dist_coeffs = np.zeros((5, 1))

    half    = MARKER_LENGTH / 2
    obj_pts = np.array([[-half,  half, 0],
                        [ half,  half, 0],
                        [ half, -half, 0],
                        [-half, -half, 0]], dtype=np.float32)

    print("[CAM] Live feed started — press ESC or q to abort\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[CAM] Frame grab failed")
            continue

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)

        detected  = False
        yaw_err   = None
        pitch_err = None
        roll_err  = None
        cmd_yaw = cmd_fwd = cmd_right = 0.0

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i, corner in enumerate(corners):
                if ids[i][0] != TARGET_MARKER_ID:
                    continue
                detected = True

                mx = int(np.mean(corner[0][:, 0]))
                my = int(np.mean(corner[0][:, 1]))
                cv2.circle(frame, (mx, my), 8, (0, 0, 255), -1)

                ok, rvec, tvec = cv2.solvePnP(
                    obj_pts, corner[0], camera_matrix, dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE)

                if ok:
                    cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs,
                                      rvec, tvec, MARKER_LENGTH * 0.5)

                    R, _  = cv2.Rodrigues(rvec)
                    Rc    = R.T

                    yaw_raw   = np.degrees(np.arctan2(Rc[1,0], Rc[0,0]))
                    pitch_raw = np.degrees(np.arctan2(-Rc[2,0],
                                    np.sqrt(Rc[2,1]**2 + Rc[2,2]**2)))
                    roll_raw  = np.degrees(np.arctan2(Rc[2,1], Rc[2,2]))

                    # Axis swap — do NOT change
                    yaw_err   = yaw_raw
                    pitch_err = roll_raw + 180.0
                    roll_err  = pitch_raw

                    cmd_yaw   = float(np.clip(-yaw_err   * YAW_GAIN,
                                              -MAX_YAW_RATE,   MAX_YAW_RATE))
                    cmd_fwd   = float(np.clip(-pitch_err * PITCH_GAIN,
                                              -MAX_LINEAR_VEL, MAX_LINEAR_VEL))
                    cmd_right = float(np.clip(-roll_err  * ROLL_GAIN,
                                              -MAX_LINEAR_VEL, MAX_LINEAR_VEL))

                break

        # ── Update shared state ───────────────────────────────────────────────
        with shared.lock:
            shared.marker_detected = detected
            shared.yaw_error       = yaw_err
            shared.pitch_error     = pitch_err
            shared.roll_error      = roll_err
            drone_status           = shared.drone_status
            do_abort               = shared.abort

        if do_abort:
            break

        # ── Draw HUD ──────────────────────────────────────────────────────────
        # Semi-transparent panel
        ov = frame.copy()
        cv2.rectangle(ov, (5, 5), (620, 420), (20, 20, 20), -1)
        frame = cv2.addWeighted(ov, 0.55, frame, 0.45, 0)

        def put(txt, y, col=(220, 220, 220), scale=0.62):
            cv2.putText(frame, txt, (14, y),
                        cv2.FONT_HERSHEY_SIMPLEX, scale, col, 2)

        # Title
        put("ArUco Centering  |  Bench Test", 32, (0, 220, 255), 0.7)
        cv2.line(frame, (14, 40), (610, 40), (80, 80, 80), 1)

        # Drone status
        put(f"Drone: {drone_status}", 68, (200, 200, 0))
        cv2.line(frame, (14, 78), (610, 78), (60, 60, 60), 1)

        if detected and yaw_err is not None:
            centred = (abs(yaw_err)   < CENTER_THRESH_YAW   and
                       abs(pitch_err) < CENTER_THRESH_PITCH  and
                       abs(roll_err)  < CENTER_THRESH_ROLL)
            sc = (0, 255, 80) if centred else (0, 160, 255)

            put(f"Marker ID  : {TARGET_MARKER_ID}", 108)
            put(f"Yaw  error : {yaw_err:+7.1f} deg  -> cmd {cmd_yaw:+5.1f} deg/s",
                144, (100, 160, 255))
            put(f"Pitch error: {pitch_err:+7.1f} deg  -> cmd {cmd_fwd:+5.3f} m/s  (fwd)",
                180, (100, 255, 160))
            put(f"Roll  error: {roll_err:+7.1f} deg  -> cmd {cmd_right:+5.3f} m/s  (rgt)",
                216, (255, 160, 100))
            cv2.line(frame, (14, 228), (610, 228), (60, 60, 60), 1)
            put("STATUS: CENTRED" if centred else "STATUS: CENTERING...", 260, sc, 0.75)
        else:
            put(f"Searching for ArUco ID {TARGET_MARKER_ID}...", 130, (80, 80, 255), 0.72)

        cv2.line(frame, (14, 278), (610, 278), (60, 60, 60), 1)
        put("ESC / q  =  abort & disarm", 308, (140, 140, 140), 0.58)

        # Camera centre crosshair
        cx, cy = W // 2, H // 2
        cv2.circle(frame, (cx, cy), 8, (0, 220, 0), 1)
        cv2.line(frame, (cx-25, cy), (cx+25, cy), (0, 220, 0), 1)
        cv2.line(frame, (cx, cy-25), (cx, cy+25), (0, 220, 0), 1)

        # ── Show window ───────────────────────────────────────────────────────
        display = cv2.resize(frame, (1280, 720))
        cv2.imshow("ArUco Drone Centering  |  ESC = abort", display)

        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord('q')):
            print("[CAM] Abort key pressed")
            with shared.lock:
                shared.abort = True
            break

    cap.release()
    cv2.destroyAllWindows()
    print("[CAM] Camera closed")


# ─────────────────────────────────────────────────────────────────────────────
#  CONNECTION HELPER
# ─────────────────────────────────────────────────────────────────────────────

def get_connection_string() -> str:
    print("\n" + "=" * 60)
    print("  CONNECTION SETUP")
    print("=" * 60)
    print("  1. USB Serial (COM port)")
    print("  2. UDP  (simulator / GCS)")
    print("  3. TCP  (network)")
    conn = input("\nSelect (1-3) [1]: ").strip() or "1"

    if conn == "1":
        try:
            import serial.tools.list_ports
            ports = list(serial.tools.list_ports.comports())
        except ImportError:
            ports = []

        if ports:
            print("\nAvailable ports:")
            for i, p in enumerate(ports, 1):
                print(f"  {i}. {p.device}  --  {p.description}")
            sel = input(f"Select (1-{len(ports)}) or enter manually: ").strip()
            if sel.isdigit() and 1 <= int(sel) <= len(ports):
                com = ports[int(sel)-1].device
            else:
                com = sel.upper() if sel.upper().startswith("COM") else f"COM{sel}"
        else:
            com = input("Enter COM port (e.g. COM11): ").strip()
            com = com.upper() if com.upper().startswith("COM") else f"COM{com}"

        print(f"  Using: {com}")
        return f"serial:///{com}:57600"

    elif conn == "2":
        p = input("UDP port [14550]: ").strip() or "14550"
        return f"udp://:{p}"
    else:
        ip = input("IP [127.0.0.1]: ").strip() or "127.0.0.1"
        p  = input("Port [5760]:    ").strip() or "5760"
        return f"tcp:{ip}:{p}"


# ─────────────────────────────────────────────────────────────────────────────
#  ENTRY POINT
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    print("\n" + "=" * 60)
    print("  ARUCO DRONE CENTERING  —  BENCH TEST (no props)")
    print("=" * 60)
    print("  Flow: Camera opens  ->  Connect  ->  Arm  ->  Offboard")
    print("        ->  ArUco centering at 50 Hz")
    print("  ESC / q  in camera window  =  abort & disarm")
    print("\n  PX4 params:  COM_RCL_EXCEPT=4   COM_OF_LOSS_T=1.0")
    print("=" * 60)

    ok = input("\nProceed? (y/n) [y]: ").strip().lower() or "y"
    if ok != "y":
        sys.exit(0)

    conn_str = get_connection_string()

    # Start drone loop in background thread
    print("\nStarting drone background thread ...")
    drone_thread = threading.Thread(
        target=run_drone_thread,
        args=(conn_str,),
        daemon=True
    )
    drone_thread.start()

    # Camera + display runs on MAIN thread (required for cv2.imshow on Windows)
    run_camera_and_display(conn_str)

    # Wait for drone thread to finish cleanly
    print("Waiting for drone thread to finish ...")
    drone_thread.join(timeout=5.0)
    print("All done.")