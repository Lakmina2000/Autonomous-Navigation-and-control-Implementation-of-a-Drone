#!/usr/bin/env python3
"""
ArUco-Guided Drone Control System
- Detects ArUco marker ID 42 using external camera
- Controls PX4 drone based on marker position/orientation
- Camera feed runs in parallel with drone control
- Real-time feedback loop at 50Hz
"""

import cv2
import numpy as np
import time
import asyncio
import threading
from collections import deque
from dataclasses import dataclass
from typing import Optional


# ============================================================================
# ARUCO DETECTION & POSE ESTIMATION
# ============================================================================

@dataclass
class MarkerPose:
    """Container for marker detection results"""
    detected: bool = False
    x_m: float = 0.0          # Side position (meters)
    y_m: float = 0.0          # Forward position (meters)
    z_m: float = 0.0          # Height position (meters)
    yaw_deg: float = 0.0      # Heading angle
    pitch_deg: float = 0.0    # Pitch angle
    roll_deg: float = 0.0     # Roll angle
    distance_m: float = 0.0   # Total distance
    timestamp: float = 0.0


class ArucoDetector:
    """
    ArUco marker detector with pose estimation
    Runs in separate thread, provides real-time marker pose
    """
    def __init__(self, camera_index=None, marker_id=42, marker_size=0.09):
        self.marker_id = marker_id
        self.marker_size = marker_size
        
        # ArUco setup
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
        self.parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)
        
        # Camera
        self.camera_index = camera_index
        self.cap = None
        self.frame_width = 640
        self.frame_height = 480
        
        # Camera calibration
        fx = fy = self.frame_width * 1.2
        cx = self.frame_width / 2
        cy = self.frame_height / 2
        self.camera_matrix = np.array([[fx,  0, cx],
                                        [ 0, fy, cy],
                                        [ 0,  0,  1]], dtype=float)
        self.dist_coeffs = np.zeros((5, 1))
        
        # Thread control
        self.running = False
        self.thread = None
        self.lock = threading.Lock()
        
        # Current pose (thread-safe)
        self.current_pose = MarkerPose()
        
        # Statistics
        self.frame_count = 0
        self.detection_count = 0
        self.last_frame = None
        
    def find_camera(self):
        """Auto-detect external camera"""
        print("Searching for external camera...")
        
        for idx in [1, 2, 3]:
            print(f"  Trying camera index {idx}...")
            test_cap = cv2.VideoCapture(idx)
            time.sleep(0.3)
            
            ret, frame = test_cap.read()
            if ret and frame is not None:
                print(f"✓ Found camera at index {idx}")
                self.camera_index = idx
                return test_cap
            
            test_cap.release()
        
        print("✗ No external camera found")
        return None
    
    def start(self):
        """Start camera and detection thread"""
        print("\n" + "="*70)
        print("ARUCO DETECTOR INITIALIZATION")
        print("="*70)
        
        # Find camera if not specified
        if self.camera_index is None:
            self.cap = self.find_camera()
        else:
            self.cap = cv2.VideoCapture(self.camera_index)
            time.sleep(0.3)
        
        if self.cap is None or not self.cap.isOpened():
            raise RuntimeError("Failed to open camera")
        
        # Configure camera
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        
        # Warmup
        print("Warming up camera...")
        for _ in range(10):
            self.cap.read()
            time.sleep(0.05)
        
        self.frame_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.frame_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        
        print(f"✓ Camera ready: {self.frame_width}x{self.frame_height}")
        print(f"✓ Tracking marker ID: {self.marker_id}")
        print("="*70)
        
        # Start detection thread
        self.running = True
        self.thread = threading.Thread(target=self._detection_loop, daemon=True)
        self.thread.start()
        
        print("✓ Detection thread started\n")
    
    def stop(self):
        """Stop detection thread and release camera"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=2.0)
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()
    
    def _detection_loop(self):
        """Main detection loop (runs in separate thread)"""
        while self.running:
            ret, frame = self.cap.read()
            
            if not ret or frame is None:
                time.sleep(0.01)
                continue
            
            self.frame_count += 1
            
            # Detect markers
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)
            
            # Draw camera center
            cv2.circle(frame, (self.frame_width//2, self.frame_height//2), 
                      5, (0, 255, 0), -1)
            
            pose = MarkerPose(timestamp=time.time())
            
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                
                # Find target marker
                for i, corner in enumerate(corners):
                    if ids[i][0] != self.marker_id:
                        continue
                    
                    self.detection_count += 1
                    
                    # Draw marker center
                    marker_cx = int(np.mean(corner[0][:, 0]))
                    marker_cy = int(np.mean(corner[0][:, 1]))
                    cv2.circle(frame, (marker_cx, marker_cy), 5, (0, 0, 255), -1)
                    
                    # Solve PnP
                    obj_points = np.array([
                        [-self.marker_size/2,  self.marker_size/2, 0],
                        [ self.marker_size/2,  self.marker_size/2, 0],
                        [ self.marker_size/2, -self.marker_size/2, 0],
                        [-self.marker_size/2, -self.marker_size/2, 0]
                    ], dtype=np.float32)
                    
                    success, rvec, tvec = cv2.solvePnP(
                        obj_points, corner[0], self.camera_matrix, 
                        self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    
                    if success:
                        # Draw axes
                        cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs,
                                         rvec, tvec, self.marker_size * 0.5)
                        
                        # Calculate pose
                        R_m2c, _ = cv2.Rodrigues(rvec)
                        R_c2m = R_m2c.T
                        tvec_c2m = -R_c2m @ tvec
                        
                        x_cam = tvec_c2m[0][0]
                        y_cam = tvec_c2m[1][0]
                        z_cam = tvec_c2m[2][0]
                        
                        yaw = np.arctan2(R_c2m[1, 0], R_c2m[0, 0])
                        pitch = np.arctan2(-R_c2m[2, 0],
                                          np.sqrt(R_c2m[2, 1]**2 + R_c2m[2, 2]**2))
                        roll = np.arctan2(R_c2m[2, 1], R_c2m[2, 2])
                        
                        pose.detected = True
                        pose.x_m = x_cam
                        pose.y_m = y_cam
                        pose.z_m = z_cam
                        pose.yaw_deg = np.degrees(yaw)
                        pose.pitch_deg = np.degrees(roll)
                        pose.roll_deg = np.degrees(pitch)
                        pose.distance_m = np.linalg.norm(tvec_c2m)  
                        
                        # Draw overlay
                        self._draw_overlay(frame, pose)
                        break
            
            if not pose.detected:  
                cv2.putText(frame, f"Searching for Marker {self.marker_id}...",
                           (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            
            # Update pose (thread-safe)
            with self.lock:
                self.current_pose = pose
                self.last_frame = frame.copy()
            
            # Display
            cv2.imshow("ArUco-Guided Drone Control", frame)
            cv2.waitKey(1)
    
    def _draw_overlay(self, frame, pose: MarkerPose):
        """Draw information overlay on frame"""
        overlay = frame.copy()
        cv2.rectangle(overlay, (5, 5), (400, 280), (230, 245, 255), -1)
        cv2.rectangle(overlay, (5, 5), (400, 280), (180, 200, 220), 2)
        frame[:] = cv2.addWeighted(overlay, 0.85, frame, 0.15, 0)
        
        y = 25
        cv2.putText(frame, f"Marker {self.marker_id} DETECTED", (10, y),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 100, 0), 2)
        
        y += 30
        cv2.putText(frame, "Position:", (10, y),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 139), 2)
        y += 25
        cv2.putText(frame, f"  X: {pose.x_m:+.2f}m  ({pose.x_m*100:+.0f}cm)",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        y += 22
        cv2.putText(frame, f"  Y: {pose.y_m:+.2f}m  ({pose.y_m*100:+.0f}cm)",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 0), 1)
        y += 22
        cv2.putText(frame, f"  Z: {pose.z_m:+.2f}m  ({pose.z_m*100:+.0f}cm)",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 0), 1)
        
        y += 30
        cv2.putText(frame, f"Distance: {pose.distance_m:.2f}m",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 139), 2)
        
        y += 30
        cv2.putText(frame, "Orientation:", (10, y),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 139), 2)
        y += 25
        cv2.putText(frame, f"  Yaw:   {pose.yaw_deg:+.1f}deg",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 0), 1)
        y += 22
        cv2.putText(frame, f"  Pitch: {pose.pitch_deg:+.1f}deg",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        y += 22
        cv2.putText(frame, f"  Roll:  {pose.roll_deg:+.1f}deg",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 0), 1)
        
        # Status
        detection_rate = (self.detection_count / max(1, self.frame_count)) * 100
        cv2.putText(frame, f"Frames: {self.frame_count} | Detect: {detection_rate:.0f}%",
                   (10, self.frame_height - 10), cv2.FONT_HERSHEY_SIMPLEX, 
                   0.4, (255, 255, 255), 1)
    
    def get_pose(self) -> MarkerPose:
        """Get current marker pose (thread-safe)"""
        with self.lock:
            return self.current_pose


# ============================================================================
# DRONE CONTROLLER
# ============================================================================

class ArucoDroneController:
    """
    Converts ArUco pose to drone control commands
    """
    def __init__(self):
        # Control gains (tune these for desired behavior)
        self.kp_forward = 3      # Proportional gain for forward/backward
        self.kp_right = 3        # Proportional gain for left/right
        self.kp_yaw = 3          # Proportional gain for yaw
        
        # Deadzone (ignore small errors)
        self.deadzone_m = 0.05     # 5cm deadzone for position
        self.deadzone_deg = 5.0    # 5 degree deadzone for yaw
        
        # Velocity limits (m/s)
        self.max_forward = 2
        self.max_right = 2
        self.max_yaw = 8  # deg/s
        
        # Target setpoint (where we want the marker to be)
        self.target_y = 0.0   # Forward - centered
        self.target_x = 0.0   # Right - centered
        self.target_yaw = 0.0 # Facing marker directly
        
    def compute_control(self, pose: MarkerPose):
        """
        Compute control commands based on marker pose
        Returns: (forward_m_s, right_m_s, down_m_s, yaw_deg_s)
        """
        if not pose.detected:
            # No marker - hover in place
            return (0.0, 0.0, 0.0, 0.0)
        
        # Calculate errors
        error_y = self.target_y - pose.y_m  # Forward error
        error_x = self.target_x - pose.x_m  # Right error
        error_yaw = self.target_yaw - pose.yaw_deg
        
        # Normalize yaw error to [-180, 180]
        #while error_yaw > 180:
            #error_yaw -= 360
        #while error_yaw < -180:
            #error_yaw += 360
        
        # Apply deadzone
        # if abs(error_y) < self.deadzone_m:
            # error_y = 0.0
        # if abs(error_x) < self.deadzone_m:
            # error_x = 0.0
        # if abs(error_yaw) < self.deadzone_deg:
            # error_yaw = 0.0
        
        # Proportional control
        forward_cmd = self.kp_forward * error_y
        right_cmd = self.kp_right * error_x
        yaw_cmd = self.kp_yaw * error_yaw
        
        # Apply limits
        forward_cmd = np.clip(forward_cmd, -self.max_forward, self.max_forward)
        right_cmd = np.clip(right_cmd, -self.max_right, self.max_right)
        yaw_cmd = np.clip(yaw_cmd, -self.max_yaw, self.max_yaw)
        
        # Always maintain altitude (zero vertical velocity)
        down_cmd = 0.0 # slight downward to help stabilize altitude (tune as needed)
    
        
        return (forward_cmd, right_cmd, down_cmd, -yaw_cmd)


# ============================================================================
# MAIN FLIGHT CONTROL
# ============================================================================

async def aruco_guided_flight(connection_string, target_height=1.5):
    """
    Main flight control using ArUco feedback
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed
    
    # Initialize detector
    detector = ArucoDetector(camera_index=None, marker_id=42)
    controller = ArucoDroneController()
    
    try:
        # Start camera/detection
        detector.start()
        
        # Wait for initial detection
        print("\n" + "="*70)
        print("WAITING FOR MARKER DETECTION")
        print("="*70)
        print(f"Please show ArUco marker ID {detector.marker_id} to camera...")
        
        detection_timeout = 60  # seconds
        start_time = time.time()
        
        while time.time() - start_time < detection_timeout:
            pose = detector.get_pose()
            if pose.detected:
                print(f"\n✓ Marker detected at distance: {pose.distance_m:.2f}m")
                break
            time.sleep(0.1)
        else:
            print("\n✗ Timeout waiting for marker detection")
            return
        
        # Initialize drone
        drone = System()
        print("\n" + "="*70)
        print("DRONE INITIALIZATION")
        print("="*70)
        
        print(f"Connecting to {connection_string}...")
        await drone.connect(system_address=connection_string)
        
        print("Waiting for drone connection...")
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("✓ Drone connected")
                break
        
        print("Waiting for position estimate...")
        #async for health in drone.telemetry.health():
            #if health.is_global_position_ok and health.is_home_position_ok:
                #break
        
        # Arm
        print("\nArming drone...")
        await drone.action.arm()
        print("✓ Armed")
        await asyncio.sleep(1.0)  # Give FC time to process arm

        # Restore health check - DO NOT skip this
        print("Waiting for position estimate...")
        async for health in drone.telemetry.health():
            print(f"  Global pos: {health.is_global_position_ok} | "
                f"Home: {health.is_home_position_ok} | "
                f"Local pos: {health.is_local_position_ok}")
            if health.is_global_position_ok and health.is_home_position_ok:
                print("✓ Health OK")
                break
            await asyncio.sleep(0.5)

#############################################################

       # Set altitude BEFORE takeoff
        await drone.action.set_takeoff_altitude(target_height)
        await asyncio.sleep(0.5)

        # Takeoff
        print(f"\nTaking off to {target_height}m...")
        await drone.action.takeoff()
        
        # Monitor takeoff
        async for position in drone.telemetry.position():
            alt = position.relative_altitude_m
            print(f"  Altitude: {alt:.2f}m / {target_height}m", end='\r')
            if alt >= target_height * 0.8:  # Allow some tolerance
                print(f"\n✓ Reached altitude: {alt:.2f}m")
                break
            await asyncio.sleep(0.1)

        
        # Hold position
        print("\nHolding position for 2 seconds...")
        await asyncio.sleep(2.0)

###############################################################################

        """print(f"\nTaking off to {target_height} m...")
        await drone.action.takeoff()

        # ---- IMU integrated altitude ----
        VEL_TOL = 0.15          # hover vertical speed tolerance
        ALT_TOL = 0.25          # altitude tolerance
        STABLE_TIME = 1.0
        TIMEOUT = 20.0

        imu_alt = 0.0
        stable_start = None
        start_time = asyncio.get_event_loop().time()
        prev_time = None
        
        async for velocity in drone.telemetry.velocity_ned():

            now = asyncio.get_event_loop().time()

            # convert NED → upward positive
            vz_up = -velocity.down_m_s

            # ---- integrate velocity → altitude ----
            if prev_time is not None:
                dt = now - prev_time
                imu_alt += vz_up * dt

            prev_time = now

            print(f"IMU Alt: {imu_alt:.2f} m | Vz: {vz_up:.2f} m/s", end='\r')

            altitude_ok = abs(imu_alt - target_height) <= ALT_TOL

            if altitude_ok:
                if stable_start is None:
                    stable_start = now
                elif (now - stable_start) >= STABLE_TIME:
                    print(f"\n✓ IMU takeoff complete at {imu_alt:.2f} m")
                    break
            else:
                stable_start = None

            if (now - start_time) > TIMEOUT:
                print("\n IMU takeoff monitoring timeout!")
                break

            await asyncio.sleep(0.05)

        print("\nHolding position for 2 seconds...")
        await asyncio.sleep(2.0) """

############################################################################

        # Start offboard mode
        print("\n" + "="*70)
        print("STARTING ARUCO-GUIDED CONTROL")
        print("="*70)
        
        # Set initial setpoint
        await drone.offboard.set_velocity_body(
            VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
        )
        
        try:
            await drone.offboard.start()
            print("✓ Offboard mode ACTIVE")
        except OffboardError as e:
            print(f"✗ Failed to start offboard: {e}")
            await drone.action.return_to_launch() 
            return
        
        print("\nArUco guidance active - drone will track marker")
        print("Press Ctrl+C to stop and land\n")
        
        # Main control loop - 50Hz
        loop_start = time.time()
        last_status_time = time.time()
        
        try:
            while True:

                # Get current marker pose
                pose = detector.get_pose()

                # Compute control commands
                fwd, right, down, yaw = controller.compute_control(pose)

                # ---- send command using CURRENT vertical velocity ----
                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(
                        forward_m_s=float(fwd),
                        right_m_s=float(right),
                        down_m_s= float(down), # current_down_vel,  # maintain real vertical motion
                        yawspeed_deg_s=float(yaw)
                    )
                )

                # Print status every second
                current_time = time.time()
                if current_time - last_status_time >= 1.0:
                    if pose.detected:
                        print(
                            f"[{current_time - loop_start:.1f}s] "
                            f"Pos: X:{pose.x_m:+.2f} Y:{pose.y_m:+.2f} Z:{pose.z_m:+.2f} | "
                            f"Cmd: Fwd:{fwd:+.2f} Right:{right:+.2f} Yaw:{yaw:+.1f}"
                        )
                    else:
                        print(f"[{current_time - loop_start:.1f}s] No marker - hovering")

                    last_status_time = current_time

                await asyncio.sleep(0.05) # 50Hz control loop
        
        except KeyboardInterrupt:
            print("\n\n Control interrupted by user")
        
        # Stop and land
        print("\n" + "="*70)
        print("LANDING SEQUENCE")
        print("="*70)
        
        # Return to hover
        print("Returning to hover...")
        for _ in range(25):
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
            )
            await asyncio.sleep(0.05)
        
        # Stop offboard
        print("Stopping offboard mode...")
        await drone.offboard.stop()
        
        # Land
        print("Landing...")
        await drone.action.return_to_launch()
        
        # Monitor landing
        async for position in drone.telemetry.position():
            alt = position.relative_altitude_m
            print(f"  Altitude: {alt:.2f}m", end='\r')
            if alt < 0.1:
                print("\n✓ Landed")
                break
            await asyncio.sleep(0.5)
        
        print("\n" + "="*70)
        print("MISSION COMPLETE")
        print("="*70)
    
    finally:
        # Always stop detector
        detector.stop()


# ============================================================================
# CONNECTION SETUP
# ============================================================================

def get_connection_string():
    print("\n" + "="*70)
    print("CONNECTION SETUP")
    print("="*70)
    print("\n1. USB Serial (COM port)")
    print("2. UDP - Simulator")
    
    choice = input("\nSelect (1-2) [1]: ").strip() or "1"
    
    if choice == "1":
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        
        if ports:
            print("\nAvailable COM ports:")
            for i, port in enumerate(ports, 1):
                print(f"  {i}. {port.device} - {port.description}")
            
            port_choice = input(f"\nSelect (1-{len(ports)}): ").strip()
            if port_choice.isdigit() and 1 <= int(port_choice) <= len(ports):
                com_port = ports[int(port_choice)-1].device
            else:
                com_port = input("Enter COM port: ").strip()
        else:
            com_port = input("Enter COM port (e.g. COM3): ").strip()
        
        return f"serial:///{com_port}:57600"
    else:
        port = input("UDP port [14550]: ").strip() or "14550"
        return f"udp://:{port}"


# ============================================================================
# MAIN
# ============================================================================

if __name__ == "__main__":
    print("\n" + "="*70)
    print("ARUCO-GUIDED DRONE CONTROL SYSTEM")
    print("="*70)
    print("\n CAMERA: External Kisonli PC-2 (auto-detected)")
    print(" TARGET: ArUco marker ID 42 (9cm)")
    print(" CONTROL: Real-time visual servoing at 50Hz")
    print("\n REQUIREMENTS:")
    print("   - pip install mavsdk opencv-python numpy")
    print("   - PX4 parameters: COM_RCL_EXCEPT=4, COM_OF_LOSS_T=1.0")
    print("\n SEQUENCE:")
    print("   1. Detect marker with camera")
    print("   2. Arm and takeoff")
    print("   3. Hold 2 seconds")
    print("   4. Start offboard ArUco tracking")
    print("   5. Ctrl+C to land")
    print("="*70)
    
    proceed = input("\nReady? (y/n) [y]: ").strip().lower() or 'y'
    if proceed != 'y':
        print("Cancelled")
        exit()
    
    # Get parameters
    while True:
        try:
            height = input("\nTakeoff height (0.2-5.0m) [1.5]: ").strip()
            target_height = 1.5 if not height else float(height)
            if 0.2 <= target_height <= 5.0:
                break
            print(" Must be 0.2-5.0m")
        except ValueError:
            print(" Invalid number")
    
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