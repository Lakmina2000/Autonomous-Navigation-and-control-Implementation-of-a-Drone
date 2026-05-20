import cv2
import numpy as np
import time

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

marker_length = 0.09
TARGET_ID = 42

print("\n" + "="*50)
print("Starting ArUco Detection...")
print(f"Camera: Kisonli PC-2 HD Webcam (External)")
print(f"Tracking Marker ID: {TARGET_ID}")
print("="*50 + "\n")

# For external Kisonli PC-2 - try camera index 1, 2, 3
print("Searching for external camera...")

cap = None
camera_index = None

# Try camera indices 1, 2, 3 (external cameras)
for idx in [1, 2, 3]:
    print(f"Trying camera index {idx}...")
    test_cap = cv2.VideoCapture(idx)
    time.sleep(0.5)
    
    ret, test_frame = test_cap.read()
    if ret and test_frame is not None:
        print(f"✓ Found working camera at index {idx}!")
        cap = test_cap
        camera_index = idx
        break
    else:
        test_cap.release()
        print(f"  Camera {idx} not available")

if cap is None or camera_index is None:
    print("\n" + "="*50)
    print("ERROR: Could not find external camera!")
    print("="*50)
    print("\nTroubleshooting:")
    print("1. Make sure Kisonli PC-2 is plugged into USB")
    print("2. Close other apps using the camera")
    print("3. Try different USB port")
    print("4. Check Device Manager for camera")
    print("5. Test in Windows Camera app first")
    exit()

print(f"\n✓ Using camera index {camera_index}")

# Configure camera settings
print("Configuring camera...")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

# Grab warmup frames to stabilize camera
print("Stabilizing camera...")
for i in range(15):
    ret, frame = cap.read()
    if not ret:
        print(f"  Warning: Warmup frame {i+1} failed")
    time.sleep(0.05)

# Get actual settings
frame_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) * 2  # Scale up for better detection
frame_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) * 2  # Scale up for better detection
fps = int(cap.get(cv2.CAP_PROP_FPS))

print(f"✓ Resolution: {frame_width}x{frame_height}")
print(f"✓ FPS: {fps}")

# Camera calibration matrix
fx = fy = frame_width * 1.2
cx = frame_width / 2
cy = frame_height / 2

camera_matrix = np.array([[fx,  0, cx],
                           [ 0, fy, cy],
                           [ 0,  0,  1]], dtype=float)
dist_coeffs = np.zeros((5, 1))

print("\n" + "="*50)
print("Controls:")
print("  ESC - Quit")
print("  'c' - Capture calibration point")
print("  's' - Show camera settings")
print("  'r' - Reset/restart camera")
print("="*50 + "\n")

print("Starting detection loop...\n")

frame_count = 0
error_count = 0
last_print_time = time.time()
consecutive_errors = 0

while True:
    ret, frame = cap.read()
    
    if not ret or frame is None:
        consecutive_errors += 1
        error_count += 1
        
        if consecutive_errors <= 3:
            print(f" Frame grab failed (attempt {consecutive_errors})")
            time.sleep(0.1)
            continue
        
        if consecutive_errors > 20:
            print("\n Too many consecutive errors. Restarting camera...")
            cap.release()
            time.sleep(1)
            cap = cv2.VideoCapture(camera_index)
            time.sleep(0.5)
            
            # Warmup again
            for _ in range(10):
                cap.read()
                time.sleep(0.05)
            
            consecutive_errors = 0
            continue
        
        time.sleep(0.1)
        continue
    
    # Reset error counter on successful read
    consecutive_errors = 0
    frame_count += 1

    # Convert to grayscale
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    # Detect markers
    corners, ids, rejected = detector.detectMarkers(gray)

    # Draw camera center (green dot)
    screen_cx = int(frame_width / 2)
    screen_cy = int(frame_height / 2)
    cv2.circle(frame, (screen_cx, screen_cy), 5, (0, 255, 0), -1)

    target_found = False

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        for i, corner in enumerate(corners):
            marker_id = ids[i][0]
            
            # Only process target marker
            if marker_id != TARGET_ID:
                continue

            target_found = True

            # Draw marker center (red dot)
            marker_cx = int(np.mean(corner[0][:, 0]))
            marker_cy = int(np.mean(corner[0][:, 1]))
            cv2.circle(frame, (marker_cx, marker_cy), 5, (0, 0, 255), -1)

            # 3D points of marker corners
            obj_points = np.array([
                [-marker_length/2,  marker_length/2, 0],
                [ marker_length/2,  marker_length/2, 0],
                [ marker_length/2, -marker_length/2, 0],
                [-marker_length/2, -marker_length/2, 0]
            ], dtype=np.float32)

            # Solve PnP
            success, rvec, tvec = cv2.solvePnP(
                obj_points, corner[0], camera_matrix, dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)

            if success:
                # Draw coordinate axes
                cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs,
                                  rvec, tvec, marker_length * 0.5)

                # Get rotation matrix
                R_m2c, _ = cv2.Rodrigues(rvec)
                
                # Invert transformation (camera relative to marker)
                R_c2m = R_m2c.T
                tvec_c2m = -R_c2m @ tvec

                # Extract position
                x_cam = tvec_c2m[0][0]
                y_cam = tvec_c2m[1][0]
                z_cam = tvec_c2m[2][0]

                # Calculate distances
                horizontal_distance = np.sqrt(y_cam**2 + z_cam**2)
                total_distance = np.linalg.norm(tvec_c2m)

                # Calculate orientation angles
                yaw = np.arctan2(R_c2m[1, 0], R_c2m[0, 0])
                pitch = np.arctan2(-R_c2m[2, 0],
                                    np.sqrt(R_c2m[2, 1]**2 + R_c2m[2, 2]**2))
                roll = np.arctan2(R_c2m[2, 1], R_c2m[2, 2])

                yaw_deg = np.degrees(yaw)
                pitch_deg = np.degrees(pitch)
                roll_deg = np.degrees(roll)
                heading_angle = np.degrees(np.arctan2(y_cam, z_cam))

                # Draw info overlay
                overlay = frame.copy()
                cv2.rectangle(overlay, (5, 5), (460, 450), (230, 245, 255), -1)
                cv2.rectangle(overlay, (5, 5), (460, 450), (180, 200, 220), 2)
                frame = cv2.addWeighted(overlay, 0.85, frame, 0.15, 0)

                y_offset = 25
                cv2.putText(frame, f"Marker ID: {marker_id}", (10, y_offset),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 97, 100), 2)
                
                y_offset += 30
                cv2.putText(frame, "Camera Position:", (10, y_offset),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 139), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  X (Side):    {x_cam:+.3f}m ({x_cam*100:+6.1f}cm)",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  Y (Forward): {y_cam:+.3f}m ({y_cam*100:+6.1f}cm)",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 100, 0), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  Z (Height):  {z_cam:+.3f}m ({z_cam*100:+6.1f}cm)",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 0), 2)
                
                y_offset += 35
                cv2.putText(frame, f"Horiz Dist: {horizontal_distance:.3f}m ({horizontal_distance*100:.1f}cm)",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 139), 2)
                
                y_offset += 28
                cv2.putText(frame, f"Total Dist: {total_distance:.3f}m ({total_distance*100:.1f}cm)",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 139), 2)
                
                y_offset += 28
                cv2.putText(frame, f"Heading: {heading_angle:+.1f} deg",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 139), 2)
                
                y_offset += 35
                cv2.putText(frame, "Camera Orientation:", (10, y_offset),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 139), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  Yaw (Z-Blue):   {yaw_deg:+7.1f} deg",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 0), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  Pitch (X-Red):  {(roll_deg):+7.1f} deg",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
                
                y_offset += 28
                cv2.putText(frame, f"  Roll (Y-Green): {pitch_deg:+7.1f} deg",
                            (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 100, 0), 2)
                
                y_offset += 35
                cv2.putText(frame, "Red=Marker | Green=Camera", (10, y_offset),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 139), 1)

                # Console output every 2 seconds
                current_time = time.time()
                if current_time - last_print_time >= 2.0:
                    print(f"\n{'='*70}")
                    print(f"Marker {marker_id} | Frame {frame_count}")
                    print(f"{'='*70}")
                    print(f"POSITION: X:{x_cam:+.3f}m  Y:{y_cam:+.3f}m  Z:{z_cam:+.3f}m")
                    print(f"          ({x_cam*100:+6.1f}cm, {y_cam*100:+6.1f}cm, {z_cam*100:+6.1f}cm)")
                    print(f"DISTANCE: Horiz={horizontal_distance:.3f}m  Total={total_distance:.3f}m")
                    print(f"HEADING:  {heading_angle:+7.1f}°")
                    print(f"ANGLES:   Yaw={yaw_deg:+7.1f}°  Pitch={roll_deg:+7.1f}°  Roll={pitch_deg:+7.1f}°")
                    print(f"{'='*70}")
                    last_print_time = current_time

    if not target_found:
        cv2.putText(frame, f"Searching for Marker ID {TARGET_ID}...",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(frame, "Show marker to camera", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)

    # Status bar at bottom
    status_text = f"Camera {camera_index} | Frame: {frame_count} | Errors: {error_count}"
    cv2.putText(frame, status_text, (10, frame_height - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Show frame
    cv2.imshow("ArUco Detection - Kisonli PC-2 External", frame)

    # Handle keypresses
    key = cv2.waitKey(1) & 0xFF
    
    if key == 27:  # ESC
        print("\n✓ Exiting...")
        break
    
    elif key == ord('c'):
        if target_found:
            print("\n" + "📍 "*25)
            print("CALIBRATION POINT CAPTURED!")
            print(f"Position: X={x_cam:+.3f}m Y={y_cam:+.3f}m Z={z_cam:+.3f}m")
            print(f"Angles: Yaw={yaw_deg:+.1f}° Pitch={roll_deg:+.1f}° Roll={pitch_deg:+.1f}°")
            print("📍 "*25 + "\n")
        else:
            print("⚠ No marker detected - cannot capture")
    
    elif key == ord('s'):
        print("\n" + "="*50)
        print("CAMERA SETTINGS:")
        print(f"  Camera index: {camera_index}")
        print(f"  Resolution: {frame_width}x{frame_height}")
        print(f"  FPS: {fps}")
        print(f"  Total frames: {frame_count}")
        print(f"  Total errors: {error_count}")
        print("="*50 + "\n")
    
    elif key == ord('r'):
        print("\n🔄 Restarting camera...")
        cap.release()
        time.sleep(1)
        cap = cv2.VideoCapture(camera_index)
        time.sleep(0.5)
        for _ in range(10):
            cap.read()
            time.sleep(0.05)
        print("✓ Camera restarted\n")

# Cleanup
cap.release()
cv2.destroyAllWindows()
print(f"\n✓ Camera {camera_index} released")
print("✓ Program ended\n")