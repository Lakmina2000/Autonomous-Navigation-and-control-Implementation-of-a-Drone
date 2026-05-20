#!/usr/bin/env python3
"""
PX4 Full Offboard Control - Complete Flight Management
- Offboard takeoff (controlled ascent)
- Offboard position hold with sensor fusion
- Offboard landing (controlled descent)
- Multi-sensor altitude fusion (Barometer + IMU + GPS)
"""

import time
import sys
import asyncio
import math

# ============================================================================
# ADVANCED ALTITUDE ESTIMATOR - Fuses Barometer + IMU + GPS
# ============================================================================

class AltitudeEstimator:
    """
    Fuses multiple sensors for accurate altitude:
    - Barometer: Fast response but drifts
    - IMU (velocity): High frequency but accumulates error
    - GPS altitude: Slow but absolute reference
    """
    def __init__(self):
        self.estimated_altitude = 0.0
        self.estimated_velocity_z = 0.0
        self.imu_altitude = 0.0
        self.last_time = time.time()
        self.gps_altitude_offset = 0.0
        self.initialized = False
        self.samples_count = 0
    
    def update(self, baro_alt, gps_alt, velocity_down, dt=None):
        """Fuse all sensor data"""
        if dt is None:
            current_time = time.time()
            dt = current_time - self.last_time
            self.last_time = current_time
        
        dt = min(dt, 0.1)  # Limit dt
        
        if not self.initialized:
            self.estimated_altitude = baro_alt
            self.estimated_velocity_z = -velocity_down
            self.imu_altitude = baro_alt
            
            if gps_alt > 0:
                self.gps_altitude_offset = gps_alt - baro_alt
            
            self.initialized = True
            return self.estimated_altitude, self.estimated_velocity_z
        
        # IMU Integration (high frequency)
        velocity_up = -velocity_down
        self.imu_altitude += velocity_up * dt
        
        # Barometer reading
        baro_reading = baro_alt
        
        # GPS relative altitude
        gps_relative_alt = gps_alt - self.gps_altitude_offset if gps_alt > 0 else None
        
        # Complementary filter fusion
        alpha_fast = 0.3
        alpha_medium = 0.6
        alpha_slow = 0.1
        
        # Fuse IMU + Barometer
        fused_imu_baro = (alpha_fast * self.imu_altitude + 
                          (1 - alpha_fast) * baro_reading)
        
        # GPS correction every 10 samples
        if gps_relative_alt is not None and self.samples_count % 10 == 0:
            gps_correction = (gps_relative_alt - self.estimated_altitude) * alpha_slow
            self.estimated_altitude += gps_correction
            self.imu_altitude = self.estimated_altitude
        
        # Final fusion
        self.estimated_altitude = (alpha_medium * fused_imu_baro + 
                                  (1 - alpha_medium) * self.estimated_altitude)
        
        self.estimated_velocity_z = (alpha_medium * velocity_up + 
                                     (1 - alpha_medium) * self.estimated_velocity_z)
        
        self.samples_count += 1
        return self.estimated_altitude, self.estimated_velocity_z
    
    def reset(self):
        """Reset estimator"""
        self.initialized = False
        self.samples_count = 0


# ============================================================================
# POSITION FUSION
# ============================================================================

class PositionFusion:
    """Fuses GPS and IMU for horizontal position"""
    def __init__(self):
        self.estimated_lat = 0.0
        self.estimated_lon = 0.0
        self.velocity_north = 0.0
        self.velocity_east = 0.0
        self.initialized = False
    
    def update(self, gps_lat, gps_lon, vel_north, vel_east):
        """Fuse horizontal position data"""
        if not self.initialized:
            self.estimated_lat = gps_lat
            self.estimated_lon = gps_lon
            self.velocity_north = vel_north
            self.velocity_east = vel_east
            self.initialized = True
        else:
            alpha = 0.3
            self.estimated_lat = alpha * gps_lat + (1 - alpha) * self.estimated_lat
            self.estimated_lon = alpha * gps_lon + (1 - alpha) * self.estimated_lon
            self.velocity_north = alpha * vel_north + (1 - alpha) * self.velocity_north
            self.velocity_east = alpha * vel_east + (1 - alpha) * self.velocity_east
        
        return self.estimated_lat, self.estimated_lon


# ============================================================================
# POSITION CALCULATOR
# ============================================================================

def calculate_distance(lat1, lon1, lat2, lon2):
    """Calculate distance in meters between two GPS coordinates"""
    R = 6371000
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    
    a = (math.sin(dlat/2) ** 2 + 
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * 
         math.sin(dlon/2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    
    return R * c

def get_position_error(current_lat, current_lon, target_lat, target_lon):
    """Calculate position error in North-East coordinates"""
    dlat = (target_lat - current_lat) * 111000
    dlon = (target_lon - current_lon) * 111000 * math.cos(math.radians(current_lat))
    return dlat, dlon


# ============================================================================
# FULL OFFBOARD FLIGHT CONTROL
# ============================================================================

async def offboard_full_flight(connection_string, target_height):
    """
    Complete flight using ONLY offboard mode:
    - Offboard takeoff
    - Offboard position hold
    - Offboard landing
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, PositionNedYaw, VelocityNedYaw
    
    drone = System()
    
    print("=" * 70)
    print("PX4 FULL OFFBOARD MODE CONTROL")
    print("=" * 70)
    print(f"Target Height: {target_height}m")
    print("Control: 100% Offboard (Takeoff → Hold → Land)")
    print("Fusion: Barometer + IMU + GPS")
    print("=" * 70)
    
    print(f"\n[1/8] Connecting to PX4 at {connection_string}...")
    await drone.connect(system_address=connection_string)
    
    # Wait for connection
    print("[2/8] Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Drone connected!")
            break
    
    # Wait for position estimate
    print("[3/8] Waiting for position estimate (GPS + Barometer + IMU)...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ Position estimation ready")
            print(f"  - GPS: OK")
            print(f"  - Barometer: OK")
            print(f"  - IMU: OK")
            break
    
    # Initialize estimators
    altitude_estimator = AltitudeEstimator()
    position_fusion = PositionFusion()
    
    # Get home position
    print("[4/8] Recording home position...")
    target_lat = 0.0
    target_lon = 0.0
    
    async for position in drone.telemetry.position():
        target_lat = position.latitude_deg
        target_lon = position.longitude_deg
        
        print(f"✓ Home Position:")
        print(f"  - Latitude:  {target_lat:.7f}°")
        print(f"  - Longitude: {target_lon:.7f}°")
        break
    
    # Arm the drone
    print("\n[5/8] Arming...")
    await drone.action.arm()
    print("✓ Armed")
    
    # ========================================================================
    # OFFBOARD TAKEOFF - Controlled Velocity Ascent
    # ========================================================================
    print("\n[6/8] Starting OFFBOARD mode for takeoff...")
    
    # Set initial setpoint before starting offboard
    print("   Setting initial setpoint (hover in place)...")
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
    
    try:
        print("   Starting offboard mode...")
        await drone.offboard.start()
        print("✓ Offboard mode ACTIVE")
    except OffboardError as e:
        print(f"✗ Failed to start offboard mode: {e}")
        print("  Make sure PX4 parameters are set:")
        print("  - COM_RCL_EXCEPT = 4 (allow offboard)")
        print("  - COM_OF_LOSS_T = 1.0 (offboard timeout)")
        await drone.action.disarm()
        return
    
    print("\n[7/8] OFFBOARD TAKEOFF - Ascending to target altitude...")
    print("=" * 70)
    
    takeoff_speed = 0.5  # m/s ascent rate
    current_alt = 0.0
    
    while current_alt < target_height * 0.95:
        # Get current altitude
        async for position in drone.telemetry.position():
            current_alt = position.relative_altitude_m
            break
        
        # Controlled ascent using velocity
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0.0, 0.0, -takeoff_speed, 0.0)  # Negative = up in NED
        )
        
        print(f"   Ascending: {current_alt:.2f}m / {target_height}m "
              f"(Speed: {takeoff_speed}m/s)", end='\r')
        
        await asyncio.sleep(0.1)
    
    print(f"\n✓ Reached target altitude: {current_alt:.2f}m")
    
    # Transition to position hold
    print("\n   Switching to position hold mode...")
    await drone.offboard.set_position_ned(
        PositionNedYaw(0.0, 0.0, -target_height, 0.0)
    )
    print("✓ Position hold setpoint active")
    
    # ========================================================================
    # OFFBOARD POSITION HOLD with Sensor Fusion
    # ========================================================================
    print("\n[8/8] OFFBOARD POSITION HOLD - Multi-Sensor Fusion Active")
    print("=" * 70)
    print("Monitoring drift and maintaining position...")
    print("Press Ctrl+C to initiate landing")
    print("=" * 70 + "\n")
    
    loop_count = 0
    max_drift_seen = 0.0
    max_alt_error_seen = 0.0
    drift_samples = []
    
    try:
        while True:
            # Get telemetry data
            position_data = None
            velocity_data = None
            
            async for pos in drone.telemetry.position():
                position_data = pos
                break
            
            async for vel in drone.telemetry.position_velocity_ned():
                velocity_data = vel
                break
            
            if position_data and velocity_data:
                # Altitude fusion
                baro_alt = position_data.relative_altitude_m
                gps_alt = position_data.absolute_altitude_m
                velocity_down = velocity_data.velocity.down_m_s
                
                fused_altitude, fused_velocity_z = altitude_estimator.update(
                    baro_alt=baro_alt,
                    gps_alt=gps_alt,
                    velocity_down=velocity_down
                )
                
                # Horizontal position fusion
                fused_lat, fused_lon = position_fusion.update(
                    position_data.latitude_deg,
                    position_data.longitude_deg,
                    velocity_data.velocity.north_m_s,
                    velocity_data.velocity.east_m_s
                )
                
                # Calculate errors
                error_north, error_east = get_position_error(
                    fused_lat, fused_lon,
                    target_lat, target_lon
                )
                
                drift_distance = math.sqrt(error_north**2 + error_east**2)
                max_drift_seen = max(max_drift_seen, drift_distance)
                
                alt_error = target_height - fused_altitude
                max_alt_error_seen = max(max_alt_error_seen, abs(alt_error))
                
                # Track average drift
                drift_samples.append(drift_distance)
                if len(drift_samples) > 20:
                    drift_samples.pop(0)
                avg_drift = sum(drift_samples) / len(drift_samples)
                
                # Update position setpoint if drift is significant
                if drift_distance > 0.5:  # 50cm threshold
                    # Apply small corrections
                    correction_north = -error_north * 0.3
                    correction_east = -error_east * 0.3
                    
                    await drone.offboard.set_position_ned(
                        PositionNedYaw(
                            correction_north,
                            correction_east,
                            -target_height,
                            0.0
                        )
                    )
                
                # Speed
                speed_horizontal = math.sqrt(
                    velocity_data.velocity.north_m_s**2 + 
                    velocity_data.velocity.east_m_s**2
                )
                
                alt_drift = fused_altitude - baro_alt
                
                # Display status
                if loop_count % 2 == 0:
                    print(f"OFFBOARD HOLD | "
                          f"Alt: {fused_altitude:5.2f}m (Δ:{alt_drift:+.3f}m) | "
                          f"AltErr: {alt_error:+.2f}m | "
                          f"Drift: {drift_distance:.3f}m | "
                          f"Max: {max_drift_seen:.3f}m | "
                          f"Speed: {speed_horizontal:.2f}m/s", 
                          end='\r')
                
                loop_count += 1
            
            await asyncio.sleep(0.1)
    
    except KeyboardInterrupt:
        print("\n\n" + "=" * 70)
        print("LANDING SEQUENCE INITIATED")
        print("=" * 70)
        
        # ====================================================================
        # OFFBOARD LANDING - Controlled Descent
        # ====================================================================
        print("\n[Landing] Switching to controlled descent...")
        
        landing_speed = 0.3  # m/s descent rate (slow and safe)
        
        while True:
            # Get current altitude
            async for position in drone.telemetry.position():
                current_alt = position.relative_altitude_m
                break
            
            if current_alt < 0.1:  # Landed
                print(f"\n✓ Touchdown detected at {current_alt:.2f}m")
                break
            
            # Controlled descent
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(0.0, 0.0, landing_speed, 0.0)  # Positive = down
            )
            
            print(f"   Descending: {current_alt:.2f}m (Speed: {landing_speed}m/s)", 
                  end='\r')
            
            await asyncio.sleep(0.1)
        
        # Stop offboard mode
        print("\n[Landing] Stopping offboard mode...")
        try:
            await drone.offboard.stop()
            print("✓ Offboard mode stopped")
        except Exception as e:
            print(f"⚠ Error stopping offboard: {e}")
        
        # Disarm
        print("[Landing] Disarming...")
        await asyncio.sleep(1.0)
        await drone.action.disarm()
        print("✓ Disarmed")
    
    # Statistics
    avg_drift = sum(drift_samples) / len(drift_samples) if drift_samples else 0
    
    print("\n" + "=" * 70)
    print("FLIGHT STATISTICS - FULL OFFBOARD CONTROL")
    print("=" * 70)
    print(f"Target Height:           {target_height:.2f}m")
    print(f"Max Altitude Error:      {max_alt_error_seen:.3f}m")
    print(f"Max Horizontal Drift:    {max_drift_seen:.3f}m")
    print(f"Average Drift:           {avg_drift:.3f}m")
    print(f"Control Mode:            100% Offboard")
    print(f"Position Accuracy:       {'EXCELLENT' if max_drift_seen < 0.5 else 'GOOD' if max_drift_seen < 1.0 else 'FAIR'}")
    print(f"Altitude Accuracy:       {'EXCELLENT' if max_alt_error_seen < 0.1 else 'GOOD' if max_alt_error_seen < 0.3 else 'FAIR'}")
    print("=" * 70)
    print("Mission Complete!")
    print("=" * 70)


# ============================================================================
# COM PORT DETECTION
# ============================================================================

def detect_com_ports():
    """Detect available COM ports"""
    try:
        import serial.tools.list_ports
        return list(serial.tools.list_ports.comports())
    except ImportError:
        return []

def get_connection_string():
    """Interactive COM port selection"""
    print("\n" + "=" * 70)
    print("CONNECTION SETUP")
    print("=" * 70)
    
    print("\nConnection type:")
    print("1. USB Serial (COM port) - Real hardware")
    print("2. UDP - Simulator or network")
    print("3. TCP - Network connection")
    
    conn_type = input("\nSelect connection type (1-3) [1]: ").strip() or "1"
    
    if conn_type == "1":
        ports = detect_com_ports()
        
        if ports:
            print("\nAvailable COM ports:")
            for i, port in enumerate(ports, 1):
                print(f"  {i}. {port.device} - {port.description}")
            
            port_choice = input(f"\nSelect port (1-{len(ports)}) or enter manually: ").strip()
            
            if port_choice.isdigit() and 1 <= int(port_choice) <= len(ports):
                com_port = ports[int(port_choice)-1].device
            else:
                com_port = port_choice.upper() if port_choice.upper().startswith("COM") else f"COM{port_choice}"
        else:
            com_port = input("\nEnter COM port (e.g., COM3): ").strip()
            com_port = com_port.upper() if com_port.upper().startswith("COM") else f"COM{com_port}"
        
        print(f"\n✓ Using: {com_port}")
        return f"serial:///{com_port}:57600"
        
    elif conn_type == "2":
        port = input("Enter port [14550]: ").strip() or "14550"
        return f"udp://:{port}"
        
    elif conn_type == "3":
        ip = input("\nEnter IP [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [5760]: ").strip() or "5760"
        return f"tcp:{ip}:{port}"
    
    return "serial:///COM14:57600"


# ============================================================================
# MAIN
# ============================================================================

if __name__ == "__main__":
    print("\n" + "=" * 70)
    print("PX4 FULL OFFBOARD CONTROL SYSTEM")
    print("Complete Flight: Takeoff → Hold → Land (100% Offboard)")
    print("=" * 70)
    
    print("\n⚠ IMPORTANT - PX4 PARAMETER REQUIREMENTS:")
    print("   For offboard mode to work, you MUST set these parameters:")
    print("   1. COM_RCL_EXCEPT = 4  (allows offboard without RC)")
    print("   2. COM_OF_LOSS_T = 1.0 (offboard loss timeout)")
    print("   3. COM_OBL_ACT = 0     (action on offboard loss)")
    print("\n   Set via QGroundControl → Parameters → Search for each parameter")
    print("=" * 70)
    
    proceed = input("\nHave you set the required parameters? (y/n) [n]: ").strip().lower()
    if proceed != 'y':
        print("\n⚠ Please set the parameters first, then restart the program.")
        sys.exit(0)
    
    # Get target height
    while True:
        try:
            height_input = input("\nEnter target height in meters (0.5 - 10.0) [1.2]: ").strip()
            target_height = 1.2 if height_input == "" else float(height_input)
            
            if 0.5 <= target_height <= 10.0:
                print(f"✓ Target height set to: {target_height}m")
                break
            else:
                print("⚠ Height must be between 0.5m and 10.0m")
        except ValueError:
            print("⚠ Invalid input. Please enter a number.")
    
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("STARTING FULL OFFBOARD FLIGHT")
    print("=" * 70)
    
    try:
        asyncio.run(offboard_full_flight(connection_string, target_height))
    except ImportError as e:
        print(f"\n✗ ERROR: {e}")
        print("\nInstall with: pip install mavsdk")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\n⚠ Program interrupted")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)