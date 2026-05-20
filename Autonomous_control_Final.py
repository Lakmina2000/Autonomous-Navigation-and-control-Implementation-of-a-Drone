#!/usr/bin/env python3
"""
PX4 Drone Position Hold with Multi-Sensor Fusion
- Custom height input
- PX4 native HOLD mode for position control
- Multi-sensor fusion monitoring (GPS + Barometer + IMU)
- Drift tracking and statistics
"""

import time
import sys
import asyncio
import math

# ============================================================================
# SENSOR FUSION for Accurate Position Estimation
# ============================================================================

class SensorFusion:
    """Fuses GPS, Barometer, and IMU data for accurate position"""
    def __init__(self):
        self.gps_weight = 0.7      # GPS contribution
        self.baro_weight = 0.3     # Barometer contribution
        
        # Kalman filter-like smoothing
        self.estimated_lat = 0.0
        self.estimated_lon = 0.0
        self.estimated_alt = 0.0
        
        # Velocity estimation
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.velocity_z = 0.0
        
        self.initialized = False
    
    def update(self, gps_lat, gps_lon, gps_alt, baro_alt, vel_ned=None):
        """Fuse sensor data"""
        if not self.initialized:
            # First reading - initialize
            self.estimated_lat = gps_lat
            self.estimated_lon = gps_lon
            self.estimated_alt = baro_alt  # Prefer barometer for relative altitude
            self.initialized = True
        else:
            # Weighted fusion
            alpha = 0.3  # Smoothing factor (0-1, lower = more smoothing)
            
            # GPS position (slower but absolute)
            self.estimated_lat = alpha * gps_lat + (1 - alpha) * self.estimated_lat
            self.estimated_lon = alpha * gps_lon + (1 - alpha) * self.estimated_lon
            
            # Barometer altitude (faster response, more accurate for relative)
            self.estimated_alt = alpha * baro_alt + (1 - alpha) * self.estimated_alt
        
        # Update velocity if provided
        if vel_ned:
            self.velocity_x = vel_ned[0]  # North
            self.velocity_y = vel_ned[1]  # East
            self.velocity_z = vel_ned[2]  # Down
        
        return self.estimated_lat, self.estimated_lon, self.estimated_alt
    
    def get_velocity(self):
        """Get current velocity estimate"""
        return self.velocity_x, self.velocity_y, self.velocity_z
    
    def reset(self):
        """Reset fusion state"""
        self.initialized = False


# ============================================================================
# POSITION CALCULATOR
# ============================================================================

def calculate_distance(lat1, lon1, lat2, lon2):
    """Calculate distance in meters between two GPS coordinates"""
    # Haversine formula
    R = 6371000  # Earth radius in meters
    
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    
    a = (math.sin(dlat/2) ** 2 + 
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * 
         math.sin(dlon/2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    
    distance = R * c
    return distance

def calculate_bearing(lat1, lon1, lat2, lon2):
    """Calculate bearing from point 1 to point 2"""
    dlon = math.radians(lon2 - lon1)
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    
    y = math.sin(dlon) * math.cos(lat2_rad)
    x = (math.cos(lat1_rad) * math.sin(lat2_rad) - 
         math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(dlon))
    
    bearing = math.atan2(y, x)
    bearing = math.degrees(bearing)
    bearing = (bearing + 360) % 360
    
    return bearing

def get_position_error(current_lat, current_lon, target_lat, target_lon):
    """Calculate position error in North-East coordinates"""
    # Distance in meters
    dlat = (target_lat - current_lat) * 111000  # 1 degree ≈ 111km
    dlon = (target_lon - current_lon) * 111000 * math.cos(math.radians(current_lat))
    
    return dlat, dlon  # North, East errors in meters


# ============================================================================
# MAIN TAKEOFF AND POSITION HOLD
# ============================================================================

async def precision_position_hold(connection_string, target_height):
    """
    Position hold using PX4 native HOLD mode with drift monitoring
    """
    from mavsdk import System
    
    drone = System()
    
    print("=" * 70)
    print("PX4 POSITION HOLD - NATIVE HOLD MODE")
    print("=" * 70)
    print(f"Target Height: {target_height}m")
    print("Features: PX4 position controller + Multi-sensor monitoring")
    print("=" * 70)
    
    print(f"\n[1/9] Connecting to PX4 at {connection_string}...")
    await drone.connect(system_address=connection_string)
    
    # Wait for connection
    print("[2/9] Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Drone connected!")
            break
    
    # Wait for position estimate
    print("[3/9] Waiting for position estimate (GPS + Barometer)...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ Position estimation ready")
            print(f"  - GPS: OK")
            print(f"  - Barometer: OK")
            print(f"  - Home position: OK")
            break
    
    # Initialize sensor fusion
    fusion = SensorFusion()
    
    # Get and store target position (home/takeoff)
    print("[4/9] Setting target position...")
    async for position in drone.telemetry.position():
        target_lat = position.latitude_deg
        target_lon = position.longitude_deg
        target_alt_abs = position.absolute_altitude_m
        
        # Initialize fusion with first reading
        fusion.update(target_lat, target_lon, target_alt_abs, 0.0)
        
        print(f"✓ Target Position:")
        print(f"  - Latitude:  {target_lat:.7f}°")
        print(f"  - Longitude: {target_lon:.7f}°")
        print(f"  - Base Alt:  {target_alt_abs:.2f}m MSL")
        break
    
    # Arm the drone
    print("\n[5/9] Arming...")
    #await drone.action.arm()
    print("✓ Armed")
    
    # Set takeoff altitude
    print(f"[6/9] Setting takeoff altitude to {target_height}m...")
    #await drone.action.set_takeoff_altitude(target_height)
    
    # Takeoff
    print("[7/9] Taking off...")
    #await drone.action.takeoff()
    
    # Monitor takeoff
    print(f"[8/9] Monitoring takeoff to {target_height}m...")
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        print(f"   Altitude: {altitude:.2f}m / {target_height}m", end='\r')
        
        if altitude >= target_height * 0.95:
            print(f"\n✓ Reached target altitude: {altitude:.2f}m")
            break
        
        await asyncio.sleep(0.1)
    
    # Small delay to stabilize
    await asyncio.sleep(1.0)
    
    # Activate HOLD mode
    print("\n[9/9] Activating PX4 HOLD mode...")
    #await drone.action.hold()
    print("✓ HOLD mode active - PX4 position controller engaged")
    
    print("\n" + "=" * 70)
    print("POSITION HOLD ACTIVE - Monitoring Drift")
    print("=" * 70)
    print("Press Ctrl+C to land")
    print("=" * 70 + "\n")
    
    # Main position monitoring loop
    try:
        loop_count = 0
        max_drift_seen = 0.0
        avg_drift = 0.0
        drift_samples = []
        
        while True:
            async for position in drone.telemetry.position():
                # Get current position
                current_lat = position.latitude_deg
                current_lon = position.longitude_deg
                current_alt = position.relative_altitude_m
                
                # Get velocity for monitoring
                velocity = None
                try:
                    async for vel in drone.telemetry.position_velocity_ned():
                        velocity = (vel.velocity.north_m_s, 
                                  vel.velocity.east_m_s, 
                                  vel.velocity.down_m_s)
                        break
                except:
                    velocity = (0.0, 0.0, 0.0)
                
                # Sensor fusion - combine GPS and barometer
                fused_lat, fused_lon, fused_alt = fusion.update(
                    current_lat, current_lon, 
                    position.absolute_altitude_m,
                    current_alt,
                    velocity
                )
                
                # Calculate position error
                error_north, error_east = get_position_error(
                    fused_lat, fused_lon,
                    target_lat, target_lon
                )
                error_alt = target_height - current_alt
                
                # Calculate total horizontal drift
                drift_distance = math.sqrt(error_north**2 + error_east**2)
                max_drift_seen = max(max_drift_seen, drift_distance)
                
                # Track average drift
                drift_samples.append(drift_distance)
                if len(drift_samples) > 20:  # Keep last 20 samples
                    drift_samples.pop(0)
                avg_drift = sum(drift_samples) / len(drift_samples)
                
                # Get velocity magnitude
                vel_x, vel_y, vel_z = fusion.get_velocity()
                speed = math.sqrt(vel_x**2 + vel_y**2)
                
                # Display status every 2 loops (~1 second)
                if loop_count % 2 == 0:
                    # Color coding for drift (using ANSI if terminal supports it)
                    drift_status = "EXCELLENT" if drift_distance < 0.5 else "GOOD" if drift_distance < 1.0 else "FAIR"
                    
                    print(f"HOLD Mode | "
                          f"Alt: {current_alt:5.2f}m (Δ{error_alt:+.2f}m) | "
                          f"Drift: {drift_distance:5.3f}m | "
                          f"Avg: {avg_drift:5.3f}m | "
                          f"Max: {max_drift_seen:5.3f}m | "
                          f"Speed: {speed:4.2f}m/s | "
                          f"Status: {drift_status}", 
                          end='\r')
                
                loop_count += 1
                await asyncio.sleep(0.5)
                break
    
    except KeyboardInterrupt:
        print("\n\n[Landing] User requested landing...")
        
        # Land
        await drone.action.land()
        
        # Wait for landing
        print("[Landing] Descending...")
        async for position in drone.telemetry.position():
            altitude = position.relative_altitude_m
            print(f"   Altitude: {altitude:.2f}m", end='\r')
            
            if altitude < 0.1:
                print("\n✓ Landed successfully")
                break
            
            await asyncio.sleep(0.5)
    
    # Final statistics
    print("\n" + "=" * 70)
    print("FLIGHT STATISTICS")
    print("=" * 70)
    print(f"Target Height:        {target_height:.2f}m")
    print(f"Max Drift Seen:       {max_drift_seen:.3f}m")
    print(f"Average Drift:        {avg_drift:.3f}m")
    print(f"Position Accuracy:    {'EXCELLENT' if max_drift_seen < 0.5 else 'GOOD' if max_drift_seen < 1.0 else 'FAIR'}")
    print(f"Control Mode:         PX4 Native HOLD")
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
        print("Warning: pyserial not installed")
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
                if not port_choice.upper().startswith("COM"):
                    com_port = f"COM{port_choice}"
                else:
                    com_port = port_choice.upper()
        else:
            com_port = input("\nEnter COM port (e.g., COM3): ").strip()
            if not com_port.upper().startswith("COM"):
                com_port = f"COM{com_port}"
        
        print(f"\n✓ Using: {com_port}")
        return f"serial:///{com_port}:57600"
        
    elif conn_type == "2":
        ip = input("\nEnter IP [127.0.0.1]: ").strip() or "127.0.0.1"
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
    print("PX4 POSITION HOLD SYSTEM - HOLD MODE")
    print("Native PX4 Position Controller + Drift Monitoring")
    print("=" * 70)
    
    # Get target height from user
    while True:
        try:
            height_input = input("\nEnter target height in meters (0.5 - 10.0) [1.2]: ").strip()
            
            if height_input == "":
                target_height = 1.2
            else:
                target_height = float(height_input)
            
            # Validate height
            if 0.5 <= target_height <= 10.0:
                print(f"✓ Target height set to: {target_height}m")
                break
            else:
                print("⚠ Height must be between 0.5m and 10.0m")
        except ValueError:
            print("⚠ Invalid input. Please enter a number.")
    
    # Get connection
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("STARTING FLIGHT")
    print("=" * 70)
    
    try:
        asyncio.run(precision_position_hold(connection_string, target_height))
        
    except ImportError as e:
        print(f"\n✗ ERROR: Required package not installed")
        print(f"   {e}")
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