#!/usr/bin/env python3
"""
PX4 Drone Takeoff Script for WINDOWS - Lift 2 meters and hover at takeoff position
Optimized for PX4 firmware with automatic COM port detection
"""

import time
import sys

# ============================================================================
# METHOD 1: Using MAVSDK (RECOMMENDED for PX4)
# ============================================================================

async def takeoff_hover_mavsdk(connection_string):
    """
    PX4 Takeoff using MAVSDK - Modern and Clean
    
    Install: pip install mavsdk
    """
    from mavsdk import System
    from mavsdk.offboard import PositionNedYaw, OffboardError
    import asyncio
    
    # Create drone system
    drone = System()
    
    print("=" * 70)
    print("PX4 TAKEOFF SCRIPT - MAVSDK Method")
    print("=" * 70)
    print(f"\n[1/8] Connecting to PX4 at {connection_string}...")
    
    await drone.connect(system_address=connection_string)
    
    # Wait for drone connection
    print("[2/8] Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Drone connected!")
            break
    
    # Wait for position estimate
    print("[3/8] Waiting for position estimate...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ Global position OK")
            break
    
    # Get home position (takeoff position)
    print("[4/8] Getting takeoff position...")
    async for position in drone.telemetry.position():
        takeoff_lat = position.latitude_deg
        takeoff_lon = position.longitude_deg
        takeoff_alt = position.absolute_altitude_m
        print(f"✓ Takeoff position: Lat={takeoff_lat:.7f}, Lon={takeoff_lon:.7f}, Alt={takeoff_alt:.2f}m")
        break
    
    # Arm the drone
    print("[5/8] Arming...")
    await drone.action.arm()
    print("✓ Armed")
    
    # Set takeoff altitude to 2 meters
    print("[6/8] Setting takeoff altitude to 1.2 meters...")
    await drone.action.set_takeoff_altitude(1.2)  # Set to 1.2m for initial takeoff (PX4 minimum)

    # Takeoff
    print("[7/8] Taking off...")
    await drone.action.takeoff()
    
    # Monitor altitude until reached
    print("[8/8] Monitoring altitude...")
    target_altitude = 1.2
    
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        print(f"   Altitude: {altitude:.2f}m / {target_altitude}m", end='\r')
        
        # Check if reached target (within 5cm)
        if altitude >= target_altitude - 0.05:
            print(f"\n✓ Reached target altitude: {altitude:.2f}m")
            break
    
    print("\n" + "=" * 70)
    print("HOVERING AT 2 METERS")
    print("=" * 70)
    print("The drone is now steady at the takeoff position + 2m altitude")
    print("Press Ctrl+C to land and return home")
    print("=" * 70 + "\n")
    
    try:
        # Hover loop - monitor position and status
        while True:
            async for position in drone.telemetry.position():
                altitude = position.relative_altitude_m
                lat = position.latitude_deg
                lon = position.longitude_deg
                
                # Calculate drift from takeoff position
                lat_drift = (lat - takeoff_lat) * 111000  # Approx meters
                lon_drift = (lon - takeoff_lon) * 111000 * abs(takeoff_lat / 90)
                
                print(f"Hovering | Alt: {altitude:.2f}m | "
                      f"Drift: X={lon_drift:.2f}m Y={lat_drift:.2f}m", 
                      end='\r')
                
                await asyncio.sleep(0.5)
                break
                
    except KeyboardInterrupt:
        print("\n\n[Landing] User requested landing...")
        await drone.action.land()
        
        # Wait for landing
        print("[Landing] Descending...")
        async for position in drone.telemetry.position():
            altitude = position.relative_altitude_m
            print(f"   Altitude: {altitude:.2f}m", end='\r')
            
            
            if altitude < 0.1:
                print("\n✓ Landed")
                break
            
            await asyncio.sleep(0.5)
    
    print("\n" + "=" * 70)
    print("Mission Complete!")
    print("=" * 70)


# ============================================================================
# METHOD 2: Using DroneKit (ALTERNATIVE for PX4)
# ============================================================================

def takeoff_hover_dronekit(connection_string):
    """
    PX4 Takeoff using DroneKit
    
    Install: pip install dronekit
    """
    from dronekit import connect, VehicleMode, LocationGlobalRelative
    import math
    
    print("=" * 70)
    print("PX4 TAKEOFF SCRIPT - DroneKit Method")
    print("=" * 70)
    print(f"\n[1/7] Connecting to vehicle on {connection_string}...")
    
    # Connect with baud rate for serial connections
    if "COM" in connection_string.upper() or "TTY" in connection_string.upper():
        vehicle = connect(connection_string, wait_ready=True, baud=921600, timeout=60)
    else:
        vehicle = connect(connection_string, wait_ready=True, timeout=60)
    
    print("✓ Vehicle connected!")
    print(f"   Autopilot: {vehicle.version}")
    print(f"   GPS: {vehicle.gps_0.fix_type}")
    print(f"   Battery: {vehicle.battery.voltage}V, {vehicle.battery.level}%")
    
    # Get home position (takeoff location)
    print("\n[2/7] Getting home position...")
    while not vehicle.home_location:
        cmds = vehicle.commands
        cmds.download()
        cmds.wait_ready()
        if not vehicle.home_location:
            print("   Waiting for home location...")
            time.sleep(1)
    
    home = vehicle.home_location
    print(f"✓ Home position: Lat={home.lat:.7f}, Lon={home.lon:.7f}, Alt={home.alt:.2f}m")
    
    # Pre-arm checks
    print("\n[3/7] Pre-arm checks...")
    while not vehicle.is_armable:
        print("   Waiting for vehicle to initialize...")
        time.sleep(1)
    print("✓ Vehicle is ready to arm")
    
    # Set GUIDED mode (required for takeoff in PX4)
    print("\n[4/7] Setting GUIDED mode...")
    vehicle.mode = VehicleMode("GUIDED")
    while vehicle.mode.name != "GUIDED":
        print("   Waiting for GUIDED mode...")
        time.sleep(1)
    print("✓ GUIDED mode active")
    
    # Arm the vehicle
    print("\n[5/7] Arming...")
    vehicle.armed = True
    while not vehicle.armed:
        print("   Waiting for arming...")
        time.sleep(1)
    print("✓ Armed")
    
    # Takeoff to 2 meters
    target_altitude = 2.0
    print(f"\n[6/7] Taking off to {target_altitude} meters...")
    vehicle.simple_takeoff(target_altitude)
    
    # Monitor altitude
    while True:
        altitude = vehicle.location.global_relative_frame.alt
        print(f"   Altitude: {altitude:.2f}m / {target_altitude}m", end='\r')
        
        # Reached target altitude (95% threshold)
        if altitude >= target_altitude * 0.95:
            print(f"\n✓ Reached target altitude: {altitude:.2f}m")
            break
        
        time.sleep(0.5)
    
    print("\n[7/7] Hovering at takeoff position + 2m")
    print("\n" + "=" * 70)
    print("HOVERING AT 2 METERS")
    print("=" * 70)
    print("The drone is steady. Press Ctrl+C to land")
    print("=" * 70 + "\n")
    
    try:
        # Hover loop
        while True:
            altitude = vehicle.location.global_relative_frame.alt
            lat = vehicle.location.global_relative_frame.lat
            lon = vehicle.location.global_relative_frame.lon
            
            # Calculate distance from home
            dlat = lat - home.lat
            dlon = lon - home.lon
            distance = math.sqrt(dlat**2 + dlon**2) * 111000  # Approx meters
            
            # Get velocity
            vx = vehicle.velocity[0] if vehicle.velocity else 0
            vy = vehicle.velocity[1] if vehicle.velocity else 0
            vz = vehicle.velocity[2] if vehicle.velocity else 0
            speed = math.sqrt(vx**2 + vy**2 + vz**2)
            
            print(f"Hovering | Alt: {altitude:.2f}m | "
                  f"Drift: {distance:.2f}m | Speed: {speed:.2f}m/s | "
                  f"Battery: {vehicle.battery.level}%", 
                  end='\r')
            
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\n\n[Landing] User requested landing...")
        vehicle.mode = VehicleMode("LAND")
        
        # Monitor landing
        while vehicle.armed:
            altitude = vehicle.location.global_relative_frame.alt
            print(f"   Landing... Altitude: {altitude:.2f}m", end='\r')
            time.sleep(1)
        
        print("\n✓ Landed and disarmed")
    
    finally:
        vehicle.close()
        print("\n" + "=" * 70)
        print("Mission Complete!")
        print("=" * 70)


# ============================================================================
# METHOD 3: Using PyMAVLink (LOW-LEVEL for PX4)
# ============================================================================

def takeoff_hover_pymavlink(connection_string):
    """
    PX4 Takeoff using PyMAVLink - Low level control
    
    Install: pip install pymavlink
    """
    from pymavlink import mavutil
    
    print("=" * 70)
    print("PX4 TAKEOFF SCRIPT - PyMAVLink Method")
    print("=" * 70)
    print(f"\n[1/8] Connecting to {connection_string}...")
    
    # Connect with baud rate for serial
    if "COM" in connection_string.upper() or "TTY" in connection_string.upper():
        drone = mavutil.mavlink_connection(connection_string, baud=921600)
    else:
        drone = mavutil.mavlink_connection(connection_string)
    
    # Wait for heartbeat
    print("[2/8] Waiting for heartbeat...")
    drone.wait_heartbeat()
    print(f"✓ Heartbeat received from system {drone.target_system} component {drone.target_component}")
    
    # Get home position
    print("[3/8] Requesting home position...")
    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    
    # Wait for home position message
    msg = drone.recv_match(type='HOME_POSITION', blocking=True, timeout=5)
    if msg:
        print(f"✓ Home: Lat={msg.latitude/1e7:.7f}, Lon={msg.longitude/1e7:.7f}, Alt={msg.altitude/1000:.2f}m")
    
    # Arm
    print("\n[4/8] Arming...")
    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    
    # Wait for arm confirmation
    drone.motors_armed_wait()
    print("✓ Armed")
    
    # Set mode to GUIDED (PX4 uses custom mode 4 for GUIDED)
    print("\n[5/8] Setting GUIDED mode...")
    
    # PX4 mode - Use AUTO.LOITER which is suitable for position hold
    drone.set_mode_px4('AUTO.LOITER', 0, 0)
    time.sleep(1)
    print("✓ Mode set")
    
    # Takeoff
    target_altitude = 2.0
    print(f"\n[6/8] Taking off to {target_altitude} meters...")
    
    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,  # confirmation
        0,  # param1: pitch
        0, 0,  # param2, param3: empty
        0,  # param4: yaw
        0, 0,  # param5, param6: lat, lon (0 = current position)
        target_altitude  # param7: altitude
    )
    
    print("[7/8] Monitoring takeoff...")
    target_reached = False
    
    while not target_reached:
        msg = drone.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1)
        if msg:
            current_alt = -msg.z  # NED frame, so negate Z
            print(f"   Altitude: {current_alt:.2f}m / {target_altitude}m", end='\r')
            
            if current_alt >= target_altitude * 0.95:
                print(f"\n✓ Reached target: {current_alt:.2f}m")
                target_reached = True
        
        time.sleep(0.1)
    
    print("\n[8/8] Hovering at 2 meters")
    print("\n" + "=" * 70)
    print("HOVERING AT 2 METERS")
    print("=" * 70)
    print("Press Ctrl+C to land")
    print("=" * 70 + "\n")
    
    try:
        while True:
            # Monitor position
            msg = drone.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1)
            if msg:
                alt = -msg.z
                vx, vy, vz = msg.vx, msg.vy, msg.vz
                speed = (vx**2 + vy**2 + vz**2)**0.5
                
                print(f"Hovering | Alt: {alt:.2f}m | "
                      f"Pos: X={msg.x:.2f}m Y={msg.y:.2f}m | "
                      f"Speed: {speed:.2f}m/s", 
                      end='\r')
            
            # Send heartbeat to keep connection alive
            drone.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
            
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\n\n[Landing] Initiating landing...")
        drone.mav.command_long_send(
            drone.target_system,
            drone.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        
        print("[Landing] Descending...")
        while True:
            msg = drone.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1)
            if msg:
                alt = -msg.z
                print(f"   Altitude: {alt:.2f}m", end='\r')
                
                if alt < 0.1:
                    print("\n✓ Landed")
                    break
            
            time.sleep(0.5)
    
    print("\n" + "=" * 70)
    print("Mission Complete!")
    print("=" * 70)


# ============================================================================
# COM PORT DETECTION FOR WINDOWS
# ============================================================================

def detect_com_ports():
    """Detect available COM ports on Windows"""
    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        return ports
    except ImportError:
        print("Warning: pyserial not installed. Install with: pip install pyserial")
        return []


def get_connection_string():
    """Interactive COM port selection for Windows"""
    
    print("\n" + "=" * 70)
    print("CONNECTION SETUP")
    print("=" * 70)
    
    print("\nConnection type:")
    print("1. USB Serial (COM port) - Real hardware")
    print("2. UDP - Simulator or network")
    print("3. TCP - Network connection")
    
    conn_type = input("\nSelect connection type (1-3) [1]: ").strip() or "1"
    
    if conn_type == "1":
        # Serial/COM port connection
        ports = detect_com_ports()
        
        if ports:
            print("\nAvailable COM ports:")
            for i, port in enumerate(ports, 1):
                print(f"  {i}. {port.device} - {port.description}")
            
            port_choice = input(f"\nSelect port (1-{len(ports)}) or enter manually (e.g., COM3): ").strip()
            
            if port_choice.isdigit() and 1 <= int(port_choice) <= len(ports):
                com_port = ports[int(port_choice)-1].device
            else:
                # Manual entry
                if not port_choice.upper().startswith("COM"):
                    com_port = f"COM{port_choice}"
                else:
                    com_port = port_choice.upper()
        else:
            com_port = input("\nNo COM ports detected. Enter COM port (e.g., COM3): ").strip()
            if not com_port.upper().startswith("COM"):
                com_port = f"COM{com_port}"
        
        print(f"\n✓ Using COM port: {com_port}")
        return com_port
        
    elif conn_type == "2":
        # UDP connection
        ip = input("\nEnter IP address [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [14550]: ").strip() or "14550"
        udp_string = f"udp:{ip}:{port}"
        print(f"\n✓ Using UDP: {udp_string}")
        return udp_string
        
    elif conn_type == "3":
        # TCP connection
        ip = input("\nEnter IP address [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [5760]: ").strip() or "5760"
        tcp_string = f"tcp:{ip}:{port}"
        print(f"\n✓ Using TCP: {tcp_string}")
        return tcp_string
    
    else:
        print("Invalid choice, using default: COM14")
        return "COM14"


def format_connection_for_method(connection_string, method):
    """Format connection string for specific method"""
    
    # For MAVSDK
    if method == "1":
        if "COM" in connection_string.upper():
            # MAVSDK serial format: serial:///COM3:57200
            return f"serial:///{connection_string}:57200"
        elif connection_string.startswith("udp:"):
            # Convert udp:127.0.0.1:14550 to udp://:14550
            parts = connection_string.split(":")
            if len(parts) >= 3:
                return f"udp://:{parts[2]}"
            return "udp://:14540"
        elif connection_string.startswith("tcp:"):
            return connection_string
        return connection_string
    
    # For DroneKit and PyMAVLink (same format)
    else:
        return connection_string


# ============================================================================
# MAIN - Choose method with Windows COM port detection
# ============================================================================

if __name__ == "__main__":
    import asyncio
    
    print("\n" + "=" * 70)
    print("PX4 DRONE TAKEOFF FOR WINDOWS")
    print("Lift 2 meters and hover at takeoff position")
    print("=" * 70)
    
    # Get connection string
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("CONTROL METHOD")
    print("=" * 70)
    print("\nChoose control method:")
    print("1. MAVSDK (RECOMMENDED - Modern, Clean, Async)")
    print("2. DroneKit (Easy to use, Good for beginners)")
    print("3. PyMAVLink (Low-level, Maximum control)")
    
    choice = input("\nEnter choice (1-3) [1]: ").strip() or "1"
    
    # Format connection string for chosen method
    formatted_connection = format_connection_for_method(connection_string, choice)
    
    print(f"\n✓ Connection: {formatted_connection}")
    print("=" * 70)
    
    # Check if required package is installed
    try:
        if choice == "1":
            import mavsdk
            print("\n--- Using MAVSDK ---")
            asyncio.run(takeoff_hover_mavsdk(formatted_connection))
            
        elif choice == "2":
            import dronekit
            print("\n--- Using DroneKit ---")
            takeoff_hover_dronekit(formatted_connection)
            
        elif choice == "3":
            import pymavlink
            print("\n--- Using PyMAVLink ---")
            takeoff_hover_pymavlink(formatted_connection)
            
        else:
            print("Invalid choice!")
            sys.exit(1)
            
    except ImportError as e:
        print(f"\n✗ ERROR: Required package not installed")
        print(f"   {e}")
        print("\nInstall required packages:")
        if choice == "1":
            print("   pip install mavsdk")
        elif choice == "2":
            print("   pip install dronekit pyserial")
        elif choice == "3":
            print("   pip install pymavlink pyserial")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\nProgram interrupted by user")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)