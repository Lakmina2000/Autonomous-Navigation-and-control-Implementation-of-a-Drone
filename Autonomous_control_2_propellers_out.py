#!/usr/bin/env python3
"""
PX4 Drone Takeoff Script - SAFE TESTING MODE
Includes timeout protection for propeller-less testing
"""

import time
import sys
import signal

landing_initiated = False

# ============================================================================
# SAFE TESTING MODE CONFIGURATION
# ============================================================================

# Set to True for testing without propellers
TEST_MODE_NO_PROPELLERS = True

# Timeouts for testing (seconds)
TAKEOFF_TIMEOUT = 10  # If altitude not reached in 10s, assume no propellers
ARM_DURATION = 5      # In test mode, just arm for 5 seconds then land

# ============================================================================
# METHOD 1: Using MAVSDK - SAFE TESTING VERSION
# ============================================================================

async def takeoff_hover_mavsdk(connection_string):
    """
    PX4 Takeoff using MAVSDK - WITH SAFETY TIMEOUTS
    """
    from mavsdk import System
    import asyncio
    
    global landing_initiated
    
    drone = System()
    
    print("=" * 70)
    print("PX4 TAKEOFF SCRIPT - MAVSDK Method")
    if TEST_MODE_NO_PROPELLERS:
        print("⚠️  SAFE TEST MODE ENABLED (No Propellers)")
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
    
    # Get home position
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
    
    if TEST_MODE_NO_PROPELLERS:
        print(f"\n⚠️  TEST MODE: Motors armed for {ARM_DURATION} seconds")
        print("   (No takeoff command - safe for testing without propellers)")
        print("   Motors will spin at idle then disarm")
        print("=" * 70)
        
        # Just hold armed state for testing
        for i in range(ARM_DURATION):
            print(f"   Test armed: {i+1}/{ARM_DURATION} seconds", end='\r')
            await asyncio.sleep(1)
        
        print("\n✓ Test complete - initiating landing")
        
    else:
        # REAL FLIGHT MODE
        print("[6/8] Setting takeoff altitude to 2.0 meters...")
        await drone.action.set_takeoff_altitude(2.0)
        
        print("[7/8] Taking off...")
        await drone.action.takeoff()
        
        # Monitor altitude WITH TIMEOUT
        print("[8/8] Monitoring altitude...")
        target_altitude = 2.0
        takeoff_start = time.time()
        
        while time.time() - takeoff_start < TAKEOFF_TIMEOUT:
            async for position in drone.telemetry.position():
                altitude = position.relative_altitude_m
                elapsed = time.time() - takeoff_start
                print(f"   Altitude: {altitude:.2f}m / {target_altitude}m [{elapsed:.1f}s]", end='\r')
                
                # Check if reached target (within 5cm)
                if altitude >= target_altitude - 0.05:
                    print(f"\n✓ Reached target altitude: {altitude:.2f}m")
                    break
                
                await asyncio.sleep(0.1)
                break
            else:
                continue
            break
        
        # Check if we timed out
        if time.time() - takeoff_start >= TAKEOFF_TIMEOUT:
            print(f"\n⚠️  TIMEOUT: Altitude not reached in {TAKEOFF_TIMEOUT}s")
            print("   This usually means:")
            print("   - Propellers not installed")
            print("   - Motors too weak")
            print("   - Drone too heavy")
            print("   Landing for safety...")
        else:
            print("\n" + "=" * 70)
            print("HOVERING AT 2 METERS")
            print("=" * 70)
            print("Press Ctrl+C to land")
            print("=" * 70 + "\n")
            
            try:
                # Hover loop
                while not landing_initiated:
                    async for position in drone.telemetry.position():
                        altitude = position.relative_altitude_m
                        lat = position.latitude_deg
                        lon = position.longitude_deg
                        
                        lat_drift = (lat - takeoff_lat) * 111000
                        lon_drift = (lon - takeoff_lon) * 111000 * abs(takeoff_lat / 90)
                        
                        print(f"Hovering | Alt: {altitude:.2f}m | "
                              f"Drift: X={lon_drift:.2f}m Y={lat_drift:.2f}m", 
                              end='\r')
                        
                        await asyncio.sleep(0.5)
                        break
                        
            except KeyboardInterrupt:
                landing_initiated = True
                print("\n\n⚠️ KEYBOARD INTERRUPT DETECTED")
    
    # ALWAYS execute landing
    try:
        print("\n[Landing] Initiating landing sequence...")
        await drone.action.land()
        print("[Landing] Land command sent, descending...")
        
        landing_timeout = time.time() + 30
        landed = False
        
        while time.time() < landing_timeout and not landed:
            try:
                async for position in drone.telemetry.position():
                    altitude = position.relative_altitude_m
                    print(f"   Altitude: {altitude:.2f}m", end='\r')
                    
                    if altitude < 0.1:
                        print("\n✓ Landed successfully")
                        landed = True
                        break
                    
                    await asyncio.sleep(0.5)
                    break
            except:
                break
        
        if not landed:
            print("\n⚠️ Landing timeout - forcing disarm")
            try:
                await drone.action.disarm()
            except:
                pass
        
        await asyncio.sleep(2)
        
    except Exception as e:
        print(f"\n✗ Landing error: {e}")
    
    print("\n" + "=" * 70)
    print("Mission Complete!")
    print("=" * 70)


# ============================================================================
# METHOD 2: Using DroneKit - SAFE TESTING VERSION
# ============================================================================

def takeoff_hover_dronekit(connection_string):
    """
    PX4 Takeoff using DroneKit - WITH SAFETY TIMEOUTS
    """
    from dronekit import connect, VehicleMode
    import math
    
    vehicle = None
    
    print("=" * 70)
    print("PX4 TAKEOFF SCRIPT - DroneKit Method")
    if TEST_MODE_NO_PROPELLERS:
        print("⚠️  SAFE TEST MODE ENABLED (No Propellers)")
    print("=" * 70)
    print(f"\n[1/7] Connecting to vehicle on {connection_string}...")
    
    try:
        if "COM" in connection_string.upper() or "TTY" in connection_string.upper():
            vehicle = connect(connection_string, wait_ready=True, baud=921600, timeout=60)
        else:
            vehicle = connect(connection_string, wait_ready=True, timeout=60)
        
        print("✓ Vehicle connected!")
        print(f"   Autopilot: {vehicle.version}")
        print(f"   GPS: {vehicle.gps_0.fix_type}")
        print(f"   Battery: {vehicle.battery.voltage}V, {vehicle.battery.level}%")
        
        # Get home position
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
        
        # Set GUIDED mode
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
        
        if TEST_MODE_NO_PROPELLERS:
            print(f"\n⚠️  TEST MODE: Motors armed for {ARM_DURATION} seconds")
            print("   (No takeoff command - safe for testing)")
            print("=" * 70)
            
            for i in range(ARM_DURATION):
                print(f"   Test armed: {i+1}/{ARM_DURATION} seconds", end='\r')
                time.sleep(1)
            
            print("\n✓ Test complete - initiating landing")
            
        else:
            # REAL FLIGHT MODE
            target_altitude = 2.0
            print(f"\n[6/7] Taking off to {target_altitude} meters...")
            vehicle.simple_takeoff(target_altitude)
            
            # Monitor altitude WITH TIMEOUT
            takeoff_start = time.time()
            
            while time.time() - takeoff_start < TAKEOFF_TIMEOUT:
                altitude = vehicle.location.global_relative_frame.alt
                elapsed = time.time() - takeoff_start
                print(f"   Altitude: {altitude:.2f}m / {target_altitude}m [{elapsed:.1f}s]", end='\r')
                
                if altitude >= target_altitude * 0.95:
                    print(f"\n✓ Reached target altitude: {altitude:.2f}m")
                    break
                
                time.sleep(0.5)
            
            # Check if we timed out
            if time.time() - takeoff_start >= TAKEOFF_TIMEOUT:
                print(f"\n⚠️  TIMEOUT: Altitude not reached in {TAKEOFF_TIMEOUT}s")
                print("   Landing for safety...")
            else:
                print("\n[7/7] Hovering at takeoff position + 2m")
                print("\n" + "=" * 70)
                print("HOVERING AT 2 METERS")
                print("=" * 70)
                print("Press Ctrl+C to land")
                print("=" * 70 + "\n")
                
                try:
                    while True:
                        altitude = vehicle.location.global_relative_frame.alt
                        lat = vehicle.location.global_relative_frame.lat
                        lon = vehicle.location.global_relative_frame.lon
                        
                        dlat = lat - home.lat
                        dlon = lon - home.lon
                        distance = math.sqrt(dlat**2 + dlon**2) * 111000
                        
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
                    print("\n\n⚠️ KEYBOARD INTERRUPT DETECTED")
                    
    finally:
        if vehicle is not None:
            try:
                print("\n[Landing] Setting LAND mode...")
                vehicle.mode = VehicleMode("LAND")
                
                landing_timeout = time.time() + 30
                
                while time.time() < landing_timeout:
                    if not vehicle.armed:
                        print("\n✓ Landed and disarmed")
                        break
                    
                    try:
                        altitude = vehicle.location.global_relative_frame.alt
                        print(f"   Landing... Altitude: {altitude:.2f}m", end='\r')
                    except:
                        pass
                    
                    time.sleep(1)
                
                if vehicle.armed:
                    print("\n⚠️ Forcing disarm")
                    vehicle.armed = False
                    time.sleep(2)
                
            except Exception as e:
                print(f"\n✗ Landing error: {e}")
            finally:
                try:
                    vehicle.close()
                    print("Connection closed")
                except:
                    pass
        
        print("\n" + "=" * 70)
        print("Mission Complete!")
        print("=" * 70)


# ============================================================================
# Connection and Main Setup (same as before)
# ============================================================================

def detect_com_ports():
    try:
        import serial.tools.list_ports
        return list(serial.tools.list_ports.comports())
    except ImportError:
        print("Warning: pyserial not installed")
        return []

def get_connection_string():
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
        
        print(f"\n✓ Using COM port: {com_port}")
        return com_port
        
    elif conn_type == "2":
        ip = input("\nEnter IP address [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [14550]: ").strip() or "14550"
        return f"udp:{ip}:{port}"
        
    elif conn_type == "3":
        ip = input("\nEnter IP address [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [5760]: ").strip() or "5760"
        return f"tcp:{ip}:{port}"
    
    else:
        return "COM14"

def format_connection_for_method(connection_string, method):
    if method == "1":
        if "COM" in connection_string.upper():
            return f"serial:///{connection_string}:57200"
        elif connection_string.startswith("udp:"):
            parts = connection_string.split(":")
            if len(parts) >= 3:
                return f"udp://:{parts[2]}"
            return "udp://:14540"
        elif connection_string.startswith("tcp:"):
            return connection_string
        return connection_string
    else:
        return connection_string

def setup_signal_handler():
    global landing_initiated
    
    def signal_handler(sig, frame):
        global landing_initiated
        landing_initiated = True
        print("\n\n⚠️ Signal received, initiating landing...")
    
    signal.signal(signal.SIGINT, signal_handler)
    if hasattr(signal, 'SIGTERM'):
        signal.signal(signal.SIGTERM, signal_handler)

if __name__ == "__main__":
    import asyncio
    
    print("\n" + "=" * 70)
    print("PX4 DRONE TAKEOFF FOR WINDOWS")
    
    # Ask about test mode
    test_choice = input("\nAre propellers REMOVED? (y/n) [n]: ").strip().lower()
    TEST_MODE_NO_PROPELLERS = (test_choice == 'y')
    
    if TEST_MODE_NO_PROPELLERS:
        print("\n⚠️  SAFE TEST MODE ENABLED")
        print("   - Will arm for 5 seconds then disarm")
        print("   - No takeoff command will be sent")
        print("   - Safe for testing without propellers")
    else:
        print("\n✓ FLIGHT MODE - Propellers should be installed!")
    
    print("=" * 70)
    
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("CONTROL METHOD")
    print("=" * 70)
    print("\nChoose control method:")
    print("1. MAVSDK (RECOMMENDED)")
    print("2. DroneKit (Easy to use)")
    
    choice = input("\nEnter choice (1-2) [1]: ").strip() or "1"
    
    formatted_connection = format_connection_for_method(connection_string, choice)
    
    print(f"\n✓ Connection: {formatted_connection}")
    print("=" * 70)
    
    setup_signal_handler()
    
    try:
        if choice == "1":
            import mavsdk
            print("\n--- Using MAVSDK ---")
            asyncio.run(takeoff_hover_mavsdk(formatted_connection))
            
        elif choice == "2":
            import dronekit
            print("\n--- Using DroneKit ---")
            takeoff_hover_dronekit(formatted_connection)
            
        else:
            print("Invalid choice!")
            sys.exit(1)
            
    except ImportError as e:
        print(f"\n✗ ERROR: Required package not installed: {e}")
        if choice == "1":
            print("   pip install mavsdk")
        elif choice == "2":
            print("   pip install dronekit pyserial")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\n⚠️ Program interrupted")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)