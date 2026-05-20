#!/usr/bin/env python3
"""
PX4 GPS Waypoint Mission
Scenario:
  1. Take off to user-defined altitude
  2. Capture current GPS position (lat/lon)
  3. Calculate GPS coordinate N meters east from current position
  4. Fly to that GPS waypoint at the same altitude
  5. Activate Return to Launch (RTL) and land
"""

import asyncio
import sys
import math


# ============================================================================
# GPS UTILITIES
# ============================================================================

def calculate_east_gps_(lat_deg, lon_deg, distance_m):
    """
    Calculate a new GPS coordinate that is `distance_m` meters directly
    east from the given lat/lon.

    Moving east changes ONLY longitude. The longitude degree size shrinks
    with latitude (cos correction), so we account for that.

    Uses the flat-earth approximation — accurate for small distances (< a few km).

    Returns:
        (new_lat_deg, new_lon_deg)
    """
    # Earth's radius in meters
    EARTH_RADIUS_M = 6_378_137.0

    # Δlongitude in degrees for moving east by distance_m
    # Longitude degree length = (pi/180) * R * cos(lat)
    delta_lon = (distance_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))) * (180.0 / math.pi)

    new_lat = lat_deg        # Moving east doesn't change latitude
    new_lon = lon_deg + delta_lon

    return new_lat, new_lon

def calculate_east_gps(lat_deg, lon_deg, distance_m):
    """
    Calculate a new GPS coordinate that is `distance_m` meters directly
    north from the given lat/lon.

    Moving north changes ONLY latitude. Latitude degrees are fixed size
    (no cos correction needed — they are equal everywhere on Earth).

    Uses the flat-earth approximation — accurate for small distances (< a few km).

    Returns:
        (new_lat_deg, new_lon_deg)
    """
    # Earth's radius in meters
    EARTH_RADIUS_M = 6_378_137.0

    # Δlatitude in degrees for moving north by distance_m
    # Latitude degree length = (pi/180) * R  (constant everywhere)
    delta_lat = (distance_m / EARTH_RADIUS_M) * (180.0 / math.pi)
    delta_lon = (distance_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))) * (180.0 / math.pi)


    new_lat = lat_deg #+ delta_lat
    new_lon = lon_deg + delta_lon  # Moving north doesn't change longitude

    return new_lat, new_lon


# ============================================================================
# CONNECTION SETUP
# ============================================================================

def detect_com_ports():
    try:
        import serial.tools.list_ports
        return list(serial.tools.list_ports.comports())
    except ImportError:
        return []


def get_connection_string():
    print("\n" + "=" * 70)
    print("CONNECTION SETUP")
    print("=" * 70)

    print("\nConnection type:")
    print("  1. USB Serial (COM port)")
    print("  2. UDP  - Simulator")
    print("  3. TCP  - Network")

    conn_type = input("\nSelect (1-3) [1]: ").strip() or "1"

    if conn_type == "1":
        ports = detect_com_ports()

        if ports:
            print("\nAvailable COM ports:")
            for i, port in enumerate(ports, 1):
                print(f"  {i}. {port.device} - {port.description}")

            port_choice = input(
                f"\nSelect port (1-{len(ports)}) or enter manually: "
            ).strip()

            if port_choice.isdigit() and 1 <= int(port_choice) <= len(ports):
                com_port = ports[int(port_choice) - 1].device
            else:
                com_port = (
                    port_choice.upper()
                    if port_choice.upper().startswith("COM")
                    else f"COM{port_choice}"
                )
        else:
            com_port = input("\nEnter COM port (e.g., COM3): ").strip()
            com_port = (
                com_port.upper()
                if com_port.upper().startswith("COM")
                else f"COM{com_port}"
            )

        print(f"\n✓ Using: {com_port}")
        return f"serial:///{com_port}:57600"

    elif conn_type == "2":
        port = input("Enter UDP port [14550]: ").strip() or "14550"
        return f"udp://:{port}"

    elif conn_type == "3":
        ip   = input("\nEnter IP   [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Enter port [5760]:       ").strip() or "5760"
        return f"tcp:{ip}:{port}"

    return "serial:///COM14:57600"


# ============================================================================
# MAIN MISSION
# ============================================================================

async def run_mission(connection_string: str, target_altitude_m: float,
                      forward_distance_m: float):
    """
    Full mission coroutine:
      Takeoff → Capture GPS → Offboard PositionGlobalYaw to waypoint → RTL

    WHY OFFBOARD instead of goto_location:
      goto_location sends MAVLink DO_REPOSITION which PX4 only accepts in
      very specific flight-mode states. After a normal takeoff PX4 stays
      in 'Takeoff' mode and denies the command (COMMAND_DENIED).
      Offboard mode with PositionGlobalYaw works in all conditions because
      we are sending continuous setpoints that PX4 must follow.
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, PositionGlobalYaw

    # Resolve the correct AltitudeType enum at runtime.
    # MAVSDK versions name it differently (AMSL vs AMSL_RELATIVE etc).
    # Pick the first member whose name contains "AMSL" — always the right one.
    _alt_type = None
    for member in PositionGlobalYaw.AltitudeType:
        if "AMSL" in member.name:
            _alt_type = member
            break
    if _alt_type is None:
        _alt_type = list(PositionGlobalYaw.AltitudeType)[0]  # fallback

    drone = System()

    print("\n" + "=" * 70)
    print("PX4 GPS WAYPOINT MISSION  (Offboard / PositionGlobalYaw)")
    print("=" * 70)
    print(f"  Takeoff altitude : {target_altitude_m} m")
    print(f"  East distance    : {forward_distance_m} m")
    print("=" * 70)

    # ------------------------------------------------------------------
    # 1. Connect
    # ------------------------------------------------------------------
    print(f"\n[1/6] Connecting to PX4 at {connection_string}...")
    await drone.connect(system_address=connection_string)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Drone connected!")
            break

    # ------------------------------------------------------------------
    # 2. Wait for GPS fix and home position
    # ------------------------------------------------------------------
    print("[2/6] Waiting for GPS fix + home position...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ GPS fix OK, home position set")
            break

    # ------------------------------------------------------------------
    # 3. Arm & take off
    # ------------------------------------------------------------------
    print("\n[3/6] Arming...")
    await drone.action.arm()
    print("✓ Armed")

    print(f"[4/6] Taking off to {target_altitude_m} m...")
    await drone.action.set_takeoff_altitude(target_altitude_m)
    await drone.action.takeoff()

    # Monitor climb to 95% of target altitude
    async for position in drone.telemetry.position():
        alt = position.absolute_altitude_m
        print(f"   Altitude: {alt:.2f} m / {target_altitude_m} m", end="\r")
        if alt >= target_altitude_m * 0.9:
            print(f"\n✓ Reached target altitude: {alt:.2f} m")
            break
        await asyncio.sleep(0.1)

    print("\nStabilizing for 3 seconds...")
    await asyncio.sleep(3.0)

    # ------------------------------------------------------------------
    # 4. Capture current GPS position (at hover altitude)
    # ------------------------------------------------------------------
    print("\n[5/6] Capturing current GPS position...")

    home_lat = home_lon = home_abs_alt = None
    async for position in drone.telemetry.position():
        home_lat     = position.latitude_deg
        home_lon     = position.longitude_deg
        home_abs_alt = position.absolute_altitude_m
        break

    print(f"✓ Current GPS captured:")
    print(f"   Latitude  : {home_lat:.8f} °")
    print(f"   Longitude : {home_lon:.8f} °")
    print(f"   Abs Alt   : {home_abs_alt:.2f} m (AMSL)")

    # ------------------------------------------------------------------
    # 5. Calculate east waypoint
    # ------------------------------------------------------------------
    wp_lat, wp_lon = calculate_east_gps(home_lat, home_lon, forward_distance_m)
    wp_alt_amsl    = home_abs_alt   # same absolute altitude

    print(f"\n✓ Waypoint calculated ({forward_distance_m} m east):")
    print(f"   Latitude  : {wp_lat:.8f} °")
    print(f"   Longitude : {wp_lon:.8f} °")
    print(f"   Abs Alt   : {target_altitude_m:.2f} m")

    # ------------------------------------------------------------------
    # 6. Fly to GPS waypoint via OFFBOARD mode (PositionGlobalYaw)
    #
    #    Procedure required by PX4:
    #      a) Send at least ONE setpoint before calling offboard.start()
    #      b) Start offboard mode
    #      c) Keep sending setpoints at ≥ 2 Hz until arrived
    # ------------------------------------------------------------------
    print(f"\n[6/6] Starting OFFBOARD mode for GPS waypoint navigation...")

    ACCEPTANCE_RADIUS_M = 0.5   # metres — consider "arrived" within this

    # Build the target setpoint
    waypoint_setpoint = PositionGlobalYaw(
        lat_deg=wp_lat,
        lon_deg=wp_lon,
        alt_m=target_altitude_m,
        yaw_deg=90.0,
        altitude_type=_alt_type,
    )

    # Also build a "hold here" setpoint using current position
    hold_setpoint = PositionGlobalYaw(
        lat_deg=home_lat,
        lon_deg=home_lon,
        alt_m=target_altitude_m,
        yaw_deg=90.0,
        altitude_type=_alt_type,
    )

    # (a) Pre-load setpoint BEFORE starting offboard — mandatory for PX4
    await drone.offboard.set_position_global(hold_setpoint)
    await asyncio.sleep(0.2)

    # (b) Start offboard mode
    try:
        await drone.offboard.start()
        print("✓ Offboard mode ACTIVE")
    except OffboardError as e:
        print(f"✗ Failed to start offboard mode: {e}")
        print("  Check PX4 params: COM_RCL_EXCEPT=4, COM_OF_LOSS_T=1.0")
        await drone.action.land()
        return

    await asyncio.sleep(1.0)   # Brief settle in offboard before moving

    # (c) Send waypoint and monitor arrival
    print(f"\n   Navigating {forward_distance_m} m east — monitoring...")
    await drone.offboard.set_position_global(waypoint_setpoint)

    TIMEOUT_S      = 60.0   # Safety timeout
    start_time     = asyncio.get_event_loop().time()

    async for position in drone.telemetry.position():
        curr_lat = position.latitude_deg
        curr_lon = position.longitude_deg
        curr_alt = position.absolute_altitude_m

        # Distance to waypoint (flat-earth, metres)
        dlat = (wp_lat - curr_lat) * math.pi / 180.0 * 6_378_137.0
        dlon = (wp_lon - curr_lon) * math.pi / 180.0 * 6_378_137.0 * math.cos(math.radians(curr_lat))
        dist = math.sqrt(dlat ** 2 + dlon ** 2)

        elapsed = asyncio.get_event_loop().time() - start_time
        print(
            f"   Dist to WP: {dist:.2f} m | Alt: {curr_alt:.2f} m | Elapsed: {elapsed:.1f}s",
            end="\r"
        )

        # Keep re-sending the setpoint at ~5 Hz (PX4 offboard requires ≥2 Hz)
        await drone.offboard.set_position_global(waypoint_setpoint)

        if dist <= ACCEPTANCE_RADIUS_M:
            print(f"\n✓ Waypoint reached! (dist={dist:.2f} m, t={elapsed:.1f}s)")
            break

        if elapsed > TIMEOUT_S:
            print(f"\n⚠ Timeout after {TIMEOUT_S}s — proceeding to RTL")
            break

        await asyncio.sleep(0.2)

    # Hover at waypoint for 3 seconds (keep sending setpoint)
    print("\nHovering at waypoint for 3 seconds...")
    hover_end = asyncio.get_event_loop().time() + 3.0
    while asyncio.get_event_loop().time() < hover_end:
        await drone.offboard.set_position_global(waypoint_setpoint)
        await asyncio.sleep(0.2)

    # ------------------------------------------------------------------
    # 7. Stop offboard, then RTL
    # ------------------------------------------------------------------
    print("\nStopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except OffboardError as e:
        print(f"⚠ Error stopping offboard: {e}")

    await asyncio.sleep(1.0)

    print("\n" + "=" * 70)
    print("ACTIVATING RETURN TO LAUNCH (RTL)")
    print("=" * 70)

    await drone.action.land()
    print("✓ RTL activated — drone returning to home...")

    # Monitor descent until landed
    async for position in drone.telemetry.position():
        alt = position.absolute_altitude_m
        print(f"   Altitude: {alt:.2f} m", end="\r")
        if alt <0.4:
            print("\n✓ Drone has landed successfully!")
            await drone.action.disarm()
            break
        await asyncio.sleep(0.5)

    print("\n" + "=" * 70)
    print("MISSION COMPLETE")
    print("=" * 70)


# ============================================================================
# ENTRY POINT
# ============================================================================

if __name__ == "__main__":
    print("\n" + "=" * 70)
    print("PX4 GPS WAYPOINT MISSION")
    print("Takeoff → Capture GPS → Fly Forward → RTL")
    print("=" * 70)

    print("\n📦 DEPENDENCIES:")
    print("   pip install mavsdk")
    print("\n⚠  PX4 PARAMETERS:")
    print("   - COM_RCL_EXCEPT = 4")
    print("   - COM_OF_LOSS_T  = 1.0")
    print("\n🎯 MISSION PROFILE:")
    print("   1. Takeoff to user-defined altitude")
    print("   2. Capture current GPS (lat/lon)")
    print("   3. Calculate waypoint N metres east (GPS-based)")
    print("   4. Fly to that GPS waypoint at same altitude")
    print("   5. RTL → auto-land at home")
    print("=" * 70)

    proceed = input("\nReady to proceed? (y/n) [y]: ").strip().lower() or "y"
    if proceed != "y":
        print("\n⚠ Cancelled.")
        sys.exit(0)

    # --- Altitude input ---
    while True:
        try:
            h = input("\nTakeoff altitude in metres (0.5 – 50.0) [2.0]: ").strip()
            target_altitude = 2.0 if h == "" else float(h)
            if 0.5 <= target_altitude <= 50.0:
                print(f"✓ Takeoff altitude: {target_altitude} m")
                break
            print("⚠ Must be between 0.5 and 50.0 m")
        except ValueError:
            print("⚠ Please enter a valid number")

    # --- Forward distance input ---
    while True:
        try:
            d = input("\nForward distance in metres (1 – 100) [2.0]: ").strip()
            forward_distance = 2.0 if d == "" else float(d)
            if 1.0 <= forward_distance <= 100.0:
                print(f"✓ Forward distance: {forward_distance} m")
                break
            print("⚠ Must be between 1 and 100 m")
        except ValueError:
            print("⚠ Please enter a valid number")

    # --- Connection ---
    connection_string = get_connection_string()

    print("\n" + "=" * 70)
    print("STARTING MISSION")
    print("=" * 70)

    try:
        asyncio.run(
            run_mission(connection_string, target_altitude, forward_distance)
        )
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted by user.")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)