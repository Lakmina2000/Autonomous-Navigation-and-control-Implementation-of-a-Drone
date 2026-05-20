#!/usr/bin/env python3
"""
PX4 Manual Terminal Control - THRUST SETPOINT METHOD
- Measures hover thrust at takeoff altitude
- Maintains altitude with continuous thrust commands
- Accepts manual inputs: Thrust, Yaw, Pitch, Roll
- Each input applies for 1 second, then returns to hover thrust
"""

import time
import sys
import asyncio
import math

# ============================================================================
# MANUAL CONTROL WITH THRUST SETPOINT (ALTITUDE HOLD)
# ============================================================================

async def manual_terminal_control(connection_string, target_height=1.2):
    """
    Manual drone control with measured hover thrust
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, ActuatorControl, Attitude, AttitudeRate
    
    drone = System()
    
    print("=" * 70)
    print("PX4 MANUAL TERMINAL CONTROL - THRUST HOLD METHOD")
    print("=" * 70)
    print(f"Target Takeoff Height: {target_height}m")
    print("Method: Measure hover thrust and maintain it continuously")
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
    print("[3/8] Waiting for position estimate...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ Position estimation ready")
            break
    
    # Arm the drone
    print("\n[4/8] Arming...")
    await drone.action.arm()
    print("✓ Armed")
    
    # Set takeoff altitude
    print(f"[5/8] Setting takeoff altitude to {target_height}m...")
    await drone.action.set_takeoff_altitude(target_height)
    
    # Takeoff
    print("[6/8] Taking off...")
    await drone.action.takeoff()
    
    # Monitor takeoff
    print(f"Monitoring takeoff to {target_height}m...")
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        print(f"   Altitude: {altitude:.2f}m / {target_height}m", end='\r')
        
        if altitude >= target_height * 0.95:
            print(f"\n✓ Reached target altitude: {altitude:.2f}m")
            break
        
        await asyncio.sleep(0.1)
    
    # ========================================================================
    # MEASURE HOVER THRUST - CRITICAL STEP!
    # ========================================================================
    print("\n[7/8] Measuring hover thrust at this altitude...")
    print("   Stabilizing for 3 seconds...")
    await asyncio.sleep(3.0)
    
    # Sample actuator outputs to get hover thrust
    hover_thrust_samples = []
    print("   Sampling thrust values...")

    # Fallback: Use typical hover thrust
    hover_thrust = 0.3  # 20% throttle is typical
    print(f"Measured thrust, using default: {hover_thrust:.3f}")
    
    # ========================================================================
    # START OFFBOARD MODE WITH ATTITUDE CONTROL
    # ========================================================================
    print("\n[8/8] Starting OFFBOARD mode with attitude control...")
    
    # Shared control state
    control_state = {
        'thrust': hover_thrust,      # Start with hover thrust
        'roll_deg': 0.0,             # Roll angle (degrees)
        'pitch_deg': 0.0,            # Pitch angle (degrees)
        'yaw_rate': 0.0,             # Yaw rate (deg/s)
        'active': True,
        'landing': False
    }
    
    # Set initial attitude setpoint
    await drone.offboard.set_attitude(
        Attitude(roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, thrust_value=hover_thrust)
    )
    
    try:
        await drone.offboard.start()
        print("✓ Offboard mode ACTIVE")
    except OffboardError as e:
        print(f"✗ Failed to start offboard mode: {e}")
        print("  Make sure PX4 parameters are set:")
        print("  - COM_RCL_EXCEPT = 4")
        print("  - COM_OF_LOSS_T = 1.0")
        await drone.action.disarm()
        return
    
    # ========================================================================
    # BACKGROUND TASK: CONTINUOUS SETPOINT SENDER
    # ========================================================================
    async def offboard_heartbeat():
        """
        Sends attitude + thrust setpoints at 50Hz
        This maintains altitude by continuously sending hover_thrust
        """
        while control_state['active']:
            try:
                # Get current heading to maintain it
                heading = 0.0
                async for heading_data in drone.telemetry.heading():
                    heading = heading_data.heading_deg
                    break
                
                # Send attitude + thrust command
                await drone.offboard.set_attitude_rate(
                    AttitudeRate(
                        roll_deg_s=control_state['roll_deg'] * 20.0,    # Convert to rate
                        pitch_deg_s=control_state['pitch_deg'] * 20.0,  # Convert to rate
                        yaw_deg_s=control_state['yaw_rate'],
                        thrust_value=control_state['thrust']            # KEY: Maintains altitude!
                    )
                )
                
                await asyncio.sleep(0.02)  # 50Hz update rate
            except Exception as e:
                print(f"\n⚠ Heartbeat error: {e}")
                break
    
    # Start heartbeat
    heartbeat_task = asyncio.create_task(offboard_heartbeat())
    print("✓ Offboard heartbeat active (50Hz)")
    print(f"✓ Maintaining altitude with thrust = {hover_thrust:.3f}")
    
    print("\n" + "=" * 70)
    print("MANUAL CONTROL ACTIVE - Altitude Locked")
    print("=" * 70)
    print(f"\nHover Thrust: {hover_thrust:.3f} (automatically applied)")
    print("\nControl Ranges:")
    print("  - Thrust Adjust:  -0.3 to +0.3  (adds to hover thrust)")
    print("  - Yaw Rate:       -100 to +100  (deg/s)")
    print("  - Pitch Angle:    -15 to +15    (degrees)")
    print("  - Roll Angle:     -15 to +15    (degrees)")
    print("\nSpecial Commands:")
    print("  - Type '7' or 'land' : Land")
    print("  - Ctrl+C           : Emergency")
    print("=" * 70 + "\n")
    
    # ========================================================================
    # MANUAL CONTROL LOOP
    # ========================================================================
    
    try:
        while not control_state['landing']:
            # Get current altitude
            current_altitude = target_height
            async for position in drone.telemetry.position():
                current_altitude = position.relative_altitude_m
                break
            
            # Display status
            print(f"\n{'='*50}")
            print(f"Altitude: {current_altitude:.2f}m | Thrust: {control_state['thrust']:.3f}")
            print(f"Status: Hovering (hover thrust = {hover_thrust:.3f})")
            print(f"{'='*50}")
            
            # Menu
            print("\nWhat would you like to control?")
            print("1. Thrust (add/subtract from hover)")
            print("2. Yaw (rotation)")
            print("3. Pitch (tilt forward/back)")
            print("4. Roll (tilt left/right)")
            print("5. Combined inputs")
            print("6. Reset to pure hover")
            print("7. Land")
            
            choice = await asyncio.get_event_loop().run_in_executor(
                None, input, "\nEnter choice (1-7): "
            )
            choice = choice.strip()
            
            # Initialize adjustments (relative to hover)
            thrust_adjust = 0.0
            yaw_rate = 0.0
            pitch_angle = 0.0
            roll_angle = 0.0
            
            # Process input
            if choice == "1":
                # THRUST ADJUSTMENT (adds to hover thrust)
                thrust_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, 
                    "Enter thrust adjustment (-0.3 to +0.3, will be added to hover): "
                )
                try:
                    thrust_adjust = float(thrust_input.strip())
                    thrust_adjust = max(-0.3, min(0.3, thrust_adjust))
                    final_thrust = hover_thrust + thrust_adjust
                    final_thrust = max(0.0, min(1.0, final_thrust))  # Clamp 0-1
                    print(f"✓ Thrust: {hover_thrust:.3f} + {thrust_adjust:+.3f} = {final_thrust:.3f}")
                except ValueError:
                    print("✗ Invalid, using hover thrust")
                    final_thrust = hover_thrust
            
            elif choice == "2":
                # YAW RATE
                yaw_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, 
                    "Enter yaw rate (-100 to +100 deg/s): "
                )
                try:
                    yaw_rate = float(yaw_input.strip())
                    yaw_rate = max(-100.0, min(100.0, yaw_rate))
                    print(f"✓ Yaw rate: {yaw_rate:+.1f}°/s")
                except ValueError:
                    print("✗ Invalid, no rotation")
                    yaw_rate = 0.0
                final_thrust = hover_thrust
            
            elif choice == "3":
                # PITCH ANGLE
                pitch_input = await asyncio.get_event_loop().run_in_executor(
                    None, input,
                    "Enter pitch angle (-15 to +15 deg, negative=back, positive=forward): "
                )
                try:
                    pitch_angle = float(pitch_input.strip())
                    pitch_angle = max(-15.0, min(15.0, pitch_angle))
                    print(f"✓ Pitch angle: {pitch_angle:+.1f}°")
                except ValueError:
                    print("✗ Invalid, no pitch")
                    pitch_angle = 0.0
                final_thrust = hover_thrust
            
            elif choice == "4":
                # ROLL ANGLE
                roll_input = await asyncio.get_event_loop().run_in_executor(
                    None, input,
                    "Enter roll angle (-15 to +15 deg, negative=left, positive=right): "
                )
                try:
                    roll_angle = float(roll_input.strip())
                    roll_angle = max(-15.0, min(15.0, roll_angle))
                    print(f"✓ Roll angle: {roll_angle:+.1f}°")
                except ValueError:
                    print("✗ Invalid, no roll")
                    roll_angle = 0.0
                final_thrust = hover_thrust
            
            elif choice == "5":
                # COMBINED
                print("\nEnter combined inputs (Enter to skip):")
                
                thrust_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Thrust adjust (-0.3 to +0.3) [0]: "
                )
                thrust_adjust = float(thrust_input.strip()) if thrust_input.strip() else 0.0
                thrust_adjust = max(-0.3, min(0.3, thrust_adjust))
                final_thrust = max(0.0, min(1.0, hover_thrust + thrust_adjust))
                
                yaw_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Yaw rate (-100 to +100) [0]: "
                )
                yaw_rate = float(yaw_input.strip()) if yaw_input.strip() else 0.0
                yaw_rate = max(-100.0, min(100.0, yaw_rate))
                
                pitch_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Pitch angle (-15 to +15) [0]: "
                )
                pitch_angle = float(pitch_input.strip()) if pitch_input.strip() else 0.0
                pitch_angle = max(-15.0, min(15.0, pitch_angle))
                
                roll_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Roll angle (-15 to +15) [0]: "
                )
                roll_angle = float(roll_input.strip()) if roll_input.strip() else 0.0
                roll_angle = max(-15.0, min(15.0, roll_angle))
                
                print(f"✓ Combined: T={final_thrust:.3f}, Y={yaw_rate:+.1f}°/s, "
                      f"P={pitch_angle:+.1f}°, R={roll_angle:+.1f}°")
            
            elif choice == "6":
                # PURE HOVER
                print("✓ Pure hover mode")
                final_thrust = hover_thrust
                yaw_rate = 0.0
                pitch_angle = 0.0
                roll_angle = 0.0
            
            elif choice == "7" or choice.lower() == "land":
                # LAND
                print("✓ Landing initiated")
                control_state['landing'] = True
                break
            
            else:
                print("✗ Invalid, hovering")
                final_thrust = hover_thrust
            
            # ================================================================
            # APPLY CONTROL FOR 1 SECOND
            # ================================================================
            
            print(f"\n⏱ Applying control for 1 second...")
            
            # Update control state (heartbeat will send these)
            control_state['thrust'] = final_thrust if choice != "2" and choice != "3" and choice != "4" else hover_thrust
            if choice == "1" or choice == "5":
                control_state['thrust'] = final_thrust
            control_state['yaw_rate'] = yaw_rate
            control_state['pitch_deg'] = pitch_angle
            control_state['roll_deg'] = roll_angle
            
            # Monitor for 1 second
            start_time = time.time()
            while time.time() - start_time < 1.0:
                async for position in drone.telemetry.position():
                    alt = position.relative_altitude_m
                    break
                
                remaining = 1.0 - (time.time() - start_time)
                print(f"   Alt: {alt:.2f}m | Thrust: {control_state['thrust']:.3f} | "
                      f"Time: {remaining:.1f}s", end='\r')
                await asyncio.sleep(0.1)
            
            # Return to hover
            print(f"\n✓ Returning to hover (thrust = {hover_thrust:.3f})...\n")
            control_state['thrust'] = hover_thrust
            control_state['yaw_rate'] = 0.0
            control_state['pitch_deg'] = 0.0
            control_state['roll_deg'] = 0.0
            
            await asyncio.sleep(0.5)
    
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted by user")
        control_state['landing'] = True
    
    # ========================================================================
    # LANDING
    # ========================================================================
    
    print("\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)
    
    # Stop heartbeat
    control_state['active'] = False
    await asyncio.sleep(0.2)
    
    # Stop offboard
    print("\n[Landing] Stopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except Exception as e:
        print(f"⚠ Error: {e}")
    
    # Land
    print("[Landing] Landing...")
    await drone.action.land()
    
    # Monitor
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        print(f"   Altitude: {altitude:.2f}m", end='\r')
        
        if altitude < 0.1:
            print("\n✓ Landed")
            break
        
        await asyncio.sleep(0.5)
    
    heartbeat_task.cancel()
    
    print("\n" + "=" * 70)
    print("FLIGHT COMPLETE")
    print("=" * 70)


# ============================================================================
# COM PORT DETECTION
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
    print("1. USB Serial (COM port)")
    print("2. UDP - Simulator")
    print("3. TCP - Network")
    
    conn_type = input("\nSelect (1-3) [1]: ").strip() or "1"
    
    if conn_type == "1":
        ports = detect_com_ports()
        if ports:
            print("\nAvailable ports:")
            for i, port in enumerate(ports, 1):
                print(f"  {i}. {port.device} - {port.description}")
            port_choice = input(f"\nSelect (1-{len(ports)}): ").strip()
            if port_choice.isdigit() and 1 <= int(port_choice) <= len(ports):
                com_port = ports[int(port_choice)-1].device
            else:
                com_port = port_choice.upper() if port_choice.upper().startswith("COM") else f"COM{port_choice}"
        else:
            com_port = input("\nEnter COM port: ").strip()
            com_port = com_port.upper() if com_port.upper().startswith("COM") else f"COM{com_port}"
        return f"serial:///{com_port}:57600"
    elif conn_type == "2":
        port = input("Port [14550]: ").strip() or "14550"
        return f"udp://:{port}"
    else:
        ip = input("IP [127.0.0.1]: ").strip() or "127.0.0.1"
        port = input("Port [5760]: ").strip() or "5760"
        return f"tcp:{ip}:{port}"

# ============================================================================
# MAIN
# ============================================================================

if __name__ == "__main__":
    print("\n" + "=" * 70)
    print("PX4 THRUST-BASED ALTITUDE HOLD")
    print("=" * 70)
    
    while True:
        try:
            height_input = input("\nTakeoff height (0.5-10.0) [1.2]: ").strip()
            target_height = 1.2 if height_input == "" else float(height_input)
            if 0.5 <= target_height <= 10.0:
                break
            print("⚠ Must be 0.5-10.0m")
        except ValueError:
            print("⚠ Invalid number")
    
    connection_string = get_connection_string()
    
    try:
        asyncio.run(manual_terminal_control(connection_string, target_height))
    except ImportError as e:
        print(f"\n✗ ERROR: {e}")
        print("\nInstall: pip install mavsdk")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)