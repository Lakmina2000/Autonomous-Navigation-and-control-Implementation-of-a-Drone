#!/usr/bin/env python3
"""
PX4 Manual Terminal Control - FIXED VERSION
- Takeoff to 1.2m automatically
- CONTINUOUS offboard heartbeat to prevent falling
- Accept manual inputs: Thrust, Yaw, Pitch, Roll
- Each input applies for 1 second, then returns to hover
"""

import time
import sys
import asyncio
import threading

# ============================================================================
# MANUAL CONTROL VIA TERMINAL WITH CONTINUOUS HEARTBEAT
# ============================================================================

async def manual_terminal_control(connection_string, target_height=1.2):
    """
    Manual drone control via terminal inputs with continuous hover maintenance
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed
    
    drone = System()
    
    print("=" * 70)
    print("PX4 MANUAL TERMINAL CONTROL - FIXED")
    print("=" * 70)
    print(f"Target Takeoff Height: {target_height}m")
    print("Control: Terminal Input (Thrust, Yaw, Pitch, Roll)")
    print("=" * 70)
    
    print(f"\n[1/7] Connecting to PX4 at {connection_string}...")
    await drone.connect(system_address=connection_string)
    
    # Wait for connection
    print("[2/7] Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Drone connected!")
            break
    
    # Wait for position estimate
    print("[3/7] Waiting for position estimate...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✓ Position estimation ready")
            break
    
    # Arm the drone
    print("\n[4/7] Arming...")
    await drone.action.arm()
    print("✓ Armed")
    
    # Set takeoff altitude
    print(f"[5/7] Setting takeoff altitude to {target_height}m...")
    await drone.action.set_takeoff_altitude(target_height)
    
    # Takeoff
    print("[6/7] Taking off...")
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
    
    # Stabilize before switching modes
    await asyncio.sleep(2.0)
    
    # ========================================================================
    # START OFFBOARD MODE WITH CONTINUOUS HEARTBEAT
    # ========================================================================
    print("\n[7/7] Starting OFFBOARD mode for manual control...")
    
    # Shared control state (accessed by both heartbeat and main loop)
    control_state = {
        'forward': 0.0,
        'right': 0.0,
        'down': 0.0,
        'yaw_rate': 0.0,
        'active': True,
        'landing': False
    }
    
    # Start offboard mode
    await drone.offboard.set_velocity_body(
        VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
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
    # BACKGROUND TASK: CONTINUOUS SETPOINT SENDER (HEARTBEAT)
    # ========================================================================
    async def offboard_heartbeat():
        """
        CRITICAL: Sends setpoints continuously at 20Hz to keep offboard alive
        Without this, PX4 will timeout and drone will fall!
        """
        while control_state['active']:
            try:
                await drone.offboard.set_velocity_body(
                    VelocityBodyYawspeed(
                        forward_m_s=control_state['forward'],
                        right_m_s=control_state['right'],
                        down_m_s=control_state['down'],
                        yawspeed_deg_s=control_state['yaw_rate']
                    )
                )
                await asyncio.sleep(0.05)  # 20Hz update rate (REQUIRED!)
            except Exception as e:
                print(f"\n⚠ Heartbeat error: {e}")
                break
    
    # Start heartbeat task in background
    heartbeat_task = asyncio.create_task(offboard_heartbeat())
    print("✓ Offboard heartbeat active (20Hz)")
    
    print("\n" + "=" * 70)
    print("MANUAL CONTROL ACTIVE - Drone Hovering Stable")
    print("=" * 70)
    print("\nControl Ranges:")
    print("  - Thrust (Up/Down):  -1.0 to +1.0  (0 = maintain altitude)")
    print("  - Yaw (Rotation):    -100 to +100  (deg/s)")
    print("  - Pitch (Forward):   -1.0 to +1.0  (m/s)")
    print("  - Roll (Right):      -1.0 to +1.0  (m/s)")
    print("\nSpecial Commands:")
    print("  - Type 'land' : Initiate landing")
    print("  - Ctrl+C      : Emergency stop")
    print("=" * 70 + "\n")
    
    # ========================================================================
    # MANUAL CONTROL LOOP (with stable hover between inputs)
    # ========================================================================
    
    try:
        while not control_state['landing']:
            # Get current telemetry
            current_altitude = target_height
            async for position in drone.telemetry.position():
                current_altitude = position.relative_altitude_m
                break
            
            # Display current status
            print(f"\n{'='*50}")
            print(f"Current Altitude: {current_altitude:.2f}m")
            print(f"Status: Hovering (waiting for input)")
            print(f"{'='*50}")
            
            # Request input type
            print("\nWhat would you like to control?")
            print("1. Thrust (vertical movement)")
            print("2. Yaw (rotation)")
            print("3. Pitch (forward/backward)")
            print("4. Roll (left/right)")
            print("5. Combined (multiple inputs)")
            print("6. Hover (explicit hover for 1 sec)")
            print("7. Land")
            
            # Get input without blocking the heartbeat
            choice = await asyncio.get_event_loop().run_in_executor(
                None, 
                input, 
                "\nEnter choice (1-7): "
            )
            choice = choice.strip()
            
            # Initialize control values (default = hover)
            thrust = 0.0
            yaw_rate = 0.0
            forward = 0.0
            right = 0.0
            
            # Process choice
            if choice == "1":
                # THRUST CONTROL
                thrust_input = await asyncio.get_event_loop().run_in_executor(
                    None, 
                    input, 
                    "Enter thrust (-1.0 to +1.0, negative=down, positive=up): "
                )
                try:
                    thrust = float(thrust_input.strip())
                    thrust = max(-1.0, min(1.0, thrust))
                    print(f"✓ Thrust: {thrust:+.2f} for 1 second")
                except ValueError:
                    print("✗ Invalid input, hovering")
                    thrust = 0.0
            
            elif choice == "2":
                # YAW CONTROL
                yaw_input = await asyncio.get_event_loop().run_in_executor(
                    None, 
                    input, 
                    "Enter yaw rate (-100 to +100 deg/s, negative=left, positive=right): "
                )
                try:
                    yaw_rate = float(yaw_input.strip())
                    yaw_rate = max(-100.0, min(100.0, yaw_rate))
                    print(f"✓ Yaw: {yaw_rate:+.1f}°/s for 1 second")
                except ValueError:
                    print("✗ Invalid input, hovering")
                    yaw_rate = 0.0
            
            elif choice == "3":
                # PITCH CONTROL
                pitch_input = await asyncio.get_event_loop().run_in_executor(
                    None, 
                    input, 
                    "Enter pitch (-1.0 to +1.0, negative=backward, positive=forward): "
                )
                try:
                    forward = float(pitch_input.strip())
                    forward = max(-1.0, min(1.0, forward))
                    print(f"✓ Pitch: {forward:+.2f}m/s for 1 second")
                except ValueError:
                    print("✗ Invalid input, hovering")
                    forward = 0.0
            
            elif choice == "4":
                # ROLL CONTROL
                roll_input = await asyncio.get_event_loop().run_in_executor(
                    None, 
                    input, 
                    "Enter roll (-1.0 to +1.0, negative=left, positive=right): "
                )
                try:
                    right = float(roll_input.strip())
                    right = max(-1.0, min(1.0, right))
                    print(f"✓ Roll: {right:+.2f}m/s for 1 second")
                except ValueError:
                    print("✗ Invalid input, hovering")
                    right = 0.0
            
            elif choice == "5":
                # COMBINED CONTROL
                print("\nEnter combined inputs (press Enter to skip):")
                
                thrust_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Thrust (-1.0 to +1.0) [0]: "
                )
                thrust = float(thrust_input.strip()) if thrust_input.strip() else 0.0
                thrust = max(-1.0, min(1.0, thrust))
                
                yaw_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Yaw (-100 to +100) [0]: "
                )
                yaw_rate = float(yaw_input.strip()) if yaw_input.strip() else 0.0
                yaw_rate = max(-100.0, min(100.0, yaw_rate))
                
                pitch_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Pitch (-1.0 to +1.0) [0]: "
                )
                forward = float(pitch_input.strip()) if pitch_input.strip() else 0.0
                forward = max(-1.0, min(1.0, forward))
                
                roll_input = await asyncio.get_event_loop().run_in_executor(
                    None, input, "  Roll (-1.0 to +1.0) [0]: "
                )
                right = float(roll_input.strip()) if roll_input.strip() else 0.0
                right = max(-1.0, min(1.0, right))
                
                print(f"✓ Combined: T={thrust:+.2f}, Y={yaw_rate:+.1f}, "
                      f"P={forward:+.2f}, R={right:+.2f}")
            
            elif choice == "6":
                # EXPLICIT HOVER
                print("✓ Hovering in place for 1 second")
                thrust = 0.0
                yaw_rate = 0.0
                forward = 0.0
                right = 0.0
            
            elif choice == "7" or choice.lower() == "land":
                # LAND
                print("✓ Landing initiated")
                control_state['landing'] = True
                break
            
            else:
                print("✗ Invalid choice, hovering for 1 second")
            
            # ================================================================
            # APPLY CONTROL FOR 1 SECOND (heartbeat continues in background)
            # ================================================================
            
            print(f"\nApplying control for 1 second...")
            
            # Update shared state for heartbeat to use
            control_state['forward'] = forward
            control_state['right'] = right
            control_state['down'] = -thrust  # Negative because NED frame
            control_state['yaw_rate'] = yaw_rate
            
            # Wait 1 second while heartbeat sends these values
            start_time = time.time()
            while time.time() - start_time < 1.0:
                async for position in drone.telemetry.position():
                    alt = position.relative_altitude_m
                    break
                
                remaining = 1.0 - (time.time() - start_time)
                print(f"   Altitude: {alt:.2f}m | Time: {remaining:.1f}s", end='\r')
                await asyncio.sleep(0.1)
            
            # Return to hover (heartbeat will continue sending these)
            print(f"\n✓ Control applied. Returning to hover...\n")
            control_state['forward'] = 0.0
            control_state['right'] = 0.0
            control_state['down'] = 0.0
            control_state['yaw_rate'] = 0.0
            
            await asyncio.sleep(0.5)  # Brief pause before next input
    
    except KeyboardInterrupt:
        print("\n\n⚠ Control interrupted by user")
        control_state['landing'] = True
    
    # ========================================================================
    # STOP HEARTBEAT AND LAND
    # ========================================================================
    
    print("\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)
    
    # Stop the heartbeat task
    control_state['active'] = False
    await asyncio.sleep(0.2)  # Give heartbeat time to stop
    
    # Stop offboard mode
    print("\n[Landing] Stopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except Exception as e:
        print(f"⚠ Error stopping offboard: {e}")
    
    # Land using standard command
    print("[Landing] Initiating landing...")
    await drone.action.land()
    
    # Monitor landing
    print("[Landing] Descending...")
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        print(f"   Altitude: {altitude:.2f}m", end='\r')
        
        if altitude < 0.1:
            print("\n✓ Landed successfully")
            break
        
        await asyncio.sleep(0.5)
    
    # Clean up heartbeat task
    heartbeat_task.cancel()
    
    print("\n" + "=" * 70)
    print("FLIGHT COMPLETE")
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
    print("PX4 MANUAL TERMINAL CONTROL - STABLE HOVER")
    print("Interactive Control with Continuous Heartbeat")
    print("=" * 70)
    
    print("\n⚠ REQUIREMENTS:")
    print("   PX4 Parameters must be set:")
    print("   - COM_RCL_EXCEPT = 4")
    print("   - COM_OF_LOSS_T = 1.0")
    print("=" * 70)
    
    proceed = input("\nReady to proceed? (y/n) [y]: ").strip().lower() or 'y'
    if proceed != 'y':
        print("\n⚠ Setup cancelled")
        sys.exit(0)
    
    # Get target height
    while True:
        try:
            height_input = input("\nEnter takeoff height in meters (0.5 - 10.0) [1.2]: ").strip()
            target_height = 1.2 if height_input == "" else float(height_input)
            
            if 0.5 <= target_height <= 10.0:
                print(f"✓ Takeoff height set to: {target_height}m")
                break
            else:
                print("⚠ Height must be between 0.5m and 10.0m")
        except ValueError:
            print("⚠ Invalid input. Please enter a number.")
    
    # Get connection
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("STARTING MANUAL CONTROL FLIGHT")
    print("=" * 70)
    
    try:
        asyncio.run(manual_terminal_control(connection_string, target_height))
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