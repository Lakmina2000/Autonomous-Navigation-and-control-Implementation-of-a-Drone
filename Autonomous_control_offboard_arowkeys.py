#!/usr/bin/env python3
"""
PX4 Real-Time Keyboard Control - Game Style
- Arrow Keys: Pitch (↑↓) and Roll (←→)
- W/S: Throttle Up/Down
- A/D: Yaw Left/Right
- Space: Return to hover
- ESC: Land
"""

import time
import sys
import asyncio
import threading

# ============================================================================
# KEYBOARD INPUT HANDLER
# ============================================================================

class KeyboardController:
    """
    Real-time keyboard input handler
    Tracks which keys are currently pressed
    """
    def __init__(self):
        self.keys_pressed = set()
        self.running = True
        
        # Control values
        self.pitch = 0.0      # Forward/backward
        self.roll = 0.0       # Left/right
        self.thrust = 0.0     # Up/down
        self.yaw = 0.0        # Rotate
        
        # Control sensitivity
        self.pitch_sensitivity = 0.5   # m/s
        self.roll_sensitivity = 0.5    # m/s
        self.thrust_sensitivity = 0.3  # Relative to hover
        self.yaw_sensitivity = 50.0    # deg/s
        
        self.landing = False
    
    def update_controls(self):
        """
        Update control values based on currently pressed keys
        """
        # Reset to hover
        self.pitch = 0.0
        self.roll = 0.0
        self.thrust = 0.0
        self.yaw = 0.0
        
        # Arrow Keys - Pitch and Roll
        if 'up' in self.keys_pressed:
            self.pitch = self.pitch_sensitivity  # Forward
        if 'down' in self.keys_pressed:
            self.pitch = -self.pitch_sensitivity  # Backward
        if 'left' in self.keys_pressed:
            self.roll = -self.roll_sensitivity  # Left
        if 'right' in self.keys_pressed:
            self.roll = self.roll_sensitivity  # Right
        
        # WASD - Throttle and Yaw
        if 'w' in self.keys_pressed:
            self.thrust = self.thrust_sensitivity  # Up
        if 's' in self.keys_pressed:
            self.thrust = -self.thrust_sensitivity  # Down
        if 'a' in self.keys_pressed:
            self.yaw = -self.yaw_sensitivity  # Rotate left
        if 'd' in self.keys_pressed:
            self.yaw = self.yaw_sensitivity  # Rotate right
        
        # ESC - Land
        if 'esc' in self.keys_pressed:
            self.landing = True
    
    def get_controls(self):
        """Get current control values"""
        self.update_controls()
        return {
            'pitch': self.pitch,
            'roll': self.roll,
            'thrust': self.thrust,
            'yaw': self.yaw,
            'landing': self.landing
        }
    
    def start_listener(self):
        """Start keyboard listener in background thread"""
        try:
            from pynput import keyboard
            
            def on_press(key):
                try:
                    # Handle character keys
                    if hasattr(key, 'char') and key.char:
                        self.keys_pressed.add(key.char.lower())
                except AttributeError:
                    # Handle special keys
                    key_name = str(key).replace('Key.', '')
                    self.keys_pressed.add(key_name)
            
            def on_release(key):
                try:
                    # Handle character keys
                    if hasattr(key, 'char') and key.char:
                        self.keys_pressed.discard(key.char.lower())
                except AttributeError:
                    # Handle special keys
                    key_name = str(key).replace('Key.', '')
                    self.keys_pressed.discard(key_name)
                
                # Stop on ESC
                if key == keyboard.Key.esc:
                    return False
            
            # Start listener
            listener = keyboard.Listener(on_press=on_press, on_release=on_release)
            listener.start()
            return True
            
        except ImportError:
            print("⚠ pynput not installed. Install with: pip install pynput")
            return False


# ============================================================================
# MAIN FLIGHT CONTROL WITH KEYBOARD
# ============================================================================

async def keyboard_flight_control(connection_string, target_height=1.2):
    """
    Real-time keyboard flight control
    """
    from mavsdk import System
    from mavsdk.offboard import OffboardError, VelocityBodyYawspeed
    
    drone = System()
    
    print("=" * 70)
    print("PX4 KEYBOARD CONTROL - REAL-TIME FLIGHT")
    print("=" * 70)
    print(f"Target Takeoff Height: {target_height}m")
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
    
    # Stabilize
    print("\nStabilizing for 2 seconds...")
    await asyncio.sleep(2.0)
    
    # ========================================================================
    # SETUP KEYBOARD CONTROL
    # ========================================================================
    print("\n[7/7] Setting up keyboard control...")
    
    keyboard_ctrl = KeyboardController()
    
    if not keyboard_ctrl.start_listener():
        print("✗ Failed to start keyboard listener")
        await drone.action.land()
        return
    
    print("✓ Keyboard listener active")
    
    # ========================================================================
    # START OFFBOARD MODE
    # ========================================================================
    print("\nStarting OFFBOARD mode...")
    
    # Set initial setpoint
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
    
    print("\n" + "=" * 70)
    print("KEYBOARD CONTROL ACTIVE")
    print("=" * 70)
    print("\n🎮 CONTROLS:")
    print("  ↑ ↓      - Pitch (Forward/Backward)")
    print("  ← →      - Roll (Left/Right)")
    print("  W / S    - Throttle (Up/Down)")
    print("  A / D    - Yaw (Rotate Left/Right)")
    print("  SPACE    - Return to hover")
    print("  ESC      - Land and exit")
    print("\n📊 STATUS:")
    print("  Release all keys to hover in place")
    print("=" * 70 + "\n")
    
    # ========================================================================
    # MAIN CONTROL LOOP - HIGH FREQUENCY
    # ========================================================================
    
    loop_count = 0
    
    try:
        while not keyboard_ctrl.landing:
            # Get keyboard input
            controls = keyboard_ctrl.get_controls()
            
            # Send control commands at 50Hz
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(
                    forward_m_s=controls['pitch'],
                    right_m_s=controls['roll'],
                    down_m_s=-controls['thrust'],  # Negative for NED frame
                    yawspeed_deg_s=controls['yaw']
                )
            )
            
            # Display status every 10 loops (5Hz display rate)
            if loop_count % 10 == 0:
                # Get current altitude
                current_altitude = target_height
                async for position in drone.telemetry.position():
                    current_altitude = position.relative_altitude_m
                    break
                
                # Get active keys
                active_keys = list(keyboard_ctrl.keys_pressed)
                active_str = ', '.join(active_keys) if active_keys else 'HOVER'
                
                # Status display
                print(f"Alt: {current_altitude:.2f}m | "
                      f"Pitch: {controls['pitch']:+.2f} | "
                      f"Roll: {controls['roll']:+.2f} | "
                      f"Thrust: {controls['thrust']:+.2f} | "
                      f"Yaw: {controls['yaw']:+.1f} | "
                      f"Keys: {active_str:20s}", 
                      end='\r')
            
            loop_count += 1
            await asyncio.sleep(0.02)  # 50Hz control rate
    
    except KeyboardInterrupt:
        print("\n\n⚠ Control interrupted")
        keyboard_ctrl.landing = True
    
    # ========================================================================
    # LANDING SEQUENCE
    # ========================================================================
    
    print("\n\n" + "=" * 70)
    print("LANDING SEQUENCE")
    print("=" * 70)
    
    # Stop offboard mode
    print("\n[Landing] Stopping offboard mode...")
    try:
        await drone.offboard.stop()
        print("✓ Offboard stopped")
    except Exception as e:
        print(f"⚠ Error: {e}")
    
    # Land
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
    print("PX4 REAL-TIME KEYBOARD CONTROL")
    print("Game-Style Flight Control")
    print("=" * 70)
    
    print("\n📦 DEPENDENCIES:")
    print("   This script requires 'pynput' for keyboard control")
    print("   Install with: pip install pynput mavsdk")
    print("\n⚠ PX4 PARAMETERS:")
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
            height_input = input("\nTakeoff height (0.5-10.0) [1.2]: ").strip()
            target_height = 1.2 if height_input == "" else float(height_input)
            if 0.5 <= target_height <= 10.0:
                print(f"✓ Takeoff height: {target_height}m")
                break
            print("⚠ Must be 0.5-10.0m")
        except ValueError:
            print("⚠ Invalid number")
    
    # Get connection
    connection_string = get_connection_string()
    
    print("\n" + "=" * 70)
    print("STARTING KEYBOARD FLIGHT CONTROL")
    print("=" * 70)
    
    try:
        asyncio.run(keyboard_flight_control(connection_string, target_height))
    except ImportError as e:
        print(f"\n✗ ERROR: {e}")
        if 'pynput' in str(e):
            print("\n📦 Install pynput:")
            print("   pip install pynput")
        else:
            print("\n📦 Install mavsdk:")
            print("   pip install mavsdk")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted")
        sys.exit(0)
    except Exception as e:
        print(f"\n✗ ERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)