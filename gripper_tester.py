#!/usr/bin/env python3
"""
Gripper Tester — Jetson Simulator
----------------------------------
Simulates drone mission terminal output, sends START to Arduino,
then waits for DONE/ERROR reply. No drone or MAVSDK needed.

Usage:
    pip install pyserial
    python gripper_tester.py
"""

import serial
import time
import threading

# ── Config ────────────────────────────────────────────────────
ARDUINO_PORT      = "COM15"
ARDUINO_BAUD      = 9600
GRIPPER_TIMEOUT_S = 90

# ── ANSI colours ──────────────────────────────────────────────
GRN = "\033[92m"; YLW = "\033[93m"; RED = "\033[91m"
CYN = "\033[96m"; DIM = "\033[2m";  RST = "\033[0m"

def ok(m):   print(f"{GRN}  ✓  {m}{RST}")
def warn(m): print(f"{YLW}  ⚠  {m}{RST}")
def err(m):  print(f"{RED}  ✗  {m}{RST}")
def info(m): print(f"{CYN}      {m}{RST}")
def dim(m):  print(f"{DIM}      {m}{RST}")
def sep(t=""):
    print("\n" + "="*58)
    if t: print(f"  {t}")
    if t: print("="*58)

# ── Shared flags ──────────────────────────────────────────────
arduino_done  = False
arduino_error = False

# ── Serial reader thread ──────────────────────────────────────
def serial_reader(ser):
    global arduino_done, arduino_error
    while True:
        try:
            if ser.in_waiting:
                raw = ser.readline().decode("utf-8", errors="ignore").strip()
                if not raw:
                    continue
                if raw == "DONE":
                    ok(f"Arduino → {raw}")
                    arduino_done = True
                elif raw.startswith("ERROR"):
                    err(f"Arduino → {raw}")
                    arduino_error = True
                elif raw.startswith("    dist"):
                    dim(f"Arduino → {raw}")
                else:
                    info(f"Arduino → {raw}")
            else:
                time.sleep(0.05)
        except Exception as e:
            err(f"Reader crashed: {e}")
            arduino_error = True
            break

# ── Simulated drone states ─────────────────────────────────────
DRONE_STATES = [
    ("TAKEOFF",  "Altitude: 0.3 m  →  2.0 m target"),
    ("TAKEOFF",  "Altitude: 0.9 m  →  2.0 m target"),
    ("TAKEOFF",  "Altitude: 1.5 m  →  2.0 m target"),
    ("TAKEOFF",  "Altitude: 2.0 m  ✓  takeoff complete"),
    ("SEARCH",   "No marker | HFlow: 2.001 m"),
    ("SEARCH",   "No marker | HFlow: 1.998 m"),
    ("SEARCH",   "No marker | HFlow: 2.003 m"),
    ("SEARCH",   "Marker detected!  X:+0.45  Y:+0.32  Yaw:+12.1°"),
    ("CENTER",   "X:+0.45  Y:+0.32  Yaw:+12.1°  |  Fwd:+0.36  Rt:+0.36"),
    ("CENTER",   "X:+0.21  Y:+0.14  Yaw:+5.3°   |  Fwd:+0.17  Rt:+0.11"),
    ("CENTER",   "X:+0.08  Y:+0.05  Yaw:+2.1°   |  Fwd:+0.06  Rt:+0.04"),
    ("CENTER",   "X:+0.03  Y:+0.02  Yaw:+0.8°   |  ✓  Centered! Holding 2 s..."),
    ("CENTER",   "X:+0.02  Y:+0.01  Yaw:+0.4°   |  ✓  Center hold 1 / 2 s"),
    ("CENTER",   "X:+0.01  Y:+0.01  Yaw:+0.3°   |  ✓  Center hold complete → GRIP"),
]

def print_drone_states():
    t0 = time.time()
    for state, detail in DRONE_STATES:
        elapsed = time.time() - t0
        print(f"  [{elapsed:4.0f}s]  {state:8s}  |  {detail}")
        time.sleep(1.0)

def print_grip_hold(stop_event):
    t0 = time.time()
    while not stop_event.is_set():
        elapsed = time.time() - t0
        print(f"  [{elapsed:4.0f}s]  GRIP      |  "
              f"Holding position above marker — waiting for Arduino...")
        time.sleep(1.0)

# ── Main ──────────────────────────────────────────────────────
def main():
    sep("GRIPPER TESTER  —  Jetson Drone Simulator")
    print(f"  Port    :  {ARDUINO_PORT}")
    print(f"  Baud    :  {ARDUINO_BAUD}")
    print(f"  Timeout :  {GRIPPER_TIMEOUT_S} s")

    # ── 1. Connect ────────────────────────────────────────────
    sep("STEP 1 — Connect to Arduino")
    try:
        ser = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=1.0, write_timeout=2.0)
        print("  Port opened — waiting 2 s for Arduino boot...")
        time.sleep(2.0)
        ser.reset_input_buffer()
        ok(f"Connected on {ARDUINO_PORT}")
    except serial.SerialException as e:
        err(f"Cannot open {ARDUINO_PORT}: {e}")
        print("\n  Check the port name and that Arduino IDE Serial Monitor is closed.")
        return

    threading.Thread(target=serial_reader, args=(ser,), daemon=True).start()

    # ── 2. Simulate drone mission ─────────────────────────────
    sep("STEP 2 — Simulated Drone Mission")
    print("  (Fake telemetry — no real drone)\n")
    print_drone_states()

    # ── 3. Send START ─────────────────────────────────────────
    sep("STEP 3 — Sending START to Arduino")
    try:
        ser.write(b"START\n")
        ser.flush()
        ok("Sent:  START")
    except serial.SerialException as e:
        err(f"Write failed: {e}")
        ser.close()
        return

    # ── 4. Wait for DONE ──────────────────────────────────────
    sep("STEP 4 — Arduino Gripper Running")
    print(f"  Max wait: {GRIPPER_TIMEOUT_S} s\n")

    stop_grip_print = threading.Event()
    grip_thread = threading.Thread(
        target=print_grip_hold, args=(stop_grip_print,), daemon=True)
    grip_thread.start()

    start_t = time.time()
    while True:
        if arduino_done or arduino_error:
            break
        if time.time() - start_t >= GRIPPER_TIMEOUT_S:
            warn("Timeout reached")
            break
        time.sleep(0.1)

    stop_grip_print.set()
    grip_thread.join(timeout=2.0)
    time.sleep(0.1)

    # ── 5. Result ─────────────────────────────────────────────
    sep("STEP 5 — Mission Result")
    total = time.time() - start_t

    if arduino_done:
        ok(f"Gripper DONE  ({total:.1f} s)")
        print(f"\n  {GRN}→ Drone would LAND now{RST}\n")
        for alt in [1.8, 1.2, 0.7, 0.3, 0.0]:
            print(f"  [LAND]  Altitude: {alt:.1f} m")
            time.sleep(0.6)
        ok("Touchdown — DISARMED")
        ok("MISSION COMPLETE ✓")
    else:
        err("Gripper ERROR or timeout")
        warn("Drone would still land safely in real mission")
        warn("Check the DBG lines above for the failure point")

    ser.close()
    print()

if __name__ == "__main__":
    main()