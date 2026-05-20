import time
from pymavlink import mavutil

PORT = "COM11"
BAUD = 115200

# ---------------- CONNECT ----------------
print("Connecting to PX4...")
master = mavutil.mavlink_connection(PORT, baud=BAUD)
master.wait_heartbeat()
print("Connected to PX4")

# ---------------- ARM ----------------
print("Arming motors...")
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 0, 0, 0, 0, 0, 0
)
time.sleep(2)

# ---------------- OFFBOARD MODE ----------------
print("Switching to OFFBOARD mode...")
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
    0,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    6,  # PX4 OFFBOARD
    0, 0, 0, 0, 0
)
time.sleep(2)
print("OFFBOARD active")

# ---------------- MOTOR CONTROL ----------------
def send_motor_output(value):
    """
    value: 0.0 → 1.0
    """
    controls = [value, value, value, value, 0, 0, 0, 0]

    master.mav.set_actuator_control_target_send(
        int(time.time() * 1000),
        master.target_system,
        master.target_component,
        0,  # motor group
        controls
    )

def read_pwm():
    msg = master.recv_match(type='SERVO_OUTPUT_RAW', blocking=False)
    if msg:
        print(
            f"PWM -> "
            f"M1:{msg.servo1_raw} "
            f"M2:{msg.servo2_raw} "
            f"M3:{msg.servo3_raw} "
            f"M4:{msg.servo4_raw}"
        )

print("\nRamping motors...\n")

for thrust in [0.5, 0.55, 0.60, 0.65, 0.7]:
    print(f"Applying thrust: {thrust}")
    send_motor_output(thrust)

    for _ in range(10):
        read_pwm()
        time.sleep(0.2)

# ---------------- STOP ----------------
print("\nStopping motors...")
send_motor_output(0.0)
time.sleep(2)

print("Disarming...")
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    0, 0, 0, 0, 0, 0, 0
)

print("DISARMED")
