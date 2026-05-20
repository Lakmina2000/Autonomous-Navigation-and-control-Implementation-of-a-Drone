from dronekit import connect
import time

# Connect
vehicle = connect('COM11', baud=115200)
print("Connected")

# Arm
vehicle.armed = True
while not vehicle.armed:
    time.sleep(0.5)
print("Armed")

# -------- Motor Control --------
# Spin ONLY motor 1 slowly
vehicle.channels.overrides = {
    '1': 1600,  # Motor 1
    '2': 1000,
    '3': 1000,
    '4': 1000
}

print("Motor 1 spinning slowly")
time.sleep(5)

# Spin motor 2
vehicle.channels.overrides = {
    '1': 1000,
    '2': 1600,
    '3': 1000,
    '4': 1000
}

print("Motor 2 spinning slowly")
time.sleep(5)

# Spin motor 3
vehicle.channels.overrides = {
    '1': 1000,
    '2': 1000,
    '3': 1600,
    '4': 1000
}

print("Motor 3 spinning slowly")
time.sleep(5)

# Spin motor 4
vehicle.channels.overrides = {
    '1': 1000,
    '2': 1000,
    '3': 1000,
    '4': 1600
}

print("Motor 4 spinning slowly")
time.sleep(5)

# Stop all motors
vehicle.channels.overrides = {}
vehicle.armed = False
print("Disarmed, motors stopped")
