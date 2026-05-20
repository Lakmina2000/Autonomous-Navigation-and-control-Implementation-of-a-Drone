import asyncio
from mavsdk import System
from mavsdk.offboard import Attitude

async def run():
    drone = System()

    # Telemetry connection
    await drone.connect(system_address="serial://COM14:57600") 
    #await drone.connect(system_address="serial://COM11:115200")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected via telemetry")
            break

    # 🔹 Set fallback mode BEFORE arming
    print("Setting ALTCTL mode...")
    await drone.action.set_flight_mode("ALTCTL")

    print("Arming...")
    await drone.action.arm()

    # 🔹 Start OFFBOARD
    print("Starting OFFBOARD...")
    await drone.offboard.set_attitude(
        Attitude(
            roll_deg=0,
            pitch_deg=0,
            yaw_deg=0,
            thrust_value=0.05
        )
    )
    await drone.offboard.start()

    print("Motors spinning (minimum PX4 allows)")
    await asyncio.sleep(3)

    # 🔹 Return to ALTCTL instead of LAND
    print("Stopping OFFBOARD, returning to ALTCTL")
    await drone.offboard.stop()
    await drone.action.set_flight_mode("ALTCTL")

    await asyncio.sleep(1)
    await drone.action.disarm()

asyncio.run(run())
