import socket
import threading
import pybullet as p
import pybullet_data
import time
import math

print("SIM STARTED")

# ----------------------------
# PyBullet Setup
# ----------------------------

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.setGravity(0, 0, -9.8)

plane_id = p.loadURDF("plane.urdf")

drone_id = p.loadURDF(
    "cf2x.urdf",
    [0, 0, 1]
)

# ----------------------------
# Orbit
# ----------------------------

orbit_angle = 0.0
orbit_radius = 2.0
orbit_speed = 0.012

# ----------------------------
# PID Altitude Hold
# ----------------------------

target_altitude = 1.0
altitude_hold_enabled = False

Kp = 3.0
Ki = 0.02
Kd = 1.0

integral = 0.0
previous_error = 0.0

# ----------------------------
# Movement
# ----------------------------

current_command = "STOP"

vx = 0.0
vy = 0.0
vz = 0.0

target_vx = 0.0
target_vy = 0.0
target_vz = 0.0

MAX_SPEED = 2.0
RAMP_RATE = 0.03

# ----------------------------
# Socket Server
# ----------------------------

server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.bind(("localhost", 5000))
server.listen(1)

print("Waiting for teleop connection...")

conn, addr = server.accept()

print(f"Connected to {addr}")

# ----------------------------
# Receiver Thread
# ----------------------------

def receive_commands():
    global current_command

    while True:
        try:
            data = conn.recv(1024).decode().strip()

            if data:
                current_command = data

        except:
            break

threading.Thread(
    target=receive_commands,
    daemon=True
).start()

# ----------------------------
# Main Loop
# ----------------------------

while True:

    # ------------------------
    # Altitude Hold Commands
    # ------------------------

    if current_command == "ALT_HOLD":

        pos, _ = p.getBasePositionAndOrientation(drone_id)

        target_altitude = pos[2]

        altitude_hold_enabled = True

        print(
            "Altitude Hold Enabled at",
            round(target_altitude, 2)
        )

        current_command = "STOP"

    elif current_command == "ALT_RELEASE":

        altitude_hold_enabled = False

        print("Altitude Hold Disabled")

        current_command = "STOP"

    # ------------------------
    # Orbit Clockwise
    # ------------------------

    if current_command == "ORBIT":

        orbit_angle += orbit_speed

        pos, orn = p.getBasePositionAndOrientation(drone_id)

        x = orbit_radius * math.cos(orbit_angle)
        y = orbit_radius * math.sin(orbit_angle)

        p.resetBasePositionAndOrientation(
            drone_id,
            [x, y, pos[2]],
            orn
        )

        p.stepSimulation()
        time.sleep(1 / 240)
        continue

    # ------------------------
    # Orbit Reverse
    # ------------------------

    if current_command == "ORBIT_REVERSE":

        orbit_angle -= orbit_speed

        pos, orn = p.getBasePositionAndOrientation(drone_id)

        x = orbit_radius * math.cos(orbit_angle)
        y = orbit_radius * math.sin(orbit_angle)

        p.resetBasePositionAndOrientation(
            drone_id,
            [x, y, pos[2]],
            orn
        )

        p.stepSimulation()
        time.sleep(1 / 240)
        continue

    # ------------------------
    # Desired Velocity
    # ------------------------

    target_vx = 0.0
    target_vy = 0.0
    target_vz = 0.0

    if current_command == "FORWARD":
        target_vx = MAX_SPEED

    elif current_command == "BACKWARD":
        target_vx = -MAX_SPEED

    elif current_command == "LEFT":
        target_vy = MAX_SPEED

    elif current_command == "RIGHT":
        target_vy = -MAX_SPEED

    elif current_command == "UP":
        target_vz = MAX_SPEED

    elif current_command == "DOWN":
        target_vz = -MAX_SPEED

    # ------------------------
    # PID Altitude Hold
    # ------------------------

    if altitude_hold_enabled:

        pos, _ = p.getBasePositionAndOrientation(
            drone_id
        )

        altitude = pos[2]

        error = target_altitude - altitude

        integral += error

        derivative = error - previous_error

        pid_output = (
            Kp * error
            + Ki * integral
            + Kd * derivative
        )

        previous_error = error

        target_vz = max(
            -2.0,
            min(2.0, pid_output)
        )

    # ------------------------
    # Velocity Ramping
    # ------------------------

    if vx < target_vx:
        vx = min(
            vx + RAMP_RATE,
            target_vx
        )
    elif vx > target_vx:
        vx = max(
            vx - RAMP_RATE,
            target_vx
        )

    if vy < target_vy:
        vy = min(
            vy + RAMP_RATE,
            target_vy
        )
    elif vy > target_vy:
        vy = max(
            vy - RAMP_RATE,
            target_vy
        )

    if vz < target_vz:
        vz = min(
            vz + RAMP_RATE,
            target_vz
        )
    elif vz > target_vz:
        vz = max(
            vz - RAMP_RATE,
            target_vz
        )

    p.resetBaseVelocity(
        drone_id,
        linearVelocity=[
            vx,
            vy,
            vz
        ]
    )

    p.stepSimulation()

    time.sleep(1 / 240)