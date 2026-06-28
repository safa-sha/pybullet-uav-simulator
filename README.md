# UAV Simulation and Teleoperation using PyBullet

## Overview
This project implements a simulated UAV (drone) environment in PyBullet with real-time teleoperation and basic autonomous control features.

The drone is spawned from a URDF model and can be controlled through a separate teleoperation client using socket communication.

## Features

- Drone simulation using PyBullet
- URDF-based quadrotor model
- Keyboard teleoperation
- Client-server architecture using TCP sockets
- Smooth motion using velocity ramping
- Clockwise and counter-clockwise orbit mode
- Closed-loop altitude hold using PID control
- Real-time simulation and control

---

## Project Structure

```text
project/
│
├── sim.py          # Main simulation server
├── teleop.py       # Keyboard teleoperation client
├── cf2x.urdf       # Drone model
├── README.md
└── assets/         # Additional meshes/textures (if any)
```

---

## Requirements

- Python 3.10+
- PyBullet
- Pygame

Install dependencies:

```bash
pip install pybullet pygame
```

---

## System Architecture

```text
            Commands
Teleop -----------------> Simulation
Client                    Server
   ^                          |
   |                          |
   +------ Sensor Feedback ---+
         (Altitude for PID)
```

The teleoperation client sends commands to the simulation server through TCP sockets.

The simulation server:
- receives control commands,
- updates the drone state,
- computes altitude feedback,
- performs PID-based altitude control.

---

## Running the Project

### Terminal 1

```bash
python sim.py
```

Wait until:

```text
Waiting for teleop connection...
```

### Terminal 2

```bash
python teleop.py
```

---

## Keyboard Controls

| Key | Action |
|-----|---------|
| ↑ | Forward |
| ↓ | Backward |
| ← | Left |
| → | Right |
| U | Ascend |
| J | Descend |
| C | Clockwise Orbit |
| O | Counter-Clockwise Orbit |
| T | Enable Altitude Hold |
| Y | Disable Altitude Hold |
| ESC | Exit Teleoperation |

---

## Velocity Ramping

Instead of changing velocity instantaneously, the simulator gradually approaches the target velocity:

```text
0 → 0.05 → 0.10 → 0.15 → ... → Target Velocity
```

This produces smoother motion and more realistic behavior.

---

## Orbit Mode

The drone can autonomously move in a circular trajectory around a fixed point.

### Clockwise Orbit
Activated using:

```text
C
```

### Counter-Clockwise Orbit
Activated using:

```text
O
```

---

## Closed-Loop Altitude Hold

The simulator implements a PID-based altitude controller.

### Control Loop

```text
Target Altitude
       ↓
     PID Controller
       ↓
 Vertical Velocity Command
       ↓
      Drone
       ↓
Measured Altitude Feedback
       ↓
     PID Controller
```

### PID Equation

```text
u(t) = Kp·e(t) + Ki∫e(t)dt + Kd·de(t)/dt
```

where:

- e(t) = altitude error
- Kp = proportional gain
- Ki = integral gain
- Kd = derivative gain

---

## Technologies Used

- Python
- PyBullet
- Pygame
- TCP Socket Programming
- PID Control

---

## Future Improvements

- Full thrust-based flight dynamics
- IMU sensor simulation
- Waypoint navigation
- Obstacle avoidance
- Autonomous path planning
- ROS integration
- Camera simulation and computer vision

---

## Author

Developed as a UAV simulation and control project using PyBullet and Python.