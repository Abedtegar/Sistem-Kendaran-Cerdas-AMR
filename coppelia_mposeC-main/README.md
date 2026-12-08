# Assignment 4 - Pose Control Pioneer P3DX

**Pose Control** simulation of the Pioneer P3DX robot using CoppeliaSim and the Python Remote API. The robot autonomously tracks the position and orientation of a target object (`Disc`) using Forward Kinematics and pseudo-inverse matrix to compute wheel velocities.

---

## Description

This program implements pose control (position + orientation) on a differential-drive Pioneer P3DX robot inside a CoppeliaSim simulation environment. The robot navigates toward a `Disc` target object, matching both its `(x, y)` position and orientation `(θ)` using proportional control.

### Control Flow

1. Read robot and target position/orientation from the simulator
2. Compute position and orientation error
3. Calculate heading angle toward target (`arctan2`)
4. Build the Forward Kinematics (FK) matrix for the differential-drive robot
5. Compute the pseudo-inverse of the FK matrix
6. Convert errors into left and right wheel velocities
7. Normalize wheel velocities to stay within limits
8. Apply exponential smoothing for acceleration/deceleration
9. Send velocity commands to the simulator

---

## File Structure

```
Program dan Simulasi/
├── pose_control.py       # Main pose control program
├── m_p3dx.py             # Pioneer P3DX module (motors, sensors, kinematics)
├── sim.py                # CoppeliaSim Remote API Python binding
├── simConst.py           # CoppeliaSim Remote API constants
├── remoteApi.dll         # Remote API library (Windows)
├── simpleTest.py         # Basic connection test example
├── simscene.ttt          # CoppeliaSim scene file
└── README.md             # Project documentation
```

---

## Prerequisites

### Software

| Software | Version |
|---|---|
| Python | 3.8+ |
| CoppeliaSim (V-REP) | 4.x (EDU) |
| NumPy | `pip install numpy` |
| Keyboard | `pip install keyboard` |

### Remote API Library

Make sure the following files exist in the same directory:

- `sim.py`
- `simConst.py`
- `remoteApi.dll` (Windows) / `remoteApi.dylib` (Mac) / `remoteApi.so` (Linux)

---

## How to Run

### 1. Open the Scene in CoppeliaSim

Open `simscene.ttt` in CoppeliaSim.

### 2. Enable the Remote API Server

Add the following script to a child script in CoppeliaSim to execute **once at simulation start**:

```lua
simRemoteApi.start(1998)
```

> The port used is **1998**, matching the configuration in `pose_control.py`.

### 3. Start the Simulation in CoppeliaSim

Press the **Play** button in CoppeliaSim to start the simulation.

### 4. Run the Python Program

```bash
python pose_control.py
```

The terminal will print the robot and target positions every cycle:

```
Main Program Started
Connected to remote API server
x_robot  y_robot  θ_robot || x_disc  y_disc  θ_disc
```

### 5. Stop the Program

Press **Q** to stop the program and shut down the robot motors.

---

## Control Parameters

| Parameter | Value | Description |
|---|---|---|
| `KP[0]` | `0.15` | Proportional gain for X axis |
| `KP[1]` | `0.15` | Proportional gain for Y axis |
| `KP[2]` | `0.33` | Proportional gain for orientation (ω) |
| `MaxSpeed` | `3.0 rad/s` | Maximum wheel speed |
| Loop rate | `50 Hz` | Control cycle period of 20 ms |
| Smoothing | `0.85 / 0.15` | Exponential filter for acceleration |

---

## Pioneer P3DX Robot Parameters

| Parameter | Value |
|---|---|
| Wheel radius (`r`) | `0.0975 m` |
| Body width (`L`) | `0.28 m` |

### Forward Kinematics Matrix

$$
\begin{bmatrix} \dot{x} \\ \dot{y} \\ \omega \end{bmatrix}
=
\begin{bmatrix}
\frac{r}{2}\cos\theta & \frac{r}{2}\cos\theta \\
\frac{r}{2}\sin\theta & \frac{r}{2}\sin\theta \\
\frac{r}{2L} & -\frac{r}{2L}
\end{bmatrix}
\begin{bmatrix} \dot{\phi}_L \\ \dot{\phi}_R \end{bmatrix}
$$

Wheel velocities are computed using the **pseudo-inverse** of the FK matrix:

$$
\begin{bmatrix} \dot{\phi}_L \\ \dot{\phi}_R \end{bmatrix} = M_{FK}^{+} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}
$$

---

## Pose Control Logic

```
If distance to target > 0.03 m:
    ω = heading_angle_to_target × KP[2]   ← robot rotates toward target direction
If distance to target ≤ 0.03 m:
    ω = orientation_error × KP[2]          ← robot aligns to final orientation
```

---

## Remote API Connection

| Setting | Value |
|---|---|
| IP Address | `127.0.0.1` |
| Port | `1998` |
| Timeout | `5000 ms` |
| Cycle time | `5 ms` |

---

## Pioneer P3DX Ultrasonic Sensors

The `m_p3dx.py` module provides access to 16 ultrasonic sensors arranged around the robot body:

```
    ╔══════════╦══════════╗
    ║       11 ║ 12       ║
    ║     10   ║   13     ║
    ║   09     ║     14   ║
  ╔═╣ 08       ║       15 ╠═╗
  ║ ╠══════════╬══════════╣ ║
  ║ ║ 07       ║       00 ║ ║
  ╚═╣   06     ║     01   ╠═╝
    ║     05   ║   02     ║
    ║       04 ║ 03       ║
    ╚══════════╩══════════╝
```

---

## Troubleshooting

| Issue | Solution |
|---|---|
| `Failed connecting to remote API server` | Make sure CoppeliaSim is running and `simRemoteApi.start(1998)` is active |
| `sim.py` not found | Ensure `sim.py`, `simConst.py`, and `remoteApi.dll` are in the same folder |
| Robot does not move | Check that the `Disc` object exists in the CoppeliaSim scene |
| `keyboard` module error | Run the terminal as Administrator (Windows) |

---

## References

- [CoppeliaSim Remote API Documentation](https://www.coppeliarobotics.com/helpFiles/en/remoteApiFunctionsPython.htm)
- Pioneer P3DX Differential Drive Kinematics
- Robotics and Automation Course — Institut Teknologi Sepuluh Nopember
