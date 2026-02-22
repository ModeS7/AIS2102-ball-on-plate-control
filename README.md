# Ball-on-Plate 3DOF Control System

A closed-loop ball-balancing platform using three servo motors, computer vision (OpenCV), and PID control with a real-time Kivy GUI for parameter tuning and visualization.

![Demo](demo.gif)

## Course Information

- **Course:** [AIS2102 - Dynamiske systemer](https://www.ntnu.edu/studies/courses/AIS2102)
- **Institution:** NTNU - Norwegian University of Science and Technology
- **Semester:** Spring 2022

## Overview

This project balances and steers a ball on a tilting plate using a 3 degrees-of-freedom (DOF) servo platform. A top-mounted camera detects the ball via HSV color thresholding (OpenCV), and a PID controller computes tilt corrections for each of the three servos. A Kivy-based GUI provides real-time plots of servo errors and ball position, along with sliders for live PID tuning.

The system runs as three parallel processes using Python's `multiprocessing`:

1. **Ball Tracker** - OpenCV-based color detection, extracts ball (x, y) coordinates relative to plate center
2. **Servo Controller** - PID computation per servo axis, sends angle commands to Arduino over serial
3. **Kivy GUI** - Real-time error/position graphs, PID sliders, and control mode buttons

An Arduino receives servo angle commands and drives the hardware.

## Architecture

```
Camera --> OpenCV (ball detection) --> PID Controller --> Serial --> Arduino --> Servos
                                           |
                                     Kivy GUI (live plots + PID sliders)
```

The three servos are arranged in an equilateral triangle (120 degrees apart). Each servo's error is computed as the ball's distance from the line perpendicular to that servo's line of action:

- Servo 1 (Y-axis): `error = y_ball - y_setpoint`
- Servo 2 (120 deg CW): `error = (sqrt(3)*(x_ball - x_set) + (y_set - y_ball)) / 2`
- Servo 3 (120 deg CCW): `error = (sqrt(3)*(x_set - x_ball) + (y_set - y_ball)) / 2`

## Project Structure

```
.
├── python/
│   ├── main.py               # Full integrated system (vision + PID + GUI)
│   ├── gui.py                 # Standalone Kivy GUI (for development/testing)
│   ├── pid.kv                 # Kivy layout definition
│   ├── pid_custom.py          # Custom PID with path tracing (circle/square)
│   ├── ball_tracker.py        # Standalone OpenCV ball detection demo
│   └── servo_controller.py    # Standalone servo control with Tkinter sliders
├── arduino/
│   ├── pid_touchscreen/       # Original Arduino Due firmware (touchscreen-based PID)
│   │   └── pid_touchscreen.ino
│   └── serial_servo_control/  # Simplified firmware for Python-driven PID
│       ├── serial_servo_control.ino
│       └── serial_servo_control_calibrated.ino  # With hardware-calibrated offsets
├── hardware/
│   └── stl/                   # 3D-printable platform parts
├── requirements.txt
└── .gitignore
```

## Tech Stack

- **Python 3.8+** - Main control software
- **OpenCV** (`cv2`) + **cvzone** - Computer vision ball tracking
- **Kivy** + **kivy-garden.graph** - Real-time GUI with plotting
- **PySerial** - Arduino serial communication
- **Arduino (C++)** - Servo PWM control, median filtering
- **SolidWorks / 3D Printing** - Mechanical platform design

## Hardware

- 1x Arduino Due (or compatible)
- 3x Servo motors (standard, 5V)
- 1x USB webcam (1280x720)
- 3D-printed platform (STL files in `hardware/stl/`)
- Colored ball (red/magenta for HSV detection)

## How to Run

### Prerequisites

```bash
pip install -r requirements.txt
```

You also need the `kivy-garden.graph` package:

```bash
garden install graph
```

### Arduino Setup

1. Upload `arduino/serial_servo_control/serial_servo_control.ino` to your Arduino
2. Note the serial port (e.g., `COM6` on Windows)

### Running the System

1. Update the serial port in `python/main.py` (line ~102: `port_id = 'COM6'`)
2. Update the camera port if needed (line ~59: `camera_port = 0`)
3. Calibrate the HSV color values for your ball (line ~71)
4. Calibrate the center point of the plate (line ~72)
5. Run:

```bash
cd python
python main.py
```

This launches three processes: the camera feed window, servo controller, and the Kivy GUI with PID sliders.

### Standalone Tools

- `python ball_tracker.py` - Test ball detection without servos
- `python servo_controller.py` - Test servo control with manual sliders
- `python gui.py` - Test the Kivy GUI layout without hardware

## Acknowledgments

The Arduino touchscreen-based PID firmware (`arduino/pid_touchscreen/`) is based on the [Ball-On-Plate-Machine](https://github.com/) open-source project. The computer vision extension in `python/` was developed as the course project, replacing the touchscreen input with camera-based ball tracking.
