# BIMA Waste Sorting Robot: PC Controller

High-level control for **BIMA**, the R2C (Robotics Research Center, UKSW) waste sorting robot: threaded YOLO object detection with OpenCV DNN, a mission state machine with P-control, and a serial link to the STM32 low-level firmware.

<!-- TODO: add demo GIF/photo of detection window and robot -->

> Low-level firmware (STM32F407): [altilize/Waste-Sorting-Robot-Microcontroller](https://github.com/altilize/Waste-Sorting-Robot-Microcontroller)

## Overview

The PC is the "brain" of the robot. Each loop it grabs a camera frame, hands it to a background inference thread, polls the STM32 for odometry, heading and lidar distances, runs the navigation state machine, and sends a holonomic velocity command back. Detections are drawn in a debug window and every control cycle is logged to a daily log file.

## Features

- **Non-blocking vision**: YOLO inference runs in its own `threading.Thread`, so the control loop never waits on the model. Frames and results are exchanged through a lock-protected "latest only" buffer.
- **ONNX inference with OpenCV DNN**: 640x640 input, decoding of a `[1, 13, 8400]` output (4 box values + 9 class scores), confidence threshold and Non-Maximum Suppression.
- **Mission state machine** (`RobotBrain.calculate_movement`):
  1. Drive forward to a Y odometry target
  2. Rotate to a target heading (IMU)
  3. Approach an obstacle until a lidar distance threshold
  4. Square up to the obstacle using the left/right lidar difference
  5. Strafe right to an X target while holding distance and alignment
  6. Strafe left back to the start X target, then repeat 5
- **P-controller helper** with output clamping and a minimum speed to overcome motor deadband
- **Serial protocol client**: query (`?`), reset handshake (`RES`), and de-duplicated `M x y z` velocity commands
- **Session logging** to `logging/YYYY-MM-DD.log` with state, pose, heading, lidar and last command
- **Start from any state** (`g 3`) for testing individual mission phases

## System Architecture

```mermaid
flowchart LR
    CAM["USB camera"] --> MAIN
    subgraph PC["PC (Python)"]
        MAIN["Main loop<br/>RobotBrain"] -- "frame" --> AI["YOLOInference thread<br/>OpenCV DNN + NMS"]
        AI -- "detections" --> MAIN
        MAIN --> LOG["DataLogger<br/>logging/YYYY-MM-DD.log"]
        MAIN --> WIN["Debug window<br/>bounding boxes"]
    end
    MAIN -- "? / M x y z / RES" --> MCU["STM32F407<br/>firmware"]
    MCU -- "D pos_x pos_y heading lidar1 lidar2 ..." --> MAIN
```

Control cycle in `main.py`:

1. `cap.read()` frame, pass to the AI thread with `update_frame()`
2. `update_sensor_data()`: send `?`, parse the `D ...` reply
3. `get_latest_results()` from the AI thread
4. `calculate_movement()`: state machine, sends `M x y z`
5. Log status and show the annotated frame

## Tech Stack

- Python 3.12
- OpenCV (`cv2.dnn` for ONNX inference, camera capture, visualization)
- NumPy
- pySerial
- A YOLO detection model exported to ONNX (`best.onnx`, 9 classes, not included in this repo)

## Repository Structure

```
.
├── main.py             # RobotBrain (serial + state machine) and main loop
├── computer_vision.py  # YOLOInference thread: pre-process, inference, post-process, NMS
├── global_utils.py     # Serial config, state machine constants, P-control helper
└── data_logging.py     # Daily file logger with per-trial session headers
```

## Getting Started

```bash
pip install opencv-python numpy pyserial
```

1. Place the trained model at `./best.onnx`.
2. Set the class names in `CLASS_NAMES` in `main.py` (order must match the training `data.yaml`).
3. Set `SERIAL_PORT` and `BAUD_RATE` in `global_utils.py` to match the STM32 (firmware uses 115200).
4. Connect the camera (index `0`) and the STM32, then run:

```bash
python main.py
```

At the prompt, type `g` to start the mission from state 1, `g <n>` to start from state `n` (1 to 6), or `q` to quit. Press `q` in the detection window or `Ctrl+C` to stop; the robot is sent `M 0 0 0` on shutdown.

## Tuning

All mission targets and gains live in `global_utils.py`, grouped by state (Y target, heading target and gains, lidar approach distance, balance tolerance, strafe X targets and correction limits).

## Current Status

- Detection results are displayed and available in the main loop. Mapping a detection to a pick target is marked as TODO in `main.py`.
- The firmware's `?` reply has since been extended with leadscrew and arm encoder fields (8 tokens). `update_sensor_data()` still expects the earlier 6-token format and needs updating to match.

## My Role

I (Moses Jaguar Ersaptiarso) was the Firmware & AI Engineer for BIMA at R2C. I wrote this PC-side software (threaded vision pipeline, ONNX post-processing, mission state machine, serial protocol client and logging) as well as the STM32 firmware it controls.
