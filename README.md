# Vision-Based Self-Driving RC Car

## Overview
Autonomous lane-following robot using Raspberry Pi, computer vision, and differential drive control. The system detects the drivable lane region in real time and computes steering corrections using a PD controller.

## Code
Main implementation is available in `lane_follower.py`

## System Pipeline
Camera → OpenCV Perception → Lane Centroid Detection → PD Control → PWM Motor Control → Differential Drive

## Technologies
- Python
- OpenCV
- NumPy
- Raspberry Pi
- gpiozero
- L298N Motor Driver
- PD Control

## Features
- Real-time lane detection using HSV grey-road segmentation
- Region of Interest (ROI) processing to reduce noise
- Centroid-based lateral error calculation
- PD steering control
- Differential motor control using PWM
- Lane-loss safety stopping logic

## Hardware
- Raspberry Pi
- USB camera
- L298N H-bridge motor driver
- Two DC motors
- Differential-drive robot chassis

## Testing and Results
The system was tested on an indoor grey-mat track with straight segments, gradual curves, and sharp turns. Lane detection worked reliably under stable lighting, while sharp turns showed understeering due to hardware limitations such as battery voltage drop, motor torque limits, and L298N voltage losses.

## Limitations
- Sensitive to lighting and road surface color
- Open-loop motor speed without wheel encoders
- Understeering during sharp turns
- MIO obstacle detection was designed at system level and can be improved with lightweight object detection

## Future Improvements
- Add wheel encoders for closed-loop speed control
- Improve lane detection using adaptive thresholding
- Add YOLO-based obstacle detection for full MIO behavior
- Use a lower-loss motor driver and stronger battery
