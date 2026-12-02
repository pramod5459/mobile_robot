# Mechabot firmware and hardware interface

This package imports the original [AMR-Mastery firmware](https://github.com/MechaMind-Labs/AMR-Mastery/tree/main/mechabot_ws/src/mechabot_firmware), authored by Utkarsh, from the local development workspace. All 14 supplied source and configuration files match the upstream Git blob IDs. The original author and maintainer metadata are retained. See [LICENSE.upstream](LICENSE.upstream) for the upstream MIT notice; the original package manifest separately declares Apache 2.0. This discrepancy is preserved rather than relicensed.

## Components

| File | Purpose |
| --- | --- |
| `firmware/mechabot_control_firmware.ino` | ESP32 dual-wheel PID velocity control, PWM, direction control, encoder feedback and serial protocol |
| `firmware/encoder_cpr_counter*.ino` | Encoder calibration sketches |
| `src/mechabot_interface.cpp` | ROS 2 control SystemInterface using LibSerial |
| `include/mechabot_firmware/mechabot_interface.hpp` | Hardware interface declarations |
| `mechabot_interface.xml` | Plugin registration |
| `launch/hardware_interface.launch.py` | Hardware robot description and controller manager |
| `mechabot_firmware/mpu6050_driver.py` | IMU data publication |
| `mechabot_firmware/hcsr04_driver.py` | Ultrasonic distance measurements |
| `mechabot_firmware/camera_viewer.py` | Camera image subscriber and viewer |
| `mechabot_firmware/16x2lcd_driver.py` | I2C LCD display |

## Control and feedback

```mermaid
flowchart TD
    N[Nav2 / teleoperation] --> D[diff_drive_controller]
    D --> R[ROS 2 hardware interface]
    R -->|Wheel velocity commands via serial| E[ESP32]
    E --> P[Wheel PID controllers]
    P --> M[L298N motor driver]
    M --> W[DC motors and wheels]
    W --> Q[Wheel encoders]
    Q --> E
    E -->|Measured wheel velocity via serial| R
    R -->|Joint states| D
```

The supplied sketches use 500000 baud for motor control, with a 100 ms measurement/control interval and a conversion based on 370 encoder counts per wheel revolution. Wheel commands and measured velocities are represented in radians per second. The C++ interface integrates measured velocities over time for joint position feedback.

## Integration status and safe testing

This is an unmodified source import, not a newly tested firmware release. The current public robot description still selects the simulation plugin; the matching physical URDF/Xacro configuration, real bringup and any locally modified firmware need to be synchronized before the hardware launch can be considered reproducible. The serial-port default is /dev/ttyUSB1 in the imported launch file; identify the actual ESP32 port on your machine rather than relying on this default.

Before powered tests, verify wheel ordering, encoder polarity and counts, serial device, PID tuning, driver limits and a reliable independent stop mechanism. The imported sketch does not contain an explicit serial command-loss watchdog. Do not assume a disconnected host stops the motors. Test with wheels off the ground and an accessible power cutoff. No build, flash or physical test was performed during this import.
