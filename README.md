# ESP32 AMR firmware and ROS 2 control

This repository contains the ESP32-S3 motor firmware, its ESP-IDF project configuration, UART protocol support, and host-side AMR control and regression code.

## Current system

The deployed ROS 2 path runs **amr_navigation_bridge.py** on the Raspberry Pi. It owns the Pi-to-ESP32 UART link, publishes joint feedback, and applies the existing command freshness, STOP verification, and firmware protocol checks. **amr_navigation_velocity.py** and **amr_navigation_task.py** run as their own ROS 2 node, admitting Nav2/manual velocity onto the bridge and tracking action goal state; **amr_odom_from_joints.py** runs as its own node publishing wheel odometry from joint feedback. The active host-side import closure is **amr_diagnostics**, **amr_firmware_link**, **amr_ground_protocol**, **amr_manual_safety**, **amr_manual_velocity**, **amr_motor_uart**, **amr_navigation_bridge**, **amr_navigation_link**, **amr_navigation_task**, **amr_navigation_velocity**, **amr_odom_from_joints**, and **amr_wheel_drive**. The **tools/amr_manual_keyboard.py** and **tools/amr_mapping_teleop.py** operator utilities are part of this active path too.

The **my_amr** repository supplies ROS bringup, Nav2, velocity admission, odometry, and robot description. Use its [operator quick start](https://github.com/lolrrphagame/my_amr/blob/main/QUICK_START.md) and [master acceptance record](https://github.com/lolrrphagame/my_amr/blob/main/docs/MASTER_ACCEPTANCE.md) for the supported robot workflow.

The V3 bridge files (`amr_ros2_bridge_v3*.py`), their commissioning tools, and the Pi-local adapter guide (`docs/pi-local-nav2.md`) were a superseded commissioning path and have been removed. The regression coverage they carried for the shared `MotorDrive`/`MotorFeedback` protocol classes (which the active `WheelDrive` still inherits unchanged) was preserved directly in `tests/test_motor_uart.py`, `tests/_fakes.py`, and `tests/test_ground_protocol.py`.

## Firmware project

The ESP-IDF project is rooted here. Firmware sources and component registration are under **main/**; **sdkconfig** and **sdkconfig.ci** preserve the project configuration. Build with the ESP-IDF version selected for the project:

    . "$IDF_PATH/export.sh"
    idf.py set-target esp32s3
    idf.py build

This repository maintenance does not change firmware behavior or flash a device. Preserve the existing motor controller, UART protocol, watchdogs, encoder handling, and verified STOP behavior when doing future work.

## Host regression checks

Run the Python host suite from the repository root:

    python3 -m pytest -q

The suite covers the firmware protocol, navigation and velocity admission, odometry, and diagnostics for the active bridge path described above.

## Operating constraints

The robot has a master power switch and no independent hardware emergency stop. Follow the current bringup and acceptance procedures before any physical operation. The separate RViz2 waypoint-panel startup issue remains open; see the [Phase 7F investigation](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/PHASE_7F_FINAL_CLEANUP_REPORT.md). Do not use panel recreation as a workaround because it can submit an unintended goal.
