# ESP32 AMR firmware and ROS 2 control

This repository contains the ESP32-S3 motor firmware, its ESP-IDF project configuration, UART protocol support, and host-side AMR control and regression code.

## Current system

The deployed ROS 2 path runs **amr_navigation_bridge.py** on the Raspberry Pi. It owns the Pi-to-ESP32 UART link, publishes joint feedback, and applies the existing command freshness, STOP verification, and firmware protocol checks. The active host-side import closure is **amr_diagnostics**, **amr_firmware_link**, **amr_ground_protocol**, **amr_manual_safety**, **amr_manual_velocity**, **amr_motor_uart**, **amr_navigation_bridge**, **amr_navigation_link**, and **amr_wheel_drive**.

The **my_amr** repository supplies ROS bringup, Nav2, velocity admission, odometry, and robot description. Use its [operator quick start](https://github.com/lolrrphagame/my_amr/blob/main/QUICK_START.md) and [master acceptance record](https://github.com/lolrrphagame/my_amr/blob/main/docs/MASTER_ACCEPTANCE.md) for the supported robot workflow.

The V3 bridge files, commissioning tools, and associated tests remain available for legacy commissioning and regression coverage. They are not imported by the current production bridge path. The Pi-local adapter guide documents a separate legacy commissioning path: [docs/pi-local-nav2.md](docs/pi-local-nav2.md).

## Firmware project

The ESP-IDF project is rooted here. Firmware sources and component registration are under **main/**; **sdkconfig** and **sdkconfig.ci** preserve the project configuration. Build with the ESP-IDF version selected for the project:

    . "$IDF_PATH/export.sh"
    idf.py set-target esp32s3
    idf.py build

This repository maintenance does not change firmware behavior or flash a device. Preserve the existing motor controller, UART protocol, watchdogs, encoder handling, and verified STOP behavior when doing future work.

## Host regression checks

Run the Python host suite from the repository root:

    python3 -m pytest -q

The suite covers the firmware protocol, navigation and velocity admission, odometry, diagnostics, and the retained bridge/commissioning paths. Native C policy and UART-startup checks are also part of the host regression set.

## Operating constraints

The robot has a master power switch and no independent hardware emergency stop. Follow the current bringup and acceptance procedures before any physical operation. The separate RViz2 waypoint-panel startup issue remains open; see the [Phase 7F investigation](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/PHASE_7F_FINAL_CLEANUP_REPORT.md). Do not use panel recreation as a workaround because it can submit an unintended goal.
