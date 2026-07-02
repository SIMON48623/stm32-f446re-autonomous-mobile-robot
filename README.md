# STM32F446RE Autonomous Mobile Robot

A FreeRTOS-based autonomous mobile robot project running on the STM32 NUCLEO-F446RE / STM32F446RE platform. The firmware implements a resource-constrained **Sense → Think → Act** loop for a 2D-LiDAR-based maze robot, including sensor acquisition, motor control, odometry, local obstacle avoidance, lightweight mapping, and path-planning modules.

This repository is a cleaned public release of an embedded robotics course/research project. Build artifacts, raw experiment logs, private course documents, local IDE metadata, and original sensor/debug captures have been removed before publication.

## Highlights

- **MCU platform:** STM32F446RE / NUCLEO-F446RE.
- **RTOS:** FreeRTOS with task-level separation for control, perception, planning, supervision, and UI/communication.
- **Control:** differential-drive kinematics, encoder feedback, PWM motor output, PID speed regulation, odometry update, heading correction, and stall/saturation handling.
- **Perception:** UART-DMA LiDAR acquisition, I2C MPU6500 inertial sensing, encoder sampling, and latest-snapshot sensor interfaces.
- **Planning:** wall following, VFH-style local obstacle avoidance, lightweight occupancy-grid mapping, A* path planning, frontier-style exploration, and maze-test routines.
- **Architecture:** layered `Core` / `Bsp` / `Drv` / `Lib` / `App` organization with project-specific code separated from STM32 HAL and FreeRTOS middleware.

## Repository Structure

```text
.
├── App/              # Application-layer tasks and robot behaviors
├── Bsp/              # Board support wrappers for timers, USART and EXTI
├── Core/             # STM32CubeMX-generated core code and FreeRTOS setup
├── Drv/              # Device drivers: motor, encoder, LiDAR, OLED, MPU6500
├── Lib/              # Reusable algorithms: PID, odometry, map, VFH, wall-following
├── Drivers/          # STM32 HAL and CMSIS components
├── Middlewares/      # FreeRTOS middleware
├── tools/            # Optional host-side serial/debug utilities
├── docs/             # Public architecture, pinout and validation notes
├── W4.1_Tasks.ioc    # STM32CubeMX project configuration
├── CMakeLists.txt    # CMake build entry generated for STM32 workflow
└── README.md
```


## Author / Maintainer

This public release is maintained and presented by **Yuzhang Wu**. Non-essential personal names, course-team labels, organizer-added author tags, and private coursework identifiers have been removed from project-specific source files. Third-party vendor copyright notices for STM32 HAL, CMSIS, FreeRTOS, and MPU6500/InvenSense components are retained where legally required.

## Hardware Configuration

The public pinout summary is available in [`docs/pinout.md`](docs/pinout.md). The CubeMX configuration is retained in `W4.1_Tasks.ioc` so the project can be regenerated or inspected in STM32CubeMX / STM32CubeIDE.

Typical peripherals used by the robot include:

- DC motors with encoder feedback.
- TIM8 PWM outputs for H-bridge motor control.
- TIM3 / TIM4 encoder interfaces.
- USART interfaces for serial telemetry and LiDAR communication.
- I2C interfaces for OLED and MPU6500.
- DMA for UART reception/transmission where appropriate.
- GPIO / EXTI for user input and safety/status handling.

## Software Architecture

The design follows a small embedded robotics stack:

1. **BSP layer** initializes low-level STM32 peripherals.
2. **Driver layer** abstracts motor, encoder, LiDAR, OLED and IMU functionality.
3. **Algorithm library layer** provides PID, odometry, VFH, wall-following and grid-map utilities.
4. **Application layer** combines these modules into FreeRTOS tasks and robot modes.

See [`docs/architecture.md`](docs/architecture.md) for the public architecture summary.

## Build / Import

### STM32CubeIDE

1. Open STM32CubeIDE.
2. Select `File` → `Import` → `Existing Projects into Workspace`.
3. Choose this repository folder as the root directory.
4. Import the detected project.
5. Build with the STM32 toolchain.

### STM32CubeMX

Open `W4.1_Tasks.ioc` to inspect or regenerate peripheral initialization code. Keep user-code sections intact when regenerating.

### CMake-based workflow

A CMake configuration is included for toolchains compatible with the STM32Cube-generated CMake project. Exact build steps depend on the installed Arm GCC / STM32Cube toolchain.

## Validation Status

This project was developed under real-time and memory constraints for an STM32F446RE-class MCU. The public code includes modules for:

- motor/encoder closed-loop control,
- LiDAR snapshot acquisition,
- MPU6500 inertial sensing,
- odometry update,
- wall following and VFH fallback,
- occupancy-grid mapping,
- A* planning,
- frontier-style exploration,
- incremental maze validation routines.

Some planning modules were implemented as experimental extensions and require hardware-specific verification before operational use. See [`docs/validation.md`](docs/validation.md).

## Privacy and Public-Release Notes

The following items were intentionally excluded from this public release:

- raw LiDAR / IMU / Bluetooth logs,
- PulseView or logic-analyzer captures,
- private course briefs, reports, and grading documents,
- locally generated build outputs,
- local IDE workspace metadata,
- screenshots, videos, and photos from physical testing,
- any personal or group-identifying material not required for code review.

This repository is intended to show the firmware architecture and implementation, not to disclose raw experiment data or private coursework documents.

## License

Project-specific source code is provided for academic portfolio and review purposes. Third-party components such as STM32 HAL, CMSIS, FreeRTOS and vendor IMU code retain their original upstream licenses.
