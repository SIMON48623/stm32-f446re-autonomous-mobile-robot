# Architecture Summary

The project implements a small real-time robotics stack for an STM32F446RE-based autonomous mobile robot.

## Layering

| Layer | Folder | Purpose |
|---|---|---|
| Core | `Core/` | STM32Cube-generated initialization, interrupt handlers, FreeRTOS setup and HAL configuration. |
| BSP | `Bsp/` | Thin board-support wrappers for timers, USART and EXTI. |
| Drivers | `Drv/` | Device-level code for motors, encoders, LiDAR, OLED and MPU6500. |
| Libraries | `Lib/` | Reusable control and navigation algorithms: PID, odometry, wall following, VFH, map and maze utilities. |
| Application | `App/` | Task-level robot behaviors, planning, control, perception, UI and test logic. |

## Runtime Flow

```text
LiDAR / IMU / Encoders
        |
        v
Perception and driver layer
        |
        v
Sensor snapshot + odometry state
        |
        v
Planning / wall-following / VFH / A*
        |
        v
Motion target
        |
        v
Control loop: PID + PWM motor output
```

## Task-Level Intent

- `ControlTask`: motor closed-loop control, odometry update and safety response.
- `PerceptionTask`: LiDAR snapshot acquisition and sensor-state publication.
- `PlanningTask`: local navigation, VFH fallback, grid-map update, A* path handling and maze behavior.
- `SupervisorTask`: system-mode arbitration and fault handling scaffolding.
- `UiCommTask`: OLED / command / telemetry interface scaffolding.

## Design Constraints

- The logic is designed for an MCU-class platform rather than a PC-based SLAM stack.
- The maze setting assumes orthogonal corridors and a small grid-like environment.
- Algorithms are intentionally lightweight to remain compatible with STM32F446RE memory and timing constraints.
