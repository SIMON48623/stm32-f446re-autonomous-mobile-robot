# Validation Notes

This public release keeps the firmware implementation and high-level validation plan, while removing private raw logs and course documents.

## Included Validation Hooks

The project contains incremental test routines in `App/Inc/app_test_maze.h` and `App/Src/app_test_maze.c`, including:

1. stationary map update checks,
2. A* dry-run checks,
3. frontier-detection checks,
4. wall-following calibration,
5. timed 90-degree turn calibration,
6. straight-segment odometry checks,
7. full autonomous exploration / exit / return behavior.

## Removed From Public Release

The following were excluded intentionally:

- raw Bluetooth / serial logs,
- phone or camera test recordings,
- logic-analyzer captures,
- private lab briefs and grading documents,
- draft reports and local notes.

## Known Engineering Limitations

- Encoder scale mismatch can create odometry drift.
- IMU yaw is used as a short-term correction and is not a full drift-free heading source.
- The occupancy-grid, A* and frontier modules are lightweight MCU-oriented implementations, not a full general-purpose SLAM stack.
- Parameters such as wall-following gains, VFH thresholds and turning durations require hardware-level tuning.
