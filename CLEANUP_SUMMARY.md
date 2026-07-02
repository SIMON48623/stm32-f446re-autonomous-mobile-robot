# Public Release Cleanup Summary

This repository was cleaned before publication as a GitHub portfolio project.

## Removed

- private course briefs and report documents,
- local Word/PDF/image files under the previous `documents/` folder,
- raw Bluetooth / serial logs,
- local STM32CubeIDE settings and debug-launch metadata,
- assistant-specific notes and skill files,
- build outputs and generated binaries,
- screenshots, photos and other raw experiment media.

## Retained

- STM32CubeMX project configuration (`W4.1_Tasks.ioc`),
- project source code in `App/`, `Bsp/`, `Core/`, `Drv/`, `Lib/`,
- STM32 HAL / CMSIS / FreeRTOS components,
- CMake configuration,
- optional host-side serial tools,
- public README and architecture documentation.

## Sanitization Notes

- The public repo does not include raw sensor captures or personal/course-identifying documents.
- A local absolute path in the STM32CubeIDE launch configuration was removed by excluding the launch file.
- A personal email embedded in an internal comment was removed.

## Attribution Cleanup

- Removed organizer-added or non-essential personal author tags from project-specific source headers.
- Removed non-project organization copyright strings from custom application/driver/library code.
- Kept third-party vendor notices for STM32 HAL, CMSIS, FreeRTOS, and MPU6500/InvenSense files.
- Public repository attribution is now centered on Yuzhang Wu as maintainer/presenter of this portfolio release.
