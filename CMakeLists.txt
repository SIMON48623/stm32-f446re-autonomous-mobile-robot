cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME W4.1_Tasks)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # App layer
    ${CMAKE_SOURCE_DIR}/App/Src/app.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_control.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_perception.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_localization.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_planning.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_supervisor.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_ui.c
    ${CMAKE_SOURCE_DIR}/App/Src/test_unit.c
    ${CMAKE_SOURCE_DIR}/App/Src/app_test_maze.c
    # Drv layer
    ${CMAKE_SOURCE_DIR}/Drv/Src/motor.c
    ${CMAKE_SOURCE_DIR}/Drv/Src/encoder.c
    ${CMAKE_SOURCE_DIR}/Drv/Src/oled.c
    ${CMAKE_SOURCE_DIR}/Drv/Src/font.c
    ${CMAKE_SOURCE_DIR}/Drv/Src/lidar.c
    ${CMAKE_SOURCE_DIR}/Drv/MPU6500/inv_mpu_dmp_motion_driver.c
    ${CMAKE_SOURCE_DIR}/Drv/MPU6500/inv_mpu.c
    ${CMAKE_SOURCE_DIR}/Drv/MPU6500/MPU6050.c
    # Bsp layer
    ${CMAKE_SOURCE_DIR}/Bsp/Src/bsp_tim.c
    ${CMAKE_SOURCE_DIR}/Bsp/Src/bsp_usart.c
    # Lib layer
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_pid.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_odometry.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_vfh.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_wall_follow.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_map.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_maze.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_centering.c
    ${CMAKE_SOURCE_DIR}/Lib/Src/lib_cmd.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/App/Inc
    ${CMAKE_SOURCE_DIR}/Drv/Inc
    ${CMAKE_SOURCE_DIR}/Lib/Inc
    ${CMAKE_SOURCE_DIR}/Drv/MPU6500
    ${CMAKE_SOURCE_DIR}/Bsp/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
