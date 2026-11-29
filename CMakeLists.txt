cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Use the project-local cross toolchain when an IDE invokes CMake without a
# preset.  This must happen before project() so CMake never applies Windows
# executable-link rules to arm-none-eabi-gcc.  An explicit caller-provided
# toolchain remains authoritative.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake"
        CACHE FILEPATH "STM32 ARM GNU toolchain file")
endif()

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Seif_Ctrl)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings.  This firmware contains C and assembler only.
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

option(SELF_CTRL_STANDBY_RETURN "Enable automatic native-angle standby commissioning" OFF)
option(SELF_CTRL_GRAVITY_COMPENSATION "Enable integrated gravity commissioning" OFF)
option(SELF_CTRL_MODEL_OBSERVATION "Enable compute-only model observation" OFF)
option(SELF_CTRL_STATIC_CALIBRATION "Enable one-shot static gravity data collection" OFF)

# The fixed delivery profile is tracked in the project, never chosen by the
# user in CLion. Scratch directories can still select ON/OFF explicitly.
include(Config/App/self_ctrl_delivery.cmake)
file(REAL_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake-build-debug" self_ctrl_control_dir)
file(REAL_PATH "${CMAKE_CURRENT_BINARY_DIR}" self_ctrl_build_dir)
if(CMAKE_HOST_WIN32)
    string(TOLOWER "${self_ctrl_control_dir}" self_ctrl_control_dir)
    string(TOLOWER "${self_ctrl_build_dir}" self_ctrl_build_dir)
endif()
if(self_ctrl_build_dir STREQUAL self_ctrl_control_dir)
    set(SELF_CTRL_STATIC_CALIBRATION OFF CACHE BOOL "Fixed static collection selection" FORCE)
    set(SELF_CTRL_STATIC_CALIBRATION OFF)
    set(SELF_CTRL_GRAVITY_COMPENSATION OFF CACHE BOOL "Fixed control gravity selection" FORCE)
    set(SELF_CTRL_GRAVITY_COMPENSATION OFF)
    set(SELF_CTRL_MODEL_OBSERVATION OFF CACHE BOOL "Fixed control observation selection" FORCE)
    set(SELF_CTRL_MODEL_OBSERVATION OFF)
    if(SELF_CTRL_DELIVERY_PROFILE STREQUAL "CAPTURE")
        set(SELF_CTRL_STANDBY_RETURN OFF CACHE BOOL "Fixed CLion capture profile" FORCE)
        set(SELF_CTRL_STANDBY_RETURN OFF)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_POSE_CAPTURE=1)
        message(STATUS "CLion control firmware: read-only pose capture; automatic motion OFF")
    elseif(SELF_CTRL_DELIVERY_PROFILE STREQUAL "STANDBY" OR SELF_CTRL_DELIVERY_PROFILE STREQUAL "DIRECTION" OR SELF_CTRL_DELIVERY_PROFILE STREQUAL "MODEL" OR SELF_CTRL_DELIVERY_PROFILE STREQUAL "GRAVITY" OR SELF_CTRL_DELIVERY_PROFILE STREQUAL "STATIC_CALIBRATION")
        set(SELF_CTRL_STANDBY_RETURN ON CACHE BOOL "Fixed CLion standby profile" FORCE)
        set(SELF_CTRL_STANDBY_RETURN ON)
        if(SELF_CTRL_DELIVERY_PROFILE STREQUAL "STATIC_CALIBRATION")
            set(SELF_CTRL_STATIC_CALIBRATION ON CACHE BOOL "Fixed static collection selection" FORCE)
            set(SELF_CTRL_STATIC_CALIBRATION ON)
        endif()
        if(SELF_CTRL_DELIVERY_PROFILE STREQUAL "GRAVITY")
            set(SELF_CTRL_GRAVITY_COMPENSATION ON CACHE BOOL "Fixed integrated gravity trial" FORCE)
            set(SELF_CTRL_GRAVITY_COMPENSATION ON)
        endif()
        if(SELF_CTRL_DELIVERY_PROFILE STREQUAL "DIRECTION")
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_DIRECTION_PROBE=1)
            message(STATUS "CLion control firmware: one-shot J1/J4/J5/J6 +10 degree direction observation")
        endif()
        if(SELF_CTRL_DELIVERY_PROFILE STREQUAL "MODEL")
            set(SELF_CTRL_MODEL_OBSERVATION ON CACHE BOOL "Fixed model observer" FORCE)
            set(SELF_CTRL_MODEL_OBSERVATION ON)
            message(STATUS "CLion control firmware: J2=163; compute-only gravity observation, no torque output")
        endif()
    else()
        message(FATAL_ERROR "Unknown fixed delivery profile")
    endif()
endif()

if(SELF_CTRL_STATIC_CALIBRATION)
    if(SELF_CTRL_GRAVITY_COMPENSATION)
        message(FATAL_ERROR "Static collection and gravity output are exclusive")
    endif()
    set(SELF_CTRL_STANDBY_RETURN ON)
    set(SELF_CTRL_MODEL_OBSERVATION ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_STATIC_CALIBRATION=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Modules/ArmControl/DrEmpower/dr_static_calibration.c)
endif()

if(SELF_CTRL_GRAVITY_COMPENSATION)
    set(SELF_CTRL_STANDBY_RETURN ON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_GRAVITY_OUTPUT=1 SELF_CTRL_MODEL_OBSERVER=1)
    include(cmake/self_ctrl_model_alignment.cmake)
    self_ctrl_model_alignment(${CMAKE_PROJECT_NAME} "${CMAKE_CURRENT_SOURCE_DIR}")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/Tasks/Application/DrEmpower/Component/dr_gravity_runtime.c
        App/Tasks/Application/DrEmpower/Component/dr_teach_runtime.c
        Modules/ArmControl/DrEmpower/dr_teach_stream.c)
    message(STATUS "Integrated gravity: return, 2s hold, position preload, native 0x1D torque with damping")
elseif(SELF_CTRL_MODEL_OBSERVATION)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_MODEL_OBSERVER=1)
    include(cmake/self_ctrl_model_alignment.cmake)
    self_ctrl_model_alignment(${CMAKE_PROJECT_NAME} "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

if(SELF_CTRL_STANDBY_RETURN)
    include(cmake/self_ctrl_standby_pose.cmake)
    self_ctrl_standby_pose(${CMAKE_PROJECT_NAME} "${CMAKE_CURRENT_SOURCE_DIR}" REQUIRE_CURRENT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SELF_CTRL_STANDBY_RETURN=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App/Tasks/Application/DrEmpower/Component/dr_standby_executor.c)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# Circular UART RX now links the HAL DMA implementation. Keep its Debug
# symbols, while sizing this driver for the actual F103C8 64 KiB Flash.
set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c"
    TARGET_DIRECTORY STM32_Drivers PROPERTIES COMPILE_OPTIONS "-Os")

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    UserDrivers/BSP/bsp_can_ring.c
    UserDrivers/BSP/bsp_can.c
    UserDrivers/BSP/bsp_uart.c
    UserDrivers/DrEmpower/dr_protocol.c
    UserDrivers/DrEmpower/dr_motor.c
    Modules/MotorService/DrEmpower/dr_setup_policy.c
    Modules/MotorService/DrEmpower/dr_motor_service.c
    Modules/JointAdapter/DrEmpower/dr_joint_adapter.c
    Modules/ArmModel/DrEmpower/dr_gravity_backend.c
    Modules/ArmModel/DrEmpower/dr_arm_model.c
    Modules/ArmModel/DrEmpower/dr_model_observer.c
    Modules/ArmControl/DrEmpower/dr_gravity_controller.c
    Modules/ArmControl/DrEmpower/dr_standby_return.c
    Config/Arm/DrEmpower/dr_mechanical_user_config.c
    Config/Arm/DrEmpower/dr_model_config.c
    Config/Arm/DrEmpower/dr_gravity_control_user_config.c
    App/Tasks/Application/DrEmpower/Component/dr_arm_diagnostics_snapshot.c
    App/Tasks/Application/DrEmpower/Component/dr_arm_feedback_gateway.c
    App/Tasks/Application/DrEmpower/dr_arm_task.c
    App/Telemetry/dr_telemetry_format.c
    App/Tasks/Common/telemetry_task.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
    App/Telemetry
    App/Tasks/Application/DrEmpower
    App/Tasks/Application/DrEmpower/Component
    App/Tasks/Common
    Config/App
    Config/Arm/DrEmpower
    UserDrivers/BSP
    UserDrivers/DrEmpower
    Modules/MotorService/DrEmpower
    Modules/JointAdapter/DrEmpower
    Modules/ArmModel/DrEmpower
    Modules/ArmControl/DrEmpower
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wall -Wextra -fstack-usage)
# Keep Debug symbols and the existing generator. Fit the integrated application
# into F103C8's real 64 KiB; HAL/RTOS object libraries retain their prior flags.
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Os>)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
