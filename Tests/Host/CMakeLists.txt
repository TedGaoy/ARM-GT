cmake_minimum_required(VERSION 3.22)
project(SelfCtrlHostTests LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()
add_executable(bsp_uart_dma_test bsp_uart_dma_test.c ../../UserDrivers/BSP/bsp_uart.c)
target_include_directories(bsp_uart_dma_test PRIVATE uart_fakes ../../UserDrivers/BSP ../../Config/App)
target_compile_definitions(bsp_uart_dma_test PRIVATE SELF_CTRL_GRAVITY_OUTPUT=1 SELF_CTRL_STANDBY_RETURN=1 SELF_CTRL_MODEL_OBSERVER=1)
if(MSVC)
    target_compile_options(bsp_uart_dma_test PRIVATE /W4 /WX)
else()
    target_compile_options(bsp_uart_dma_test PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME bsp_uart_dma_test COMMAND bsp_uart_dma_test)
add_executable(dr_teach_stream_test dr_teach_stream_test.c ../../Modules/ArmControl/DrEmpower/dr_teach_stream.c)
target_include_directories(dr_teach_stream_test PRIVATE ../../Modules/ArmControl/DrEmpower)
if(MSVC)
    target_compile_options(dr_teach_stream_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_teach_stream_test PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME dr_teach_stream_test COMMAND dr_teach_stream_test)
add_executable(dr_gravity_controller_test dr_gravity_controller_test.c
    ../../Modules/ArmControl/DrEmpower/dr_gravity_controller.c)
target_include_directories(dr_gravity_controller_test PRIVATE ../../App ../../Modules/ArmControl/DrEmpower)
if(MSVC)
    target_compile_options(dr_gravity_controller_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_gravity_controller_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_gravity_controller_test PRIVATE m)
endif()
add_test(NAME dr_gravity_controller_test COMMAND dr_gravity_controller_test)

add_executable(dr_model_observer_test dr_model_observer_test.c
    ../../Modules/ArmModel/DrEmpower/dr_model_observer.c
    ../../Modules/ArmModel/DrEmpower/dr_arm_model.c
    ../../Modules/ArmModel/DrEmpower/dr_gravity_backend.c
    ../../Modules/JointAdapter/DrEmpower/dr_joint_adapter.c
    ../../Config/Arm/DrEmpower/dr_model_config.c
    ../../Config/Arm/DrEmpower/dr_mechanical_user_config.c
    ../../App/Telemetry/dr_telemetry_format.c)
target_include_directories(dr_model_observer_test PRIVATE fakes ../../App ../../Config/App
    ../../Config/Arm/DrEmpower ../../Modules/ArmModel/DrEmpower ../../Modules/JointAdapter/DrEmpower
    ../../Modules/ArmControl/DrEmpower ../../Modules/MotorService/DrEmpower ../../UserDrivers/BSP
    ../../App/Telemetry ../../App/Tasks/Application/DrEmpower/Component)
target_compile_definitions(dr_model_observer_test PRIVATE SELF_CTRL_MODEL_OBSERVER=1 SELF_CTRL_STANDBY_RETURN=1)
include(../../cmake/self_ctrl_model_alignment.cmake)
self_ctrl_model_alignment(dr_model_observer_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
if(MSVC)
    target_compile_options(dr_model_observer_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_model_observer_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_model_observer_test PRIVATE m)
endif()
add_test(NAME dr_model_observer_test COMMAND dr_model_observer_test)
add_executable(dr_gravity_runtime_test dr_gravity_runtime_test.c
    ../../App/Tasks/Application/DrEmpower/Component/dr_teach_runtime.c
    ../../Modules/ArmControl/DrEmpower/dr_teach_stream.c
    ../../App/Tasks/Application/DrEmpower/Component/dr_gravity_runtime.c
    ../../Modules/ArmControl/DrEmpower/dr_gravity_controller.c
    ../../Modules/ArmModel/DrEmpower/dr_model_observer.c
    ../../Modules/ArmModel/DrEmpower/dr_arm_model.c
    ../../Modules/ArmModel/DrEmpower/dr_gravity_backend.c
    ../../Modules/JointAdapter/DrEmpower/dr_joint_adapter.c
    ../../Modules/MotorService/DrEmpower/dr_motor_service.c
    ../../Modules/MotorService/DrEmpower/dr_setup_policy.c
    ../../UserDrivers/DrEmpower/dr_motor.c
    ../../UserDrivers/DrEmpower/dr_protocol.c
    ../../Config/Arm/DrEmpower/dr_model_config.c
    ../../Config/Arm/DrEmpower/dr_mechanical_user_config.c
    ../../Config/Arm/DrEmpower/dr_gravity_control_user_config.c
    ../../App/Telemetry/dr_telemetry_format.c)
get_target_property(gravity_test_includes dr_model_observer_test INCLUDE_DIRECTORIES)
target_include_directories(dr_gravity_runtime_test PRIVATE ${gravity_test_includes} ../../UserDrivers/DrEmpower)
target_compile_definitions(dr_gravity_runtime_test PRIVATE SELF_CTRL_GRAVITY_OUTPUT=1
    SELF_CTRL_MODEL_OBSERVER=1 SELF_CTRL_STANDBY_RETURN=1)
self_ctrl_model_alignment(dr_gravity_runtime_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
include(../../cmake/self_ctrl_standby_pose.cmake)
self_ctrl_standby_pose(dr_gravity_runtime_test "${CMAKE_CURRENT_SOURCE_DIR}/../.." REQUIRE_CURRENT)
if(MSVC)
    target_compile_options(dr_gravity_runtime_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_gravity_runtime_test PRIVATE -Wall -Wextra -Werror -Os)
    target_link_libraries(dr_gravity_runtime_test PRIVATE m)
endif()
set(gravity_cases enter exit feedback model busy partial failure number cancel timeout wrap encoding wait format
    damping stop_busy preload_exit model_number busoff identity gain_transform teach_position teach_runtime teach_start_gate)
set(gravity_index 0)
foreach(gravity_case IN LISTS gravity_cases)
    add_test(NAME dr_gravity_${gravity_case} COMMAND dr_gravity_runtime_test ${gravity_index})
    math(EXPR gravity_index "${gravity_index}+1")
endforeach()
find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(NAME pose_tools COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_pose_tools.py)
add_test(NAME static_gravity_analysis COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_static_gravity_analysis.py)
if(WIN32)
    add_test(NAME serial_logger COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_serial_logger.py)
endif()

add_executable(self_ctrl_host_tests
    self_ctrl_host_tests.c
    ../../UserDrivers/BSP/bsp_can_ring.c
    ../../UserDrivers/DrEmpower/dr_protocol.c
    ../../UserDrivers/DrEmpower/dr_motor.c
    ../../Modules/MotorService/DrEmpower/dr_setup_policy.c
    ../../Modules/MotorService/DrEmpower/dr_motor_service.c
    ../../Modules/JointAdapter/DrEmpower/dr_joint_adapter.c
    ../../Modules/ArmModel/DrEmpower/dr_gravity_backend.c
    ../../Modules/ArmModel/DrEmpower/dr_arm_model.c
    ../../Config/Arm/DrEmpower/dr_model_config.c
    dr_urdf_gravity_test.c
    ../../Modules/ArmControl/DrEmpower/dr_gravity_controller.c
    ../../App/Telemetry/dr_telemetry_format.c
)
target_include_directories(self_ctrl_host_tests PRIVATE
    fakes
    ../../App
    ../../App/Telemetry
    ../../App/Tasks/Application/DrEmpower/Component
    ../../Config/App
    ../../Config/Arm/DrEmpower
    ../../UserDrivers/BSP
    ../../UserDrivers/DrEmpower
    ../../Modules/MotorService/DrEmpower
    ../../Modules/JointAdapter/DrEmpower
    ../../Modules/ArmModel/DrEmpower
    ../../Modules/ArmControl/DrEmpower
)
if(MSVC)
    target_compile_options(self_ctrl_host_tests PRIVATE /W4 /WX)
else()
    target_compile_options(self_ctrl_host_tests PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(self_ctrl_host_tests PRIVATE m)
endif()
add_test(NAME self_ctrl_host_tests COMMAND self_ctrl_host_tests)

get_target_property(capture_test_sources self_ctrl_host_tests SOURCES)
get_target_property(capture_test_includes self_ctrl_host_tests INCLUDE_DIRECTORIES)
add_executable(self_ctrl_capture_tests ${capture_test_sources})
target_include_directories(self_ctrl_capture_tests PRIVATE ${capture_test_includes})
target_compile_definitions(self_ctrl_capture_tests PRIVATE SELF_CTRL_POSE_CAPTURE=1)
if(MSVC)
    target_compile_options(self_ctrl_capture_tests PRIVATE /W4 /WX)
else()
    target_compile_options(self_ctrl_capture_tests PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(self_ctrl_capture_tests PRIVATE m)
endif()
add_test(NAME self_ctrl_capture_tests COMMAND self_ctrl_capture_tests)

include(../../cmake/self_ctrl_standby_pose.cmake)
add_executable(dr_standby_return_test dr_standby_return_test.c
    ../../Modules/ArmControl/DrEmpower/dr_standby_return.c)
target_include_directories(dr_standby_return_test PRIVATE ../../App ../../Modules/ArmControl/DrEmpower ../../Config/Arm/DrEmpower)
self_ctrl_standby_pose(dr_standby_return_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
if(MSVC)
    target_compile_options(dr_standby_return_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_standby_return_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_standby_return_test PRIVATE m)
endif()
add_test(NAME dr_standby_return_test COMMAND dr_standby_return_test)

add_executable(dr_standby_speed_guard_test dr_standby_return_test.c
    ../../Modules/ArmControl/DrEmpower/dr_standby_return.c)
target_include_directories(dr_standby_speed_guard_test PRIVATE ../../App
    ../../Modules/ArmControl/DrEmpower ../../Config/Arm/DrEmpower)
self_ctrl_standby_pose(dr_standby_speed_guard_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
target_compile_definitions(dr_standby_speed_guard_test PRIVATE DR_STANDBY_SPEED_ABORT_ENABLED=1)
if(MSVC)
    target_compile_options(dr_standby_speed_guard_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_standby_speed_guard_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_standby_speed_guard_test PRIVATE m)
endif()
add_test(NAME dr_standby_speed_guard_test COMMAND dr_standby_speed_guard_test)

add_executable(dr_standby_executor_test dr_standby_executor_test.c
    ../../App/Telemetry/dr_telemetry_format.c
    ../../App/Tasks/Application/DrEmpower/Component/dr_standby_executor.c
    ../../Modules/ArmControl/DrEmpower/dr_standby_return.c
    ../../Modules/MotorService/DrEmpower/dr_motor_service.c
    ../../Modules/MotorService/DrEmpower/dr_setup_policy.c
    ../../UserDrivers/DrEmpower/dr_motor.c
    ../../UserDrivers/DrEmpower/dr_protocol.c)
target_include_directories(dr_standby_executor_test PRIVATE fakes ../../App ../../Config/App
    ../../Config/Arm/DrEmpower ../../App/Telemetry ../../App/Tasks/Application/DrEmpower/Component ../../UserDrivers/BSP
    ../../UserDrivers/DrEmpower ../../Modules/MotorService/DrEmpower ../../Modules/ArmControl/DrEmpower)
self_ctrl_standby_pose(dr_standby_executor_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
target_compile_definitions(dr_standby_executor_test PRIVATE SELF_CTRL_STANDBY_RETURN=1)
set(reference_file "${CMAKE_CURRENT_SOURCE_DIR}/../../Docs/DR/Calibration/reference_pose_2026-11-15.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${reference_file}")
file(READ "${reference_file}" reference_pose)
foreach(index RANGE 0 5)
    string(JSON reference_angle GET "${reference_pose}" joints ${index} native_angle_deg)
    list(APPEND reference_angles "((float)(${reference_angle}))")
endforeach()
list(JOIN reference_angles "," reference_angle_list)
target_compile_definitions(dr_standby_executor_test PRIVATE "REFERENCE_ANGLES=${reference_angle_list}")
if(MSVC)
    target_compile_options(dr_standby_executor_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_standby_executor_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_standby_executor_test PRIVATE m)
endif()
add_test(NAME dr_standby_executor_test COMMAND dr_standby_executor_test)
set(j12_cases apply runtime_enabled already_applied readback_mismatch write_rejected wire_failure read_timeout nonfinite outside_range restore_missing no_echo busy readback_timeout config_disabled j2_failure)
set(j12_index 0)
foreach(j12_case IN LISTS j12_cases)
    add_test(NAME dr_j12_range_${j12_case} COMMAND dr_standby_executor_test j12 ${j12_index})
    math(EXPR j12_index "${j12_index}+1")
endforeach()
set(range_cases disabled config intersection timeout nonfinite empty bounded_return invalid_flag wrong_reply no_echo no_quiet restore_missing late_untagged no_echo_return no_echo_disabled)
set(range_index 0)
foreach(range_case IN LISTS range_cases)
    add_test(NAME dr_j6_range_${range_case} COMMAND dr_standby_executor_test ${range_index})
    math(EXPR range_index "${range_index}+1")
endforeach()

get_target_property(probe_test_sources dr_standby_executor_test SOURCES)
get_target_property(probe_test_includes dr_standby_executor_test INCLUDE_DIRECTORIES)
get_target_property(probe_test_definitions dr_standby_executor_test COMPILE_DEFINITIONS)
add_executable(dr_direction_probe_test ${probe_test_sources})
target_include_directories(dr_direction_probe_test PRIVATE ${probe_test_includes} ../../App/Telemetry)
target_compile_definitions(dr_direction_probe_test PRIVATE ${probe_test_definitions} SELF_CTRL_DIRECTION_PROBE=1)
if(MSVC)
    target_compile_options(dr_direction_probe_test PRIVATE /W4 /WX)
else()
    target_compile_options(dr_direction_probe_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(dr_direction_probe_test PRIVATE m)
endif()
add_test(NAME dr_direction_probe_test COMMAND dr_direction_probe_test)
add_test(NAME dr_direction_probe_bounded_no_echo COMMAND dr_direction_probe_test 13)

add_executable(dr_static_calibration_test dr_static_calibration_test.c
    ../../Modules/ArmControl/DrEmpower/dr_static_calibration.c)
target_include_directories(dr_static_calibration_test PRIVATE ../../Modules/ArmControl/DrEmpower ../../Config/Arm/DrEmpower)
add_executable(dr_static_collection_test ${probe_test_sources}
    ../../Modules/ArmControl/DrEmpower/dr_static_calibration.c)
target_include_directories(dr_static_collection_test PRIVATE ${probe_test_includes} ${gravity_test_includes})
target_compile_definitions(dr_static_collection_test PRIVATE ${probe_test_definitions}
    SELF_CTRL_STATIC_CALIBRATION=1 SELF_CTRL_MODEL_OBSERVER=1)
self_ctrl_model_alignment(dr_static_collection_test "${CMAKE_CURRENT_SOURCE_DIR}/../..")
foreach(static_target dr_static_calibration_test dr_static_collection_test)
    if(MSVC)
        target_compile_options(${static_target} PRIVATE /W4 /WX)
    else()
        target_compile_options(${static_target} PRIVATE -Wall -Wextra -Werror)
        target_link_libraries(${static_target} PRIVATE m)
    endif()
endforeach()
add_test(NAME dr_static_calibration_test COMMAND dr_static_calibration_test)
add_test(NAME dr_static_collection_complete COMMAND dr_static_collection_test static 0)
add_test(NAME dr_static_collection_info_timeout COMMAND dr_static_collection_test static 1)
add_test(NAME dr_static_collection_info_invalid COMMAND dr_static_collection_test static 2)
add_test(NAME dr_static_collection_latched_failure COMMAND dr_static_collection_test static 3)
add_test(NAME dr_static_collection_interrupted_sample COMMAND dr_static_collection_test static 4)

add_executable(bsp_can_pair_test bsp_can_pair_test.c
    ../../UserDrivers/BSP/bsp_can.c ../../UserDrivers/BSP/bsp_can_ring.c)
target_include_directories(bsp_can_pair_test PRIVATE fakes ../../UserDrivers/BSP ../../Config/App ../../Config/Arm/DrEmpower)
if(MSVC)
    target_compile_options(bsp_can_pair_test PRIVATE /W4 /WX)
else()
    target_compile_options(bsp_can_pair_test PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME bsp_can_pair_test COMMAND bsp_can_pair_test)
