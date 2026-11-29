cmake_minimum_required(VERSION 3.22)
project(SelfCtrlMujocoReference C)
get_filename_component(SELF_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
add_library(gravity_reference SHARED
    gravity_bridge.c
    "${SELF_ROOT}/App/Telemetry/dr_telemetry_format.c"
    "${SELF_ROOT}/Modules/ArmModel/DrEmpower/dr_gravity_backend.c"
    "${SELF_ROOT}/Modules/JointAdapter/DrEmpower/dr_joint_adapter.c"
    "${SELF_ROOT}/Config/Arm/DrEmpower/dr_model_config.c"
    "${SELF_ROOT}/Config/Arm/DrEmpower/dr_mechanical_user_config.c")
target_compile_features(gravity_reference PRIVATE c_std_11)
target_compile_definitions(gravity_reference PRIVATE SELF_CTRL_MODEL_OBSERVER=1
    SELF_CTRL_GRAVITY_OUTPUT=1 SELF_CTRL_STANDBY_RETURN=1)
target_include_directories(gravity_reference PRIVATE
    "${SELF_ROOT}/App"
    "${SELF_ROOT}/App/Telemetry" "${SELF_ROOT}/App/Tasks/Application/DrEmpower/Component"
    "${SELF_ROOT}/Modules/MotorService/DrEmpower" "${SELF_ROOT}/Modules/ArmControl/DrEmpower"
    "${SELF_ROOT}/UserDrivers/BSP" "${SELF_ROOT}/Tests/Host/fakes"
    "${SELF_ROOT}/Modules/ArmModel/DrEmpower"
    "${SELF_ROOT}/Modules/JointAdapter/DrEmpower"
    "${SELF_ROOT}/Config/Arm/DrEmpower" "${SELF_ROOT}/Config/App"
    "${SELF_ROOT}/UserDrivers/DrEmpower")
include("${SELF_ROOT}/cmake/self_ctrl_model_alignment.cmake")
self_ctrl_model_alignment(gravity_reference "${SELF_ROOT}")
if(MSVC)
    target_compile_options(gravity_reference PRIVATE /W4 /WX)
else()
    target_compile_options(gravity_reference PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(gravity_reference PRIVATE m)
endif()
set(ARTIFACT "${SELF_ROOT}/build/_agent_artifacts/mujoco_viewer")
add_library(teach_reference SHARED teach_bridge.c "${SELF_ROOT}/Modules/ArmControl/DrEmpower/dr_teach_stream.c")
target_include_directories(teach_reference PRIVATE "${SELF_ROOT}/Modules/ArmControl/DrEmpower")
if(MSVC)
    target_compile_options(teach_reference PRIVATE /W4 /WX)
else()
    target_compile_options(teach_reference PRIVATE -Wall -Wextra -Werror)
endif()
set_target_properties(teach_reference PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${ARTIFACT}"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${ARTIFACT}" LIBRARY_OUTPUT_DIRECTORY "${ARTIFACT}")
set_target_properties(gravity_reference PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${ARTIFACT}" RUNTIME_OUTPUT_DIRECTORY_DEBUG "${ARTIFACT}"
    LIBRARY_OUTPUT_DIRECTORY "${ARTIFACT}")

get_target_property(reference_sources gravity_reference SOURCES)
get_target_property(reference_includes gravity_reference INCLUDE_DIRECTORIES)
add_library(static_reference SHARED ${reference_sources})
target_include_directories(static_reference PRIVATE ${reference_includes})
target_compile_features(static_reference PRIVATE c_std_11)
target_compile_definitions(static_reference PRIVATE SELF_CTRL_MODEL_OBSERVER=1 SELF_CTRL_STANDBY_RETURN=1 SELF_CTRL_STATIC_CALIBRATION=1)
if(MSVC)
    target_compile_options(static_reference PRIVATE /W4 /WX)
else()
    target_compile_options(static_reference PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(static_reference PRIVATE m)
endif()
set_target_properties(static_reference PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${ARTIFACT}"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${ARTIFACT}" LIBRARY_OUTPUT_DIRECTORY "${ARTIFACT}")
