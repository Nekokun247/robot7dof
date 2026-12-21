cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Restore pinned CubeMX vendor sources from the repository archives.
# No download is required; extracted libraries are not tracked.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Include/core_cm4.h")
    file(ARCHIVE_EXTRACT INPUT "${CMAKE_CURRENT_SOURCE_DIR}/vendor/cmsis.zip"
         DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}")
endif()
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Inc/stm32g4xx_hal.h")
    file(ARCHIVE_EXTRACT INPUT "${CMAKE_CURRENT_SOURCE_DIR}/vendor/hal.zip"
         DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}")
endif()
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/tasks.c")
    file(ARCHIVE_EXTRACT INPUT "${CMAKE_CURRENT_SOURCE_DIR}/vendor/freertos.zip"
         DESTINATION "${CMAKE_CURRENT_SOURCE_DIR}")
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
set(CMAKE_PROJECT_NAME Robot_CANopen)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_compile_options("-ffile-prefix-map=${CMAKE_SOURCE_DIR}=.")
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/App/Src/*.c)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${APP_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/App/Inc
)

# Add project symbols (macros)
set(CO_HOLD_NODE "0" CACHE STRING "0: read-only; 1..6: isolated CSP Hold bench node")
if(NOT CO_HOLD_NODE MATCHES "^[0-6]$")
    message(FATAL_ERROR "CO_HOLD_NODE must be 0..6")
endif()
set(CO_MOTION_TEST "0" CACHE STRING "1: allow fixed T05 CSP excursion on selected bench node")
if(NOT CO_MOTION_TEST MATCHES "^[01]$" OR (CO_MOTION_TEST STREQUAL "1" AND CO_HOLD_NODE STREQUAL "0"))
    message(FATAL_ERROR "CO_MOTION_TEST must be 0 or 1; 1 requires CO_HOLD_NODE=1..6")
endif()
set(CO_GROUP_BENCH "0" CACHE STRING "0 off, 1 six-drive hold, 2 fixed bench move, 3 commissioned HOME")
if(NOT CO_GROUP_BENCH MATCHES "^[0123]$")
    message(FATAL_ERROR "Invalid CO_GROUP_BENCH")
endif()
set(CO_HOME_MASK "63" CACHE STRING "HOME build axis mask, bit 0 = J1")
if(NOT CO_HOME_MASK MATCHES "^([1-9]|[1-5][0-9]|6[0-3])$")
    message(FATAL_ERROR "CO_HOME_MASK must be a decimal mask from 1 to 63")
endif()
set(CO_PP_V_PER_RPM "10" CACHE STRING "X42S 6081 increments per motor RPM (0 inhibits local HOME)")
set(CO_PP_A_PER_RPM_S "1" CACHE STRING "X42S 6083/6084 increments per motor RPM/s (0 inhibits local HOME)")
foreach(unit IN ITEMS CO_PP_V_PER_RPM CO_PP_A_PER_RPM_S)
    if(NOT "${${unit}}" MATCHES "^(0|[1-9][0-9]*)$" OR ${unit} GREATER 1000000)
        message(FATAL_ERROR "Invalid ${unit}")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ${unit}=${${unit}})
endforeach()
option(CO_LOCAL_HOME "Boot hold and physical START for the six-axis HOME build" OFF)
if(CO_LOCAL_HOME AND (NOT CO_GROUP_BENCH STREQUAL "3" OR NOT CO_HOME_MASK STREQUAL "63"))
    message(FATAL_ERROR "CO_LOCAL_HOME requires CO_GROUP_BENCH=3 and CO_HOME_MASK=63")
endif()
option(CO_ROS2 "ROS 2 RobotLink UART on top of local CANopen HOME" OFF)
if(CO_ROS2 AND NOT CO_LOCAL_HOME)
    message(FATAL_ERROR "CO_ROS2 requires CO_LOCAL_HOME")
endif()
option(CO_PDO_PROBE "T10 disabled-drive PDO probe" OFF)
option(CO_TRAJ_RX "Legacy trajectory receiver in RAM only" OFF)
option(CO_TRAJ_SHADOW "T12 trajectory shadow on disabled-drive PDO probe" OFF)
option(CO_HOME_WIRE "T20 disabled PDO and homing SDO timing" OFF)
option(CO_FEEDBACK_WINDOW "T22 raw quiet diagnostic window" OFF)
if(CO_FEEDBACK_WINDOW AND NOT CO_HOME_WIRE)
    message(FATAL_ERROR "T22 requires CO_HOME_WIRE=ON")
endif()
option(CO_HOME_AUDIT "T14, T15, T15A, T16, T18 and T19 read-only installed drive homing inventory" OFF)
option(CO_FEEDBACK_AUDIT "T21 exclusive PRE-OP feedback acquisition" OFF)
if(CO_FEEDBACK_AUDIT AND NOT CO_HOME_AUDIT)
    message(FATAL_ERROR "T21 requires CO_HOME_AUDIT=ON")
endif()
if(CO_HOME_WIRE AND (NOT CO_PDO_PROBE OR CO_TRAJ_SHADOW OR CO_HOME_AUDIT OR NOT CO_MOTION_TEST STREQUAL "0"))
    message(FATAL_ERROR "T20 requires exclusive disabled PDO probe")
endif()
if(CO_HOME_AUDIT AND (CO_PDO_PROBE OR CO_TRAJ_RX OR NOT CO_GROUP_BENCH STREQUAL "0" OR NOT CO_HOLD_NODE STREQUAL "0"))
    message(FATAL_ERROR "T14, T15, T15A, T16 and T18 require exclusive read-only build")
endif()
option(CO_CSP_MODEL "T13 synthetic reference model, no actuation" OFF)
if(CO_CSP_MODEL AND NOT CO_TRAJ_SHADOW)
    message(FATAL_ERROR "T13 requires CO_TRAJ_SHADOW=ON")
endif()
if(CO_TRAJ_SHADOW AND NOT CO_PDO_PROBE)
    message(FATAL_ERROR "T12 shadow requires CO_PDO_PROBE=ON")
endif()
if(NOT CO_GROUP_BENCH STREQUAL "0" AND (CO_PDO_PROBE OR CO_TRAJ_RX OR NOT CO_HOLD_NODE STREQUAL "0"))
    message(FATAL_ERROR "T11 requires an exclusive build")
endif()
if((CO_PDO_PROBE AND CO_TRAJ_RX) OR ((CO_PDO_PROBE OR CO_TRAJ_RX) AND NOT CO_HOLD_NODE STREQUAL "0"))
    message(FATAL_ERROR "Select only one of T10, trajectory RX or bench HOLD")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    CO_GROUP_BENCH=${CO_GROUP_BENCH}
    CO_ROS2=$<BOOL:${CO_ROS2}>
    CO_LOCAL_HOME=$<BOOL:${CO_LOCAL_HOME}>
    CO_HOME_MASK=${CO_HOME_MASK}
    CO_PDO_PROBE=$<BOOL:${CO_PDO_PROBE}>
    CO_TRAJ_RX=$<BOOL:${CO_TRAJ_RX}>
    CO_TRAJ_SHADOW=$<BOOL:${CO_TRAJ_SHADOW}>
    CO_CSP_MODEL=$<BOOL:${CO_CSP_MODEL}>
    CO_HOME_AUDIT=$<BOOL:${CO_HOME_AUDIT}>
    CO_HOME_WIRE=$<BOOL:${CO_HOME_WIRE}>
    CO_FEEDBACK_WINDOW=$<BOOL:${CO_FEEDBACK_WINDOW}>
    CO_FEEDBACK_AUDIT=$<BOOL:${CO_FEEDBACK_AUDIT}>
    CO_MOTION_TEST=${CO_MOTION_TEST}
    CO_HOLD_NODE=${CO_HOLD_NODE}
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
