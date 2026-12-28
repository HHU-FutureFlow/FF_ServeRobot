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
set(CMAKE_PROJECT_NAME FF_ServeRobot)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Application/chassis/chassis.h
        Application/chassis/chassis.c
        Application/cmd/cmd.h
        Application/cmd/cmd.c
        Application/delta/delta.h
        Application/delta/delta.c
        Application/hit/hit.h
        Application/hit/hit.c
        Application/robot.h
        Application/robot.c
        Application/msg.h
        Application/parameter.h
        Modules/algorithm/pid/pid.h
        Modules/algorithm/pid/pid.c
        Modules/algorithm/filter/filter.h
        Modules/algorithm/filter/filter.c
        Modules/algorithm/kinematics/kinematics.h
        Modules/algorithm/kinematics/kinematics.c
        Modules/motor/dji_motor/dji_3508.h
        Modules/motor/dji_motor/dji_3508.c
        Modules/msg_center/msg_center.h
        Modules/msg_center/msg_center.c
        Modules/daemon/daemon.h
        Modules/daemon/daemon.c
        Modules/input/input.h
        Modules/input/input.c
        Bsp/can/bsp_can.h
        Bsp/can/bsp_can.c
        Bsp/usart/bsp_usart.h
        Bsp/usart/bsp_usart.c
        Bsp/dwt/bsp_dwt.c
        Bsp/dwt/bsp_dwt.h
        Bsp/bsp_init.c
        Bsp/bsp_init.h
        Bsp/rs485/bsp_rs485.c
        Bsp/rs485/bsp_rs485.h
        Modules/algorithm/crc/crc.c
        Modules/algorithm/crc/crc.h
        Modules/motor/unitree_motor/unitree_8010.c
        Modules/motor/unitree_motor/unitree_8010.h
        Bsp/log/bsp_log.c
        Bsp/log/bsp_log.h
        Modules/algorithm/ramp/ramp.c
        Modules/algorithm/ramp/ramp.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Application
    Application
    Application/chassis
    Application/cmd
    Application/delta
    Application/hit

    # Modules
    Modules/algorithm/crc
    Modules/algorithm/filter
    Modules/algorithm/kinematics
    Modules/algorithm/pid
    Modules/algorithm/ramp
    Modules/daemon
    Modules/input
    Modules/motor/dji_motor
    Modules/motor/unitree_motor
    Modules/msg_center

    # Board support
    Bsp
    Bsp/can
    Bsp/dwt
    Bsp/log
    Bsp/rs485
    Bsp/usart
)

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
