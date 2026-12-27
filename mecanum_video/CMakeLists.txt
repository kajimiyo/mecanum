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
set(CMAKE_PROJECT_NAME mecanum_video)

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
file(GLOB_RECURSE PROJECT_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/API/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/CONTROL/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/CAPTURE/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/LOG/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/VISION/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/VIT/Src/*.c"
)

file(GLOB_RECURSE PROJECT_HEADERS CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/API/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Src/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/CONTROL/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/CAPTURE/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/LOG/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/VISION/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/VIT/Inc/*.h"
)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        ${PROJECT_SOURCES}
        ${PROJECT_HEADERS}
        Middlewares/ST/ARM/DSP/Inc/arm_math.h
)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/STM32H743XX_FLASH.ld")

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
        # Add user defined include paths
        Application/API/Inc
        Application/API/Src
        Application/Task
        Application/Task/VISION/Inc
        Application/Task/VISION/Src
        Application/Task/CONTROL/Inc
        Application/Task/CAPTURE/Inc
        Application/Task/CAPTURE/Src
        Application/Task/LOG/Inc
        Application/Task/LOG/Src
        Application/Task/VIT/Inc
        Application/Task/VIT/Src
        Application/BSP/Inc
        Application/BSP/Src
        Hardware/Inc
        Hardware/Src
        Middlewares/ST/ARM/DSP/Inc
)

# Bench-only build. Regular builds retain line-loss braking.
option(TRACK_LINE_LOSS_TEST "Wheels raised only: continue straight on line loss" OFF)
if(TRACK_LINE_LOSS_TEST)
    message(WARNING "Bench firmware: line-loss braking disabled. Keep wheels raised.")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TRACK_LINE_LOSS_TEST=1)
endif()

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    ${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM4lf_math.a
    # Add user defined libraries
)
