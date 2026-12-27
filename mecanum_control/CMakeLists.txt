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
set(CMAKE_PROJECT_NAME mecanum_control)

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
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/INS/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/mecanum/Src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/Control/Src/*.c"
)

file(GLOB_RECURSE PROJECT_HEADERS CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/API/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/INS/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/mecanum/Inc/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Application/Task/Control/Inc/*.h"
)
# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        ${PROJECT_SOURCES}
        ${PROJECT_HEADERS}
        Hardware/Src/HC05.c
        Hardware/Inc/HC05.h
        Hardware/Src/BUZZER.c
        Hardware/Inc/BUZZER.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Build the CMSIS-DSP matrix functions with the same Cortex-M0+ flags as the firmware.
set(CMSIS_DSP_MATRIX_DIR Drivers/CMSIS/DSP/Source/MatrixFunctions)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_add_f32.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_init_f32.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_inverse_f32.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_inverse_f64.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_mult_f32.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_sub_f32.c
    ${CMSIS_DSP_MATRIX_DIR}/arm_mat_trans_f32.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined include paths
        Application/API/Inc
        Application/API/Src
        Application/Task
        Application/Task/INS/Inc
        Application/Task/INS/Src
        Application/Task/mecanum/Inc
        Application/Task/mecanum/Src
        Application/Task/Control/Inc
        Application/Task/Control/Src
        Application/BSP/Inc
        Application/BSP/Src
        Hardware/Inc
        Hardware/Src
        Drivers/CMSIS/DSP/Include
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
