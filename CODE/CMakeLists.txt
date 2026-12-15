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
set(CMAKE_PROJECT_NAME dog_wj)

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
target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx)

# Replace the generated heap implementation, which assumes RAM and MSP share a bank.
set_source_files_properties(Src/sysmem.c PROPERTIES HEADER_FILE_ONLY TRUE)

# CubeMX puts its script in the toolchain's flags. Select a single script here
# so that regenerating that toolchain file needs no follow-up edit.
string(REPLACE " -T \"${CMAKE_SOURCE_DIR}/STM32H723XG_FLASH.ld\"" ""
    CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS}")
set(S01_LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/USER/Linker/stm32h723_s01.ld")
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "LINKER:-T,${S01_LINKER_SCRIPT}"
    "LINKER:-z,noexecstack"
)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${S01_LINKER_SCRIPT}")

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    USER/BSP/system/reset.s
    USER/BSP/system/system.c
    USER/BSP/system/sysmem.c
    USER/BSP/dwt/dwt.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    USER/BSP/system
    USER/BSP/dwt
)

# Both HAL and the CMSIS system source must see the board frequency.
target_compile_definitions(stm32cubemx INTERFACE HSE_VALUE=24000000UL)

option(S01_SELF_TEST "Build the S01 on-target acceptance test" OFF)
if(S01_SELF_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE USER/Tests/s01/s01_test.c)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE USER/Tests/s01)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE S01_SELF_TEST)
endif()

include(cmake/g1.cmake)
include(cmake/g2.cmake)
include(cmake/g3.cmake)
add_subdirectory(USER/Component/control_core)
target_compile_definitions(dw_control_core PRIVATE STM32H723xx HSE_VALUE=24000000UL)
target_link_libraries(${PROJECT_NAME} dw_control_core)
target_sources(${PROJECT_NAME} PRIVATE USER/APP/control/app_control.c)
target_include_directories(${PROJECT_NAME} PRIVATE USER/APP/control)
