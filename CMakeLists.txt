cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Host-side unit tests.  The firmware is cross-compiled with the ARM toolchain
# set up below, which cannot produce a runnable host binary, so the test build
# has to branch off before any of that is configured.  This only builds test/,
# never the firmware image:
#
#   cmake --preset HostTests && cmake --build --preset HostTests
#   ctest --preset HostTests
#
# Host tests require Boost headers (Boost.Intrusive).
option(TNC_BUILD_TESTS "Build the host-side unit tests instead of the firmware" OFF)
if(TNC_BUILD_TESTS)
    project(tnc4-firmware-tests LANGUAGES CXX)
    enable_testing()
    add_subdirectory(test)
    return()
endif()

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "RelWithDebInfo")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME tnc4-firmware)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable CMake support for ASM and C languages
enable_language(C ASM CXX)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(cmake/tnc)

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
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    BOOST_DISABLE_ASSERTS
    $<$<CONFIG:Debug>:KISS_LOGGING>
    $<$<CONFIG:Debug>:KISS_LOG_LEVEL=1>
    $<$<CONFIG:Release>:NDEBUG>
)

target_compile_options(stm32cubemx INTERFACE
    -fdata-sections -ffunction-sections -fsigned-char -fsingle-precision-constant -fno-inline-functions -ffast-math
    -fstack-usage --param=large-stack-frame=128 --param=large-stack-frame-growth=50 -fstrict-aliasing --specs=nano.specs
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    # Add user defined libraries
    tnc
)
