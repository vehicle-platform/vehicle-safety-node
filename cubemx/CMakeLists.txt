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
set(CMAKE_PROJECT_NAME safety-node)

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

# T77: the generated Src/sysmem.c (a working newlib _sbrk, not editable: no USER CODE block) is
# dropped from the target and User/sbrk_fail.c (an _sbrk that always fails, invariant 5) is built
# instead. This survives a CubeMX regeneration, which rewrites only cmake/stm32cubemx.
get_target_property(SAFETY_NODE_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
list(FILTER SAFETY_NODE_SOURCES EXCLUDE REGEX "Src/sysmem\\.c$")
set_property(TARGET ${CMAKE_PROJECT_NAME} PROPERTY SOURCES ${SAFETY_NODE_SOURCES})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    User/boot_checks.c
    User/can_port_g4.c
    User/sbrk_fail.c
)

# T13 hal/can: FDCAN1 internal-loopback bring-up test (User/can_selftest.c, main.c USER CODE 2).
# Off by default; configure with -DSAFETY_FDCAN_LOOPBACK_TEST=ON (tests/bench/fdcan_loopback.md).
option(SAFETY_FDCAN_LOOPBACK_TEST "Run the FDCAN1 internal-loopback self-test at boot" OFF)
if(SAFETY_FDCAN_LOOPBACK_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/can_selftest.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SAFETY_FDCAN_LOOPBACK_TEST)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    User
    ../src
    # Generated platform-bus constants (PLATFORM_BITRATE); the submodule is pinned by the repo
    ../external/vehicle-defs/gen/c/safety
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
