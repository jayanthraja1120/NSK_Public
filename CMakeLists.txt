cmake_minimum_required(VERSION 3.10)
project(MotorControl CXX)

# Use pkg-config to find libethercat
find_package(PkgConfig REQUIRED)
pkg_check_modules(ETHERCAT REQUIRED libethercat)

# Add include directories
include_directories(
    ${CMAKE_SOURCE_DIR}/include
    ${ETHERCAT_INCLUDE_DIRS}
)

# Source files
set(SOURCES
    src/main.cpp
    src/ethercat_interface.cpp
    src/servo_control.cpp
    src/pid_controller.cpp
    src/log_utils.cpp
)

# Executable
add_executable(motor_control ${SOURCES})

# Link libraries
target_link_libraries(motor_control
    ${ETHERCAT_LIBRARIES}
    m
)

# Compiler flags from pkg-config
target_compile_options(motor_control PUBLIC ${ETHERCAT_CFLAGS_OTHER})

