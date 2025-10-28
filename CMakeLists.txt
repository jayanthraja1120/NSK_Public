cmake_minimum_required(VERSION 3.10)
project(CSP_Xenomai_EtherCAT CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use pkg-config to find IgH EtherCAT
find_package(PkgConfig REQUIRED)
pkg_check_modules(ETHERCAT REQUIRED libethercat)

# Detect Xenomai installation and query compile/link flags
find_program(XENO_CONFIG_EXECUTABLE xeno-config REQUIRED)

if (NOT XENO_CONFIG_EXECUTABLE)
    message(FATAL_ERROR "xeno-config not found. Please install Xenomai and ensure it's in PATH.")
endif()

execute_process(
    COMMAND ${XENO_CONFIG_EXECUTABLE} --skin=alchemy --cflags
    OUTPUT_VARIABLE XENO_CFLAGS
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
execute_process(
    COMMAND ${XENO_CONFIG_EXECUTABLE} --skin=alchemy --ldflags
    OUTPUT_VARIABLE XENO_LDFLAGS
    OUTPUT_STRIP_TRAILING_WHITESPACE
)

# Create executable
add_executable(csp_xenomai
    csp_xenomai.cpp
)

# Apply include directories
target_include_directories(csp_xenomai PUBLIC
    ${ETHERCAT_INCLUDE_DIRS}
)

# Apply compile options from both EtherCAT and Xenomai
target_compile_options(csp_xenomai PUBLIC
    ${ETHERCAT_CFLAGS_OTHER}
    ${XENO_CFLAGS}
)

# Link against EtherCAT + Xenomai libraries
target_link_libraries(csp_xenomai PUBLIC
    ${ETHERCAT_LIBRARIES}
    m pthread rt
    ${XENO_LDFLAGS}
)
