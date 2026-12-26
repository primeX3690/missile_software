cmake_minimum_required(VERSION 3.20)
project(Hybrid6DOFSimulator CXX C)

find_package(Eigen3 REQUIRED)
include_directories(SYSTEM ${EIGEN3_INCLUDE_DIR})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Optimization & strict MISRA-style zero-warning flags for 5kHz real-time loop
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-O3 -march=native -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
elseif(MSVC)
    add_compile_options(/O2 /arch:AVX2 /W4)
endif()

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/drivers_c)

# --- Rust Subsystem Integration via Cargo ---
find_program(CARGO_EXECUTABLE cargo REQUIRED)

set(RUST_TARGET_DIR ${CMAKE_CURRENT_SOURCE_DIR}/target)
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CARGO_BUILD_ARGS "")
    set(RUST_LIB_PATH ${RUST_TARGET_DIR}/debug/libgnc_rust.a)
else()
    set(CARGO_BUILD_ARGS "--release")
    set(RUST_LIB_PATH ${RUST_TARGET_DIR}/release/libgnc_rust.a)
endif()

add_custom_target(
    gnc_rust_target
    ALL
    COMMAND ${CARGO_EXECUTABLE} build ${CARGO_BUILD_ARGS}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Building Rust GNC memory-safe subsystem..."
)

# Shared core library (excludes main.cpp)
set(CORE_CPP_SOURCES
    src/physics/eom_solver.cpp
    src/physics/atmosphere_1976.cpp
    src/physics/wind_turbulence.cpp
    src/physics/sensor_actuator_models.cpp
    src/aerodynamics/aero_lookup.cpp
    src/aerodynamics/fin_efficiency.cpp
    src/network/udp_telemetry.cpp
    src/safety/fts_geofence.cpp
    src/telemetry/flight_blackbox.cpp
)

set(C_SOURCES
    drivers_c/dma_transfer.c
    drivers_c/imu_spi_driver.c
    drivers_c/pwm_actuator.c
    drivers_c/watchdog_monitor.c
    drivers_c/hal_comms.c
    drivers_c/flight_recorder.c
)

add_library(aero_gnc_core STATIC ${CORE_CPP_SOURCES} ${C_SOURCES})
add_dependencies(aero_gnc_core gnc_rust_target)

# Main Real-Time Executable
add_executable(hybrid_sim src/main.cpp)
add_dependencies(hybrid_sim gnc_rust_target)
target_link_libraries(hybrid_sim
    PRIVATE
    aero_gnc_core
    ${RUST_LIB_PATH}
    pthread
    m
    dl
)

# Headless SITL & Unit Test Harness Executable
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/sitl_harness.cpp")
    add_executable(sitl_harness tests/sitl_harness.cpp)
    add_dependencies(sitl_harness gnc_rust_target)
    target_link_libraries(sitl_harness
        PRIVATE
        aero_gnc_core
        ${RUST_LIB_PATH}
        pthread
        m
        dl
    )
endif()

# Headless Monte Carlo Robustness Runner (10,000+ randomized runs)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/monte_carlo_runner.cpp")
    add_executable(monte_carlo_runner tests/monte_carlo_runner.cpp)
    add_dependencies(monte_carlo_runner gnc_rust_target)
    target_link_libraries(monte_carlo_runner
        PRIVATE
        aero_gnc_core
        ${RUST_LIB_PATH}
        pthread
        m
        dl
    )
endif()
