cmake_minimum_required(VERSION 3.16)

project(
    LunarLanderPhysics
    VERSION 0.1.0
    DESCRIPTION "Low-level C++ physics core for a 3D 6DOF lunar lander simulation"
    LANGUAGES CXX
)

option(LUNAR_BUILD_TESTS "Build the C++ smoke tests" ON)
option(LUNAR_BUILD_PYTHON "Build the Python bindings with pybind11" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
foreach(CONFIG_TYPE Debug Release RelWithDebInfo MinSizeRel)
    string(TOUPPER "${CONFIG_TYPE}" CONFIG_TYPE_UPPER)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CONFIG_TYPE_UPPER} "${CMAKE_BINARY_DIR}/bin")
endforeach()

set(
    LUNAR_CORE_SOURCES
    control/AttitudeController.cpp
    control/GimbalController.cpp
    control/LandingAutopilot.cpp
    control/ReferenceTrajectoryGuidance.cpp
    control/RcsPulseModulator.cpp
    control/RcsTorqueAllocator.cpp
    control/ReferenceTrajectory.cpp
    control/TrajectoryTracker.cpp
    math/QuinticPolynomial.cpp
    physics/Dynamics.cpp
    physics/rocket/Engine.cpp
    physics/Environment.cpp
    physics/ForceTorque.cpp
    physics/Integrator.cpp
    physics/rocket/Lander.cpp
    physics/rocket/LanderGeometry.cpp
    physics/rocket/LandingLegContact.cpp
    physics/rocket/LandingChecker.cpp
    physics/surface/LunarTerrain.cpp
    physics/rocket/RcsSystem.cpp
    physics/rocket/RcsThruster.cpp
    scenarios/LandingSiteFrame.cpp
    scenarios/AutoPdiTrajectoryPlanner.cpp
    scenarios/NearOrbitalDescent.cpp
    scenarios/PdiReferenceTrajectory.cpp
    simulation/DustEmissionModel.cpp
    simulation/RealtimeSimulation.cpp
    simulation/VisualTelemetry.cpp
    vehicle/DefaultLander.cpp
    vehicle/LanderGeometrySpec.cpp
    vehicle/LanderGeometryPrimitives.cpp
    world/GeometryMesh.cpp
)

add_library(lunar_core STATIC ${LUNAR_CORE_SOURCES})
target_include_directories(lunar_core PUBLIC "${PROJECT_SOURCE_DIR}")
target_compile_features(lunar_core PUBLIC cxx_std_17)
set_target_properties(lunar_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

function(lunar_apply_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

lunar_apply_warnings(lunar_core)

if(LUNAR_BUILD_TESTS)
    enable_testing()

    function(lunar_add_test target_name source_file)
        add_executable(${target_name} ${source_file})
        target_link_libraries(${target_name} PRIVATE lunar_core)
        lunar_apply_warnings(${target_name})
        add_test(NAME ${target_name} COMMAND ${target_name})
    endfunction()

    lunar_add_test(math_tests tests/math_tests.cpp)
    lunar_add_test(core_smoke_tests tests/core_smoke_tests.cpp)
endif()

if(LUNAR_BUILD_PYTHON)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG QUIET)

    if(NOT pybind11_FOUND)
        execute_process(
            COMMAND "${Python3_EXECUTABLE}" -m pybind11 --cmakedir
            OUTPUT_VARIABLE LUNAR_PYBIND11_CMAKE_DIR
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )

        if(LUNAR_PYBIND11_CMAKE_DIR)
            set(pybind11_DIR "${LUNAR_PYBIND11_CMAKE_DIR}")
            find_package(pybind11 CONFIG QUIET)
        endif()
    endif()

    if(NOT pybind11_FOUND)
        message(FATAL_ERROR "pybind11 was not found. Install it with: python3 -m pip install pybind11")
    endif()

    pybind11_add_module(_lunar_lander bindings/PyLunarModule.cpp)
    target_link_libraries(_lunar_lander PRIVATE lunar_core)
    lunar_apply_warnings(_lunar_lander)

    set_target_properties(
        _lunar_lander
        PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python"
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python"
            ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python"
    )
endif()
