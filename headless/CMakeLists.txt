# Headless build of the engine-sim simulation core for Linux (incl. Raspberry Pi).
#
# Builds only the physics + audio synthesis + script compiler, without the
# delta-studio/DirectX front end, Discord, or video capture. Boost and
# flex/bison are NOT required: piranha's Boost.Filesystem usage is replaced
# with a std::filesystem shim and the parser sources are pre-generated in
# ./generated (regenerate with ./regenerate_parser.sh).
#
#   cmake -S headless -B build-headless -DCMAKE_BUILD_TYPE=Release
#   cmake --build build-headless -j4
#
# Outputs:
#   libenginesim.so    C API (include/engine_sim_api.h), for Python/ctypes
#   engine-sim-bench   real-time benchmark / WAV renderer

cmake_minimum_required(VERSION 3.13)
project(engine-sim-headless CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif ()

option(ES_NATIVE "Optimize for the build machine's CPU (-mcpu/-march=native)" ON)
option(ES_FAST_MATH "Allow float reassociation so the convolution loop vectorizes" ON)

if (ES_NATIVE)
    if (CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        add_compile_options(-mcpu=native)
    else ()
        add_compile_options(-march=native)
    endif ()
endif ()

get_filename_component(ES_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/.. ABSOLUTE)
set(SUB ${ES_ROOT}/dependencies/submodules)

find_package(Threads REQUIRED)

add_compile_options(-include ${CMAKE_CURRENT_SOURCE_DIR}/shim/msvc_compat.h)

# Members named like their type (e.g. `Piston *Piston;`) are accepted by MSVC;
# GCC >= 14 rejects them unless this diagnostic is disabled.
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag(-Wno-changes-meaning ES_HAS_WNO_CHANGES_MEANING)
if (ES_HAS_WNO_CHANGES_MEANING)
    add_compile_options(-Wno-changes-meaning)
endif ()

# --------------------------------------------------------------------------
# simple-2d-constraint-solver
file(GLOB SCS_SOURCES ${SUB}/simple-2d-constraint-solver/src/*.cpp)
add_library(es-scs STATIC ${SCS_SOURCES})

# --------------------------------------------------------------------------
# piranha (script language)
set(PIRANHA ${SUB}/piranha)

# piranha's headers use MSVC-only constructs (explicit specializations at
# class scope). Apply a small portability patch to the submodule once.
set(PIRANHA_PATCH ${CMAKE_CURRENT_SOURCE_DIR}/patches/piranha-gcc.patch)
find_package(Git QUIET)
if (GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} apply --reverse --check ${PIRANHA_PATCH}
        WORKING_DIRECTORY ${PIRANHA} RESULT_VARIABLE PATCH_ALREADY_APPLIED
        OUTPUT_QUIET ERROR_QUIET)
    if (NOT PATCH_ALREADY_APPLIED EQUAL 0)
        execute_process(
            COMMAND ${GIT_EXECUTABLE} apply ${PIRANHA_PATCH}
            WORKING_DIRECTORY ${PIRANHA} RESULT_VARIABLE PATCH_RESULT)
        if (NOT PATCH_RESULT EQUAL 0)
            message(FATAL_ERROR "Failed to apply ${PIRANHA_PATCH} to ${PIRANHA}")
        endif ()
        message(STATUS "Applied piranha GCC portability patch")
    endif ()
else ()
    message(WARNING "git not found; make sure ${PIRANHA_PATCH} is applied to ${PIRANHA}")
endif ()
file(GLOB PIRANHA_SOURCES ${PIRANHA}/src/*.cpp)
list(FILTER PIRANHA_SOURCES EXCLUDE REGEX ".*/src/path\\.cpp$")
add_library(es-piranha STATIC
    ${PIRANHA_SOURCES}
    ${CMAKE_CURRENT_SOURCE_DIR}/shim/piranha_path_std.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/generated/parser.auto.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/generated/scanner.auto.cpp)
target_include_directories(es-piranha PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/generated
    ${PIRANHA}/dependencies/libraries/flex/include
    ${PIRANHA}/include
    ${SUB})
# Generated flex/bison code and old piranha code trigger many harmless warnings.
target_compile_options(es-piranha PRIVATE -w)

# --------------------------------------------------------------------------
# engine-sim core + script interpreter
set(CORE_SOURCES
    audio_buffer camshaft crankshaft combustion_chamber connecting_rod
    convolution_filter cylinder_bank cylinder_head delay_filter derivative_filter
    direct_throttle_linkage dynamometer engine exhaust_system feedback_comb_filter
    filter fuel function gas_system gaussian_filter governor ignition_module
    impulse_response intake jitter_filter leveling_filter low_pass_filter part
    piston piston_engine_simulator simulator standard_valvetrain starter_motor
    synthesizer throttle transmission utilities valvetrain vehicle
    vehicle_drag_constraint vtec_valvetrain)
list(TRANSFORM CORE_SOURCES PREPEND ${ES_ROOT}/src/)
list(TRANSFORM CORE_SOURCES APPEND .cpp)

file(GLOB SCRIPT_SOURCES ${ES_ROOT}/scripting/src/*.cpp)

add_library(enginesim SHARED
    ${CORE_SOURCES}
    ${SCRIPT_SOURCES}
    src/engine_sim_api.cpp
    src/wav_loader.cpp)
target_include_directories(enginesim PUBLIC include PRIVATE ${SUB})
target_compile_definitions(enginesim PRIVATE ATG_ENGINE_SIM_PIRANHA_ENABLED)
target_link_libraries(enginesim PRIVATE es-scs es-piranha Threads::Threads)

if (ES_FAST_MATH)
    # Only the DSP files: reassociation lets GCC vectorize the FIR loop.
    set_source_files_properties(
        ${ES_ROOT}/src/convolution_filter.cpp
        PROPERTIES COMPILE_OPTIONS "-ffast-math")
endif ()

# --------------------------------------------------------------------------
add_executable(engine-sim-bench bench/bench.cpp)
target_link_libraries(engine-sim-bench PRIVATE enginesim Threads::Threads)
set_target_properties(engine-sim-bench PROPERTIES BUILD_RPATH "$<TARGET_FILE_DIR:enginesim>")
