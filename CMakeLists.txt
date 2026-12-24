cmake_minimum_required(VERSION 3.20)
project(PointSilva VERSION 1.0.0 LANGUAGES C CXX)

# ── Layout ───────────────────────────────────────────────────────────────────
#   PointSilva is two products built from one tree:
#
#   core/    PointSilva Core — the point-cloud architecture: the OOC1 format,
#            the other ICloudSource backends (Potree 1/2, COPC), import from
#            LAS/LAZ/E57 (C++ and Rust), export, append, sidecars. Built as
#            the static library `pointsilva_core` (alias PointSilva::Core):
#            Qt Core only — no VTK, no Qt Widgets — so it can be linked by a
#            command-line tool or a service as well as by the application.
#   studio/  PointSilva Studio — the application: rendering and LOD (VTK),
#            interaction, UI, and the processing that runs on a loaded cloud
#            (selection, filters, classification, registration, statistics).
#            Built as the executable `PointSilvaStudio`, linked against Core.
#
#   The dependency only goes one way: Core sees its own headers and nothing
#   of Studio, so an include across the line fails to compile.
#
#   This file holds what both share: build type, language level, and the
#   third-party packages (found or built once, here).

# Portable runtime archives (CPack), see cmake/Packaging.cmake.
option(OOC_PACKAGE "Enable ready-to-run CPack archives" OFF)
if(OOC_PACKAGE AND UNIX AND NOT APPLE)
    set(QT_DEPLOY_USE_PATCHELF ON)
endif()

# ── Build type ───────────────────────────────────────────────────────────────
#   A viewer of this kind lives or dies on per-point loops (LOD selection, the
#   per-frame merge into one vtkPolyData, the octree build), and an unoptimised
#   build of those is several times slower — enough to turn a smooth drag into a
#   visibly stuttering one. Configuring with no build type at all gives exactly
#   that (empty flags), so default to an optimised one with symbols kept.
#   An explicit -DCMAKE_BUILD_TYPE=... on the command line always wins, and a
#   build directory already configured keeps whatever it was configured with:
#   to change an existing one, re-run cmake with the flag.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    message(STATUS "Build type: Release (default)")
else()
    message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
endif()

# A Debug build is ~5-10x slower on the per-point loops: never time an import
# with one by accident. Kept as a warning, not an error, so Debug stays usable
# for debugging on purpose.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    message(WARNING
        "CMAKE_BUILD_TYPE is Debug (-O0): import and rendering timings from this "
        "build are not representative. For timing, reconfigure with "
        "-DCMAKE_BUILD_TYPE=Release.")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

if(APPLE)
    enable_language(OBJCXX)
endif()
if(WIN32)
    enable_language(RC)   # studio/branding/PointSilvaStudio.rc: the .exe icon
endif()

# ── Qt 6 ────────────────────────────────────────────────────────────────────
include(cmake/Dependencies.cmake)
if(OOC_USING_SUPERBUILD)
    return()
endif()
include(cmake/PsVersion.cmake)
find_package(Qt6 REQUIRED COMPONENTS Core Widgets Concurrent)

# ── VTK 9.6 (Studio only) ─────────────────────────────────────────────────
find_package(VTK 9.0 REQUIRED COMPONENTS
    CommonCore CommonDataModel
    RenderingCore RenderingOpenGL2
    InteractionStyle GUISupportQt
)
# Note: VTK::RenderingPoints (vtkPointGaussianMapper) is NOT required.
# The viewer uses vtkPolyDataMapper + GL_POINTS, which lives in RenderingCore.

# std::async / std::future in CloudReader need a threading runtime (pthread on
# Unix). Qt already pulls it in transitively, but link it explicitly to be safe.
find_package(Threads REQUIRED)

# ── Optional: OpenMP acceleration ────────────────────────────────────────────
#   Used by the octree build and the readers (Core) and by TressDetector
#   (Studio). Each target links OpenMP::OpenMP_CXX itself when
#   OOC_HAVE_OPENMP is set.
option(OOC_ENABLE_OPENMP "Enable OpenMP acceleration for OOC build" ON)
set(OOC_HAVE_OPENMP FALSE)
if(OOC_ENABLE_OPENMP)
    if(APPLE)
        # Apple Clang ships without OpenMP; wire up Homebrew's libomp manually.
        # OOC_LIBOMP_PREFIX (environment) selects another copy, e.g. one built
        # for an older macOS than Homebrew's, to package a portable release.
        set(_libomp_prefix "$ENV{OOC_LIBOMP_PREFIX}")
        if(NOT _libomp_prefix)
            execute_process(
                COMMAND brew --prefix libomp
                OUTPUT_VARIABLE _libomp_prefix
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET
            )
        endif()
        if(_libomp_prefix)
            set(OpenMP_C_FLAGS   "-Xpreprocessor -fopenmp -I${_libomp_prefix}/include")
            set(OpenMP_CXX_FLAGS "-Xpreprocessor -fopenmp -I${_libomp_prefix}/include")
            set(OpenMP_C_LIB_NAMES   omp)
            set(OpenMP_CXX_LIB_NAMES omp)
            set(OpenMP_omp_LIBRARY "${_libomp_prefix}/lib/libomp.dylib")
        endif()
    endif()

    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        # buildNode uses task/taskwait, which require MSVC's LLVM runtime.
        # Replace cached /openmp flags from earlier configurations as well.
        set(OpenMP_CXX_FLAGS "-openmp:llvm" CACHE STRING
            "CXX compiler flags for OpenMP parallelization" FORCE)
    endif()

    find_package(OpenMP QUIET)
    if(OpenMP_CXX_FOUND)
        message(STATUS "OpenMP support: YES")
        set(OOC_HAVE_OPENMP TRUE)
    else()
        message(STATUS "OpenMP support: NO  (OpenMP not found; using single-thread fallback)")
    endif()
else()
    message(STATUS "OpenMP support: OFF (using single-thread fallback)")
endif()

# ── Optional: COPC / LAZ via laz-perf (Core) ──────────────────────────────
# COPC (https://copc.io) is LAZ 1.4 carrying its own octree hierarchy, so it can
# be viewed in place with no import step. Reading one node means decoding one
# LAZ chunk, which needs a chunk-level decompressor: PDAL does not expose one
# (its lazperf copy is private), so laz-perf is used directly.
# Prefer a system-installed LAZPERF; fall back to the bundled submodule.
# If the submodule is missing: git submodule update --init --recursive
find_package(LAZPERF QUIET)
if(LAZPERF_FOUND)
    set(OOC_COPC_LIB LAZPERF::lazperf)
    message(STATUS "COPC support: YES (system laz-perf)")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/laz-perf/cpp/CMakeLists.txt")
    message(STATUS "COPC support: YES (building laz-perf from submodule)")
    set(WITH_TESTS      OFF CACHE BOOL "" FORCE)   # its tests download a fixture
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE) # static: no runtime dep to ship
    add_subdirectory(external/laz-perf EXCLUDE_FROM_ALL)
    set(OOC_COPC_LIB lazperf)
else()
    set(OOC_COPC_LIB "")
    message(STATUS "COPC support: NO  (run: git submodule update --init --recursive)")
endif()

# ── Optional: E57 support (Core) ──────────────────────────────────────────
# Prefer a system-installed libE57Format; fall back to the bundled submodule.
# If the submodule is missing: git submodule update --init --recursive
find_package(E57Format QUIET)
if(NOT E57Format_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/libE57Format/CMakeLists.txt")
    message(STATUS "E57 support:  building from submodule (external/libE57Format)")
    set(E57_BUILD_TEST    OFF CACHE BOOL "" FORCE)
    set(E57_BUILD_SHARED  OFF CACHE BOOL "" FORCE)
    add_subdirectory(external/libE57Format EXCLUDE_FROM_ALL)
    set(E57Format_FOUND TRUE)
endif()
if(E57Format_FOUND)
    message(STATUS "E57 support:  YES")
else()
    message(STATUS "E57 support:  NO  (run: git submodule update --init --recursive)")
endif()

# ── Optional: LAZ support via PDAL (Core) ─────────────────────────────────
# Install PDAL: https://pdal.io  (or: apt install libpdal-dev)
# NOTE: PDAL loads the entire file into RAM; use direct LAS reader for large .las
find_package(PDAL QUIET)
if(PDAL_FOUND)
    message(STATUS "PDAL support: YES (LAZ enabled)")
else()
    message(STATUS "PDAL support: NO  (install PDAL to enable .laz reading)")
endif()

# ── The two halves ───────────────────────────────────────────────────────────
add_subdirectory(core)
add_subdirectory(studio)

if(OOC_PACKAGE)
    include(cmake/Packaging.cmake)
endif()

# ── Tests ────────────────────────────────────────────────────────────────────
#   ctest --test-dir <build>
option(OOC_BUILD_TESTS "Build the C++ unit tests" ON)
if(OOC_BUILD_TESTS)
    enable_testing()
    add_executable(test_cloud_analysis
        tests/test_cloud_analysis.cpp
        studio/processing/CloudAnalysis.cpp)
    target_include_directories(test_cloud_analysis PRIVATE studio/processing)
    target_link_libraries(test_cloud_analysis PRIVATE PointSilva::Core)
    # The test relies on assert(): keep it active in Release builds too.
    target_compile_options(test_cloud_analysis PRIVATE -UNDEBUG)
    add_test(NAME cloud_analysis COMMAND test_cloud_analysis)
endif()
