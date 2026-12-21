cmake_minimum_required(VERSION 3.20)
project(OocViewer LANGUAGES C CXX)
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

# ── Qt 6 ────────────────────────────────────────────────────────────────────
include(cmake/Dependencies.cmake)
if(OOC_USING_SUPERBUILD)
    return()
endif()
find_package(Qt6 REQUIRED COMPONENTS Core Widgets Concurrent)

# ── VTK 9.6 ─────────────────────────────────────────────────────────────────
find_package(VTK 9.0 REQUIRED COMPONENTS
    CommonCore CommonDataModel
    RenderingCore RenderingOpenGL2
    InteractionStyle GUISupportQt
)
# Note: VTK::RenderingPoints (vtkPointGaussianMapper) is NOT required.
# The viewer uses vtkPolyDataMapper + GL_POINTS, which lives in RenderingCore.

set(SOURCES
    main.cpp
    OocCloud.cpp
    Potree1Cloud.cpp
    Potree2Cloud.cpp
    CloudSourceFactory.cpp
    CloudBenchmark.cpp
    FileMapping.cpp
    DensityMap.cpp
    CloudReader.cpp
    CloudWriter.cpp
    SourceExport.cpp
    SourceExportDialog.cpp
    E57Metadata.cpp
    AttrColoring.cpp
    SourceState.cpp
    SourceCombo.cpp
    ViewGizmo.cpp
    InteractorStyle.cpp
    LodManager.cpp
    Registration.cpp
    AlignDialog.cpp
    LassoSelector.cpp
    LassoOverlay.cpp
    PlaneSelector.cpp
    NeighborSearch.cpp
    PointMask.cpp
    CloudStats.cpp
    CloudAnalysis.cpp
    BuildMetrics.cpp
    SpillWriter.cpp
    RustImporter.cpp
    FlowProgressDialog.cpp
    NoiseFilter.cpp
    TressDetector.cpp
    MainWindow.cpp
)

# ── Optional: ONNX Runtime (KPConv AI semantic classification) ────────────────
find_path(ONNXRUNTIME_INCLUDE_DIR
    NAMES onnxruntime_cxx_api.h
    HINTS
        $ENV{ONNXRUNTIME_ROOT}/include
        /opt/homebrew/include/onnxruntime
        /opt/homebrew/Cellar/onnxruntime/1.26.0_1/include/onnxruntime
        /usr/local/include/onnxruntime
        /usr/include/onnxruntime
        /opt/onnxruntime/include
    PATH_SUFFIXES onnxruntime
)
find_library(ONNXRUNTIME_LIBRARY
    NAMES onnxruntime
    HINTS
        $ENV{ONNXRUNTIME_ROOT}/lib
        /opt/homebrew/lib
        /usr/local/lib
        /usr/lib
        /usr/lib/x86_64-linux-gnu
        /opt/onnxruntime/lib
)
if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    message(STATUS "ONNX Runtime: YES  (${ONNXRUNTIME_LIBRARY})")
    list(APPEND SOURCES KPConvClassifier.cpp)
else()
    if(APPLE)
        message(STATUS "ONNX Runtime: NO   (install via: brew install onnxruntime)")
        message(STATUS "               or set -DONNXRUNTIME_ROOT=/path/to/onnxruntime")
    elseif(UNIX AND NOT APPLE)
        message(STATUS "ONNX Runtime: NO   (install via: sudo apt-get install libonnxruntime-dev)")
        message(STATUS "               or set -DONNXRUNTIME_ROOT=/path/to/onnxruntime")
    elseif(WIN32)
        message(STATUS "ONNX Runtime: NO   (or set -DONNXRUNTIME_ROOT=/path/to/onnxruntime)")
    endif()
endif()

# ── Optional: COPC backend via laz-perf ──────────────────────────────────────
# COPC (https://copc.io) is LAZ 1.4 carrying its own octree hierarchy, so it can
# be viewed in place with no import step. Reading one node means decoding one
# LAZ chunk, which needs a chunk-level decompressor: PDAL does not expose one
# (its lazperf copy is private), so laz-perf is used directly.
# Prefer a system-installed LAZPERF; fall back to the bundled submodule.
# If the submodule is missing: git submodule update --init --recursive
find_package(LAZPERF QUIET)
if(LAZPERF_FOUND)
    set(_copc_lib LAZPERF::lazperf)
    message(STATUS "COPC support: YES (system laz-perf)")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/laz-perf/cpp/CMakeLists.txt")
    message(STATUS "COPC support: YES (building laz-perf from submodule)")
    set(WITH_TESTS      OFF CACHE BOOL "" FORCE)   # its tests download a fixture
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE) # static: no runtime dep to ship
    add_subdirectory(external/laz-perf EXCLUDE_FROM_ALL)
    set(_copc_lib lazperf)
else()
    set(_copc_lib "")
    message(STATUS "COPC support: NO  (run: git submodule update --init --recursive)")
endif()

if(_copc_lib)
    list(APPEND SOURCES CopcCloud.cpp)
endif()

if(APPLE)
    list(APPEND SOURCES MacTrackpad.mm MacApp.mm)
endif()

add_executable(OocViewer ${SOURCES})

# ── macOS: keep the linker and its libLTO in step ────────────────────────────
#   On macOS the link is driven by the SYSTEM linker (/usr/bin/ld), but a
#   non-Apple Clang — Homebrew LLVM, which is what this project is usually
#   built with — hands it ITS OWN libLTO.dylib through -lto_library. ld loads
#   that library as soon as any input carries LLVM bitcode (some Homebrew
#   dylibs do), and a libLTO newer than the system linker can then abort the
#   link outright, with no reference to the offending file:
#
#       LLVM ERROR: Unsupported stack probing method
#       clang++: error: unable to execute command: Abort trap: 6
#
#   Nothing here is built with LTO, so the fix is simply to let the system
#   linker use the system libLTO. Applied only when one is actually found, so
#   a machine without Xcode / the Command Line Tools is left as it was, and
#   only for a non-Apple Clang — Apple's own already pairs them correctly.
if(APPLE AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    execute_process(
        COMMAND xcode-select -p
        OUTPUT_VARIABLE _xcode_dev_dir
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    find_file(OOC_SYSTEM_LIBLTO libLTO.dylib
        HINTS
            "${_xcode_dev_dir}/usr/lib"
            "${_xcode_dev_dir}/Toolchains/XcodeDefault.xctoolchain/usr/lib"
            /Library/Developer/CommandLineTools/usr/lib
            /Applications/Xcode.app/Contents/Developer/Toolchains/XcodeDefault.xctoolchain/usr/lib
        NO_DEFAULT_PATH
    )
    mark_as_advanced(OOC_SYSTEM_LIBLTO)
    if(OOC_SYSTEM_LIBLTO)
        message(STATUS "Link: system libLTO (${OOC_SYSTEM_LIBLTO})")
        target_link_options(OocViewer PRIVATE "LINKER:-lto_library,${OOC_SYSTEM_LIBLTO}")
    else()
        message(STATUS "Link: system libLTO not found; using the compiler's own")
    endif()
endif()

if(_copc_lib)
    target_link_libraries(OocViewer PRIVATE ${_copc_lib})
    target_include_directories(OocViewer PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/external/laz-perf/cpp")
    target_compile_definitions(OocViewer PRIVATE HAVE_COPC)
endif()

target_include_directories(OocViewer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# std::async / std::future in CloudReader need a threading runtime (pthread on
# Unix). Qt already pulls it in transitively, but link it explicitly to be safe.
find_package(Threads REQUIRED)

target_link_libraries(OocViewer PRIVATE
    Qt6::Core Qt6::Widgets Qt6::Concurrent
    ${VTK_LIBRARIES}
    Threads::Threads
)

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    target_include_directories(OocViewer PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(OocViewer PRIVATE ${ONNXRUNTIME_LIBRARY})
    target_compile_definitions(OocViewer PRIVATE HAVE_ONNXRUNTIME)
endif()
vtk_module_autoinit(TARGETS OocViewer MODULES ${VTK_LIBRARIES})

# ── Optional: OpenMP acceleration for OOC build ─────────────────────────────
option(OOC_ENABLE_OPENMP "Enable OpenMP acceleration for OOC build" ON)
if(OOC_ENABLE_OPENMP)
    if(APPLE)
        # Apple Clang ships without OpenMP; wire up Homebrew's libomp manually.
        execute_process(
            COMMAND brew --prefix libomp
            OUTPUT_VARIABLE _libomp_prefix
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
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
        target_link_libraries(OocViewer PRIVATE OpenMP::OpenMP_CXX)
    else()
        message(STATUS "OpenMP support: NO  (OpenMP not found; using single-thread fallback)")
    endif()
else()
    message(STATUS "OpenMP support: OFF (using single-thread fallback)")
endif()

# ── Optional: E57 support ────────────────────────────────────────────────────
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
    target_link_libraries(OocViewer PRIVATE E57Format)
    target_compile_definitions(OocViewer PRIVATE HAVE_E57)
else()
    message(STATUS "E57 support:  NO  (run: git submodule update --init --recursive)")
endif()

# ── Optional: LAZ support via PDAL ───────────────────────────────────────────
# Install PDAL: https://pdal.io  (or: apt install libpdal-dev)
# NOTE: PDAL loads the entire file into RAM; use direct LAS reader for large .las
find_package(PDAL QUIET)
if(PDAL_FOUND)
    message(STATUS "PDAL support: YES (LAZ enabled)")
    target_link_libraries(OocViewer PRIVATE ${PDAL_LIBRARIES})
    target_include_directories(OocViewer PRIVATE ${PDAL_INCLUDE_DIRS})
    target_compile_definitions(OocViewer PRIVATE HAVE_PDAL)
else()
    message(STATUS "PDAL support: NO  (install PDAL to enable .laz reading)")
endif()

# ── Optional: memory-safe Rust importer (LAS / E57 → OOC1) ───────────────────
# rust/ooc_import re-implements the LAS and E57 readers and the OOC1 v3 writer
# (in-memory and streaming octree build) in Rust, behind a small C ABI. It is
# built by cargo as a static library and linked in; RustImporter.cpp is the
# C++ side. At run time it is the default for .las/.e57 and can be switched
# off with OOC_IMPORTER=cpp or --importer cpp; LAZ always uses the C++ path.
option(OOC_RUST_IMPORTER "Build the memory-safe Rust LAS/E57 importer" ON)
set(_rust_importer FALSE)
if(OOC_RUST_IMPORTER)
    find_program(CARGO_EXECUTABLE cargo HINTS "$ENV{HOME}/.cargo/bin" /opt/homebrew/bin /usr/local/bin)
    if(CARGO_EXECUTABLE)
        set(_rs_dir        "${CMAKE_CURRENT_SOURCE_DIR}/rust/ooc_import")
        set(_rs_target_dir "${CMAKE_BINARY_DIR}/rust-target")
        if(CMAKE_BUILD_TYPE STREQUAL "Debug")
            set(_rs_profile debug)
            set(_rs_flags "")
        else()
            set(_rs_profile release)
            set(_rs_flags "--release")
        endif()
        if(MSVC)
            set(_rs_lib "${_rs_target_dir}/${_rs_profile}/ooc_import.lib")
        else()
            set(_rs_lib "${_rs_target_dir}/${_rs_profile}/libooc_import.a")
        endif()
        set(_rs_env "CARGO_TARGET_DIR=${_rs_target_dir}")
        if(APPLE AND CMAKE_OSX_DEPLOYMENT_TARGET)
            list(APPEND _rs_env "MACOSX_DEPLOYMENT_TARGET=${CMAKE_OSX_DEPLOYMENT_TARGET}")
        endif()
        file(GLOB_RECURSE _rs_sources CONFIGURE_DEPENDS "${_rs_dir}/src/*.rs")
        add_custom_command(
            OUTPUT  "${_rs_lib}"
            COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS ${_rs_env}
                    "${CARGO_EXECUTABLE}" build ${_rs_flags} --lib
                    --manifest-path "${_rs_dir}/Cargo.toml"
            DEPENDS ${_rs_sources} "${_rs_dir}/Cargo.toml" "${_rs_dir}/Cargo.lock"
            COMMENT "Building the Rust importer (cargo ${_rs_profile})"
            USES_TERMINAL
            VERBATIM)
        add_custom_target(ooc_import_rs DEPENDS "${_rs_lib}")
        add_dependencies(OocViewer ooc_import_rs)
        target_include_directories(OocViewer PRIVATE "${_rs_dir}/include")
        target_link_libraries(OocViewer PRIVATE "${_rs_lib}")
        if(APPLE)
            target_link_libraries(OocViewer PRIVATE iconv)
        elseif(WIN32)
            target_link_libraries(OocViewer PRIVATE ws2_32 userenv ntdll bcrypt advapi32)
        else()
            target_link_libraries(OocViewer PRIVATE dl m)
        endif()
        target_compile_definitions(OocViewer PRIVATE HAVE_RUST_IMPORTER)
        set(_rust_importer TRUE)
        message(STATUS "Rust importer: YES (${CARGO_EXECUTABLE}, ${_rs_profile})")
    else()
        message(STATUS "Rust importer: NO  (cargo not found — https://rustup.rs)")
    endif()
else()
    message(STATUS "Rust importer: OFF")
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    include(cmake/DeployMsvc.cmake)
endif()

message(STATUS "")
if(OOC_PACKAGE)
    include(cmake/Packaging.cmake)
endif()
message(STATUS "  Formats supported (import / export):")
message(STATUS "    .las  : YES / YES  (direct reader, no extra deps; lossless)")
if(_rust_importer)
message(STATUS "    .las/.e57 import: Rust importer by default (OOC_IMPORTER=cpp for C++)")
endif()
if(E57Format_FOUND)
message(STATUS "    .e57  : YES / YES  (lossless: scans, poses, images, XML)")
else()
message(STATUS "    .e57  : NO  / NO   (libE57Format not found)")
endif()
if(_copc_lib)
message(STATUS "    .laz  : YES / YES  (laz-perf; lossless raw records)")
elseif(PDAL_FOUND)
message(STATUS "    .laz  : YES / NO   (PDAL fallback — GEOMETRY ONLY, no attributes)")
message(STATUS "            build laz-perf to import .laz losslessly:")
message(STATUS "            git submodule update --init --recursive")
else()
message(STATUS "    .laz  : NO  / NO   (neither laz-perf nor PDAL found)")
endif()
if(_copc_lib)
message(STATUS "    .copc.laz : YES — opened in place, no import")
else()
message(STATUS "    .copc.laz : NO  (laz-perf not found)")
endif()
message(STATUS "")
