cmake_minimum_required(VERSION 3.20)
project(OocViewer LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

if(APPLE)
    enable_language(OBJCXX)
endif()

# ── Qt 6 ────────────────────────────────────────────────────────────────────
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
    DensityMap.cpp
    CloudReader.cpp
    InteractorStyle.cpp
    LodManager.cpp
    LassoSelector.cpp
    LassoOverlay.cpp
    PlaneSelector.cpp
    NeighborSearch.cpp
    PointMask.cpp
    NoiseFilter.cpp
    TressDetector.cpp
    MainWindow.cpp
)

# ── Optional: ONNX Runtime (KPConv AI semantic classification) ────────────────
find_path(ONNXRUNTIME_INCLUDE_DIR
    NAMES onnxruntime_cxx_api.h
    HINTS
        /opt/homebrew/include/onnxruntime
        /opt/homebrew/Cellar/onnxruntime/1.26.0_1/include/onnxruntime
        /usr/local/include/onnxruntime
    PATH_SUFFIXES onnxruntime
)
find_library(ONNXRUNTIME_LIBRARY
    NAMES onnxruntime
    HINTS /opt/homebrew/lib /usr/local/lib
)
if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    message(STATUS "ONNX Runtime: YES  (${ONNXRUNTIME_LIBRARY})")
    list(APPEND SOURCES KPConvClassifier.cpp)
else()
    message(STATUS "ONNX Runtime: NO   (install via: brew install onnxruntime)")
endif()

if(APPLE)
    list(APPEND SOURCES MacTrackpad.mm)
endif()

add_executable(OocViewer ${SOURCES})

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

message(STATUS "")
message(STATUS "  Formats supported:")
message(STATUS "    .las  : always (direct reader, no extra deps)")
if(E57Format_FOUND)
message(STATUS "    .e57  : YES")
else()
message(STATUS "    .e57  : NO  (libE57Format not found)")
endif()
if(PDAL_FOUND)
message(STATUS "    .laz  : YES")
else()
message(STATUS "    .laz  : NO  (PDAL not found)")
endif()
message(STATUS "")
