# ─────────────────────────────────────────────────────────────────────────────
#  PointSilva Studio — visualisation and processing of point clouds served by
#  PointSilva Core
# ─────────────────────────────────────────────────────────────────────────────
#
#   app/         main (GUI and command-line entry points), MainWindow, macOS
#                integration.
#   ui/          dialogs and widgets (progress, alignment, export, source
#                combo, view gizmo, lasso overlay).
#   render/      LOD selection and drawing (LodManager, VTK), interaction,
#                colour by attribute, per-source view state.
#   processing/  algorithms on a loaded cloud: lasso / plane selection,
#                neighbour search, noise filter, tree detection, KPConv
#                classification, registration (pairs + G-ICP), statistics,
#                density, analysis.
#   benchmark/   the storage benchmark (same workload over every backend).
#
#   Reaches the data only through PointSilva Core (linked below).

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    cmake_minimum_required(VERSION 3.20)
    project(PointSilvaStudio LANGUAGES NONE)
    message(FATAL_ERROR
        "Configure from the repository root, not studio/: cmake -S .. -B ../build")
endif()

set(STUDIO_SOURCES
    app/main.cpp
    app/MainWindow.cpp
    app/PsVersion.cpp
    ui/AboutDialog.cpp
    ui/AlignDialog.cpp
    ui/FlowProgressDialog.cpp
    ui/LassoOverlay.cpp
    ui/LegalDialogs.cpp
    ui/SourceCombo.cpp
    ui/SourceExportDialog.cpp
    ui/SplashArt.cpp
    ui/SplashScreen.cpp
    ui/ThirdPartyComponents.cpp
    ui/ViewGizmo.cpp
    render/AttrColoring.cpp
    render/InteractorStyle.cpp
    render/LodManager.cpp
    render/SourceState.cpp
    processing/CloudAnalysis.cpp
    processing/CloudStats.cpp
    processing/DensityMap.cpp
    processing/LassoSelector.cpp
    processing/NeighborSearch.cpp
    processing/NoiseFilter.cpp
    processing/PlaneSelector.cpp
    processing/Registration.cpp
    processing/TressDetector.cpp
    benchmark/CloudBenchmark.cpp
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
    list(APPEND STUDIO_SOURCES processing/KPConvClassifier.cpp)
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

if(APPLE)
    list(APPEND STUDIO_SOURCES app/MacTrackpad.mm app/MacApp.mm)
endif()

add_executable(PointSilvaStudio ${STUDIO_SOURCES})
ps_add_version_info(PointSilvaStudio)

# ── Branding (optional) ──────────────────────────────────────────────────────
#   Splash / About picture and text font, compiled in as :/branding/… when they
#   are there. Without them SplashArt draws a plain background and uses the
#   system font.
file(GLOB _branding CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/branding/*.png"
    "${CMAKE_CURRENT_SOURCE_DIR}/branding/fonts/*.ttf")
if(_branding)
    qt_add_resources(PointSilvaStudio studio_branding
        PREFIX "/branding" BASE "${CMAKE_CURRENT_SOURCE_DIR}/branding"
        FILES ${_branding})
endif()

# ── Application icon ─────────────────────────────────────────────────────────
#   Window / taskbar / Dock icon at run time (any platform): the PNGs are
#   compiled in as :/branding/icons/pointsilva-<size>.png and main.cpp builds
#   one QIcon from them. On top of that, each platform's file-level icon:
#     Windows  .rc → PointSilvaStudio.ico, shown by Explorer for the .exe
#     macOS    PointSilvaStudio.icns, copied into <app>/Contents/Resources
#     Linux    installed into the hicolor theme + a .desktop file
#              (cmake/Packaging.cmake)
set(PS_ICON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/branding")
file(GLOB _icons CONFIGURE_DEPENDS "${PS_ICON_DIR}/icons/pointsilva-*.png")
qt_add_resources(PointSilvaStudio studio_icons
    PREFIX "/branding" BASE "${PS_ICON_DIR}" FILES ${_icons})
if(WIN32)
    target_sources(PointSilvaStudio PRIVATE "${PS_ICON_DIR}/PointSilvaStudio.rc")
    set_source_files_properties("${PS_ICON_DIR}/PointSilvaStudio.rc" PROPERTIES
        OBJECT_DEPENDS "${PS_ICON_DIR}/PointSilvaStudio.ico")
elseif(APPLE)
    set(PS_MACOS_ICON "${PS_ICON_DIR}/PointSilvaStudio.icns")
    set_source_files_properties("${PS_MACOS_ICON}" PROPERTIES
        MACOSX_PACKAGE_LOCATION Resources)
    target_sources(PointSilvaStudio PRIVATE "${PS_MACOS_ICON}")
    set_target_properties(PointSilvaStudio PROPERTIES
        MACOSX_BUNDLE_ICON_FILE PointSilvaStudio.icns)
endif()

# The executable lands at the top of the build tree (<build>/PointSilvaStudio),
# where the bench scripts and the docs expect it — not in <build>/studio/.
if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
    set_target_properties(PointSilvaStudio PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
endif()

# ── Licences ─────────────────────────────────────────────────────────────────
#   :/legal/LICENSE and :/legal/LICENSING.md, plus the third-party texts in
#   studio/legal (optional: a missing one is reported as not bundled).
qt_add_resources(PointSilvaStudio studio_license
    PREFIX "/legal" BASE "${PROJECT_SOURCE_DIR}"
    FILES "${PROJECT_SOURCE_DIR}/LICENSE" "${PROJECT_SOURCE_DIR}/LICENSING.md")
file(GLOB _legal CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/legal/*.txt"
    "${CMAKE_CURRENT_SOURCE_DIR}/legal/third_party/*.txt")
if(_legal)
    qt_add_resources(PointSilvaStudio studio_legal
        PREFIX "/legal" BASE "${CMAKE_CURRENT_SOURCE_DIR}/legal"
        FILES ${_legal})
endif()

# ── Third-party versions for the About window ────────────────────────────────
#   The libraries that cannot report their own version at run time. Left empty
#   when unknown: the dialog then says so.
set(PS_XERCES_VERSION "")
if(E57Format_FOUND)
    find_package(XercesC QUIET)
    set(PS_XERCES_VERSION "${XercesC_VERSION}")
endif()

set(PS_LAZPERF_VERSION "")
if(LAZPERF_FOUND)
    set(PS_LAZPERF_VERSION "${LAZPERF_VERSION}")
elseif(OOC_COPC_LIB)
    # Submodule: the version it declares and the commit in use, which may be
    # past that release.
    set(_lazperf "${PROJECT_SOURCE_DIR}/external/laz-perf")
    file(STRINGS "${_lazperf}/CMakeLists.txt" _line REGEX "project\\(LAZPERF VERSION")
    if(_line MATCHES "VERSION ([0-9.]+)")
        set(PS_LAZPERF_VERSION "${CMAKE_MATCH_1}")
    endif()
    if(GIT_EXECUTABLE AND EXISTS "${_lazperf}/.git")
        execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse --short=8 HEAD
            WORKING_DIRECTORY "${_lazperf}"
            OUTPUT_VARIABLE _commit OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        if(_commit)
            string(APPEND PS_LAZPERF_VERSION " (${_commit})")
        endif()
    endif()
endif()

set(PS_OPENMP_RUNTIME "")
set(PS_OPENMP_RUNTIME_VERSION "")
if(OOC_HAVE_OPENMP)
    if(MSVC)
        set(PS_OPENMP_RUNTIME msvc)
    elseif(OpenMP_CXX_LIB_NAMES MATCHES "gomp")
        set(PS_OPENMP_RUNTIME gcc)   # part of the compiler, same version
        set(PS_OPENMP_RUNTIME_VERSION "${CMAKE_CXX_COMPILER_VERSION}")
    else()
        set(PS_OPENMP_RUNTIME llvm)
        # Homebrew: …/Cellar/libomp/<version>/lib/libomp.dylib
        get_filename_component(_omp "${OpenMP_omp_LIBRARY}" REALPATH)
        if(_omp MATCHES "/Cellar/[^/]+/([0-9.]+)")
            set(PS_OPENMP_RUNTIME_VERSION "${CMAKE_MATCH_1}")
        endif()
    endif()
endif()
configure_file(ui/PsThirdPartyConfig.h.in "${CMAKE_CURRENT_BINARY_DIR}/PsThirdPartyConfig.h" @ONLY)
if(PDAL_FOUND)
    # Core links PDAL privately; this one file asks it for its version.
    set_property(SOURCE ui/ThirdPartyComponents.cpp APPEND PROPERTY
        INCLUDE_DIRECTORIES ${PDAL_INCLUDE_DIRS})
endif()

target_include_directories(PointSilvaStudio PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/app"
    "${CMAKE_CURRENT_SOURCE_DIR}/ui"
    "${CMAKE_CURRENT_SOURCE_DIR}/render"
    "${CMAKE_CURRENT_SOURCE_DIR}/processing"
    "${CMAKE_CURRENT_SOURCE_DIR}/benchmark"
)

target_link_libraries(PointSilvaStudio PRIVATE
    PointSilva::Core
    Qt6::Core Qt6::Widgets Qt6::Concurrent
    ${VTK_LIBRARIES}
    Threads::Threads
)

if(OOC_HAVE_OPENMP)
    target_link_libraries(PointSilvaStudio PRIVATE OpenMP::OpenMP_CXX)
    target_compile_definitions(PointSilvaStudio PRIVATE OOC_HAVE_OPENMP)   # About window
endif()

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    target_include_directories(PointSilvaStudio PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(PointSilvaStudio PRIVATE ${ONNXRUNTIME_LIBRARY})
    target_compile_definitions(PointSilvaStudio PRIVATE HAVE_ONNXRUNTIME)
endif()
vtk_module_autoinit(TARGETS PointSilvaStudio MODULES ${VTK_LIBRARIES})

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
        target_link_options(PointSilvaStudio PRIVATE "LINKER:-lto_library,${OOC_SYSTEM_LIBLTO}")
    else()
        message(STATUS "Link: system libLTO not found; using the compiler's own")
    endif()
endif()

# Windows: copy the runtime DLLs next to the executable (POST_BUILD on this
# target, so it has to be attached in this directory).
if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    include("${PROJECT_SOURCE_DIR}/cmake/DeployMsvc.cmake")
endif()
