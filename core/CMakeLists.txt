# ─────────────────────────────────────────────────────────────────────────────
#  PointSilva Core — read, write, convert and serve point clouds
# ─────────────────────────────────────────────────────────────────────────────
#
#   base/     ICloudSource (the contract every backend serves points through),
#             SelectionResult, RigidTransform, mmap / spill / threading
#             helpers, build metrics.
#   format/   OOC1: on-disk layout, the reader and the octree builder,
#             per-point attributes, the .ooc1mask flag sidecar.
#   sources/  the other ICloudSource backends (Potree 1/2, COPC) and the
#             factory that opens any of them by path.
#   io/       import from LAS/LAZ/E57 (C++ readers and the Rust importer),
#             export to LAS/LAZ/E57, multi-source export, E57 metadata.
#   rust/     the Rust importer crate (LAS/E57 → OOC1, merge, append).
#
#   Depends on Qt Core only (QString, QFile, JSON, QThreadPool): no VTK, no
#   Qt Widgets. Nothing in here may include a Studio header — the include
#   path below does not contain one, so such an include does not compile.

set(POINTSILVA_CORE_SOURCES
    base/BuildMetrics.cpp
    base/FileMapping.cpp
    base/RigidTransform.cpp
    base/SpillWriter.cpp
    format/OocCloud.cpp
    format/PointAttributes.cpp
    format/PointMask.cpp
    sources/CloudSourceFactory.cpp
    sources/Potree1Cloud.cpp
    sources/Potree2Cloud.cpp
    io/CloudReader.cpp
    io/CloudWriter.cpp
    io/E57Metadata.cpp
    io/RustImporter.cpp
    io/SourceExport.cpp
)
if(OOC_COPC_LIB)
    list(APPEND POINTSILVA_CORE_SOURCES sources/CopcCloud.cpp)
endif()

add_library(pointsilva_core STATIC ${POINTSILVA_CORE_SOURCES})
add_library(PointSilva::Core ALIAS pointsilva_core)

target_include_directories(pointsilva_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/base"
    "${CMAKE_CURRENT_SOURCE_DIR}/format"
    "${CMAKE_CURRENT_SOURCE_DIR}/sources"
    "${CMAKE_CURRENT_SOURCE_DIR}/io"
)

target_link_libraries(pointsilva_core PUBLIC Qt6::Core Threads::Threads)

if(OOC_HAVE_OPENMP)
    target_link_libraries(pointsilva_core PRIVATE OpenMP::OpenMP_CXX)
endif()

# The HAVE_* switches are PUBLIC: pointsilva_core headers test them (HAVE_E57), and
# Studio uses them to offer only the formats this build can handle.
if(OOC_COPC_LIB)
    target_link_libraries(pointsilva_core PRIVATE ${OOC_COPC_LIB})
    target_include_directories(pointsilva_core PRIVATE
        "${PROJECT_SOURCE_DIR}/external/laz-perf/cpp")
    target_compile_definitions(pointsilva_core PUBLIC HAVE_COPC)
endif()

if(E57Format_FOUND)
    # PUBLIC: E57Metadata.h includes the library's headers.
    target_link_libraries(pointsilva_core PUBLIC E57Format)
    target_compile_definitions(pointsilva_core PUBLIC HAVE_E57)
endif()

if(PDAL_FOUND)
    target_link_libraries(pointsilva_core PRIVATE ${PDAL_LIBRARIES})
    target_include_directories(pointsilva_core PRIVATE ${PDAL_INCLUDE_DIRS})
    target_compile_definitions(pointsilva_core PUBLIC HAVE_PDAL)
endif()

# ── Optional: memory-safe Rust importer (LAS / E57 → OOC1) ───────────────────
# rust/ooc_import re-implements the LAS and E57 readers and the OOC1 v3 writer
# (in-memory and streaming octree build) in Rust, behind a small C ABI. It is
# built by cargo as a static library and linked in; io/RustImporter.cpp is the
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
        add_dependencies(pointsilva_core ooc_import_rs)
        target_include_directories(pointsilva_core PRIVATE "${_rs_dir}/include")
        target_link_libraries(pointsilva_core PRIVATE "${_rs_lib}")
        if(APPLE)
            target_link_libraries(pointsilva_core PRIVATE iconv)
        elseif(WIN32)
            target_link_libraries(pointsilva_core PRIVATE ws2_32 userenv ntdll bcrypt advapi32 synchronization)
        else()
            target_link_libraries(pointsilva_core PRIVATE dl m)
        endif()
        target_compile_definitions(pointsilva_core PUBLIC HAVE_RUST_IMPORTER)
        set(_rust_importer TRUE)
        message(STATUS "Rust importer: YES (${CARGO_EXECUTABLE}, ${_rs_profile})")
    else()
        message(STATUS "Rust importer: NO  (cargo not found — https://rustup.rs)")
    endif()
else()
    message(STATUS "Rust importer: OFF")
endif()
# For cmake/Packaging.cmake, which runs at the top level.
set(OOC_HAVE_RUST_IMPORTER ${_rust_importer} PARENT_SCOPE)

message(STATUS "")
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
if(OOC_COPC_LIB)
message(STATUS "    .laz  : YES / YES  (laz-perf; lossless raw records)")
elseif(PDAL_FOUND)
message(STATUS "    .laz  : YES / NO   (PDAL fallback — GEOMETRY ONLY, no attributes)")
message(STATUS "            build laz-perf to import .laz losslessly:")
message(STATUS "            git submodule update --init --recursive")
else()
message(STATUS "    .laz  : NO  / NO   (neither laz-perf nor PDAL found)")
endif()
if(OOC_COPC_LIB)
message(STATUS "    .copc.laz : YES — opened in place, no import")
else()
message(STATUS "    .copc.laz : NO  (laz-perf not found)")
endif()
message(STATUS "")
