# ─────────────────────────────────────────────────────────────────────────────
#  Version information compiled into the application
# ─────────────────────────────────────────────────────────────────────────────
#   The version number has one source: project(PointSilva VERSION …). The rest
#   (CI build number, commit, date) is only known when the build runs, so
#   WriteVersion.cmake is executed on EVERY build; it rewrites the generated
#   file only when something changed, so nothing is recompiled for nothing.
#
#   PS_EXPECTED_VERSION (environment or -D): when set, the build stops unless
#   it matches the project version. Meant for builds made from a release tag;
#   a leading "v" is accepted, so the tag name can be passed as it is.

set(PS_EXPECTED_VERSION "" CACHE STRING
    "Fail the build unless the project version is this one (release builds)")

function(ps_add_version_info target)
    set(_out "${CMAKE_CURRENT_BINARY_DIR}/PsVersionInfo.cpp")
    find_package(Git QUIET)
    add_custom_target(ps_version_info
        COMMAND "${CMAKE_COMMAND}"
            "-DPS_VERSION=${PROJECT_VERSION}"
            "-DPS_EXPECTED_VERSION=${PS_EXPECTED_VERSION}"
            "-DPS_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
            "-DPS_GIT=${GIT_EXECUTABLE}"
            "-DPS_TEMPLATE=${PROJECT_SOURCE_DIR}/cmake/PsVersionInfo.cpp.in"
            "-DPS_OUTPUT=${_out}"
            -P "${PROJECT_SOURCE_DIR}/cmake/WriteVersion.cmake"
        BYPRODUCTS "${_out}"
        COMMENT "Checking version information"
        VERBATIM)
    set_source_files_properties("${_out}" PROPERTIES GENERATED TRUE SKIP_AUTOGEN TRUE)
    target_sources(${target} PRIVATE "${_out}")
    add_dependencies(${target} ps_version_info)
endfunction()
