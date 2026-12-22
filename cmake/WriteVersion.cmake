# Run at build time by the ps_version_info target (see PsVersion.cmake).

# ── Release check ────────────────────────────────────────────────────────────
if(NOT PS_EXPECTED_VERSION)
    set(PS_EXPECTED_VERSION "$ENV{PS_EXPECTED_VERSION}")
endif()
string(REGEX REPLACE "^v" "" PS_EXPECTED_VERSION "${PS_EXPECTED_VERSION}")
if(PS_EXPECTED_VERSION AND NOT PS_EXPECTED_VERSION STREQUAL PS_VERSION)
    message(FATAL_ERROR
        "This build expects version ${PS_EXPECTED_VERSION}, but project(PointSilva VERSION …) "
        "in CMakeLists.txt says ${PS_VERSION}. Update it before tagging the release.")
endif()

# ── Build number (CI only) ───────────────────────────────────────────────────
set(PS_BUILD_NUMBER "$ENV{GITHUB_RUN_NUMBER}")

# ── Commit ───────────────────────────────────────────────────────────────────
#   Empty when the sources are not a git checkout (a source archive).
set(PS_GIT_HASH "")
set(PS_GIT_DIRTY false)
if(PS_GIT AND EXISTS "${PS_SOURCE_DIR}/.git")
    execute_process(COMMAND "${PS_GIT}" rev-parse --short=8 HEAD
        WORKING_DIRECTORY "${PS_SOURCE_DIR}"
        OUTPUT_VARIABLE PS_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    # --no-optional-locks: never compete with a git command the user is running.
    execute_process(COMMAND "${PS_GIT}" --no-optional-locks status --porcelain
            --untracked-files=no --ignore-submodules=all
        WORKING_DIRECTORY "${PS_SOURCE_DIR}"
        OUTPUT_VARIABLE _changes OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(_changes)
        set(PS_GIT_DIRTY true)
    endif()
endif()

# ── Date (UTC, day only: a finer one would relink on every build) ────────────
string(TIMESTAMP PS_BUILD_DATE "%Y-%m-%d" UTC)

configure_file("${PS_TEMPLATE}" "${PS_OUTPUT}" @ONLY)   # writes only on change
