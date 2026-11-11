# No compiler or network needed: exercise build ordering, local source overrides,
# package precedence, option forwarding and Release/Debug installation.
cmake_minimum_required(VERSION 3.20)
get_filename_component(_root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
if(NOT TEST_BINARY_DIR)
    set(TEST_BINARY_DIR "${_root}/build/bootstrap-smoke")
endif()
find_program(TEST_NINJA ninja REQUIRED)
foreach(_installed IN ITEMS ON OFF)
    set(_build "${TEST_BINARY_DIR}/qt-installed-${_installed}")
    execute_process(COMMAND "${CMAKE_COMMAND}"
        -S "${CMAKE_CURRENT_LIST_DIR}/bootstrap/driver" -B "${_build}"
        -G "Ninja Multi-Config" "-DCMAKE_MAKE_PROGRAM=${TEST_NINJA}"
        "-D_ninja=${TEST_NINJA}" "-DOOC_SOURCE_DIR=${_root}"
        "-DTEST_QT_INSTALLED=${_installed}"
        "-DOOC_QT_SOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}/bootstrap/mock"
        "-DOOC_VTK_SOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}/bootstrap/mock"
        "-DOOC_XERCES_SOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}/bootstrap/mock"
        COMMAND_ERROR_IS_FATAL ANY)
    foreach(_config IN ITEMS Release Debug Release)
        execute_process(COMMAND "${CMAKE_COMMAND}" --build "${_build}"
            --config "${_config}" COMMAND_ERROR_IS_FATAL ANY)
        if(NOT EXISTS "${_build}/application-${_config}.txt")
            message(FATAL_ERROR "Application was not built for ${_config}")
        endif()
        foreach(_dep IN ITEMS vtk-9.6.0 xerces-3.3.0)
            if(NOT EXISTS "${_build}/_deps/install/${_dep}/share/installed-${_config}.txt")
                message(FATAL_ERROR "Missing ${_dep} installation for ${_config}")
            endif()
        endforeach()
    endforeach()
endforeach()
message(STATUS "Dependency bootstrap smoke checks passed")
