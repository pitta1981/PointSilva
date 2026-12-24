include(ExternalProject)
set(OOC_QT_VERSION "6.10.2" CACHE STRING "Qt source version for missing Qt")
set(OOC_VTK_VERSION "9.6.0" CACHE STRING "VTK source version for missing VTK")
set(OOC_XERCES_VERSION "3.3.0" CACHE STRING "Xerces source version for missing Xerces")
set(OOC_DEPS_ROOT "${CMAKE_BINARY_DIR}/_deps" CACHE PATH
    "Source, build and installation directory for downloaded dependencies")
set(OOC_DEPS_JOBS "2" CACHE STRING "Parallel jobs per dependency build")

set(_qt_prefix "${OOC_DEPS_ROOT}/install/qt-${OOC_QT_VERSION}")
set(_vtk_prefix "${OOC_DEPS_ROOT}/install/vtk-${OOC_VTK_VERSION}")
set(_xerces_prefix "${OOC_DEPS_ROOT}/install/xerces-${OOC_XERCES_VERSION}")
set(_prefixes "${CMAKE_PREFIX_PATH}")
set(_deps)
set(_common_args
    "-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}"
    "-DCMAKE_INSTALL_LIBDIR:STRING=lib"
    "-DBUILD_SHARED_LIBS:BOOL=ON"
    "-DBUILD_TESTING:BOOL=OFF")
if(CMAKE_GENERATOR MATCHES "Ninja|Makefiles")
    list(APPEND _common_args "-DCMAKE_MAKE_PROGRAM:FILEPATH=${CMAKE_MAKE_PROGRAM}")
endif()
foreach(_var IN ITEMS CMAKE_TOOLCHAIN_FILE CMAKE_C_COMPILER CMAKE_CXX_COMPILER
        CMAKE_OSX_ARCHITECTURES CMAKE_OSX_DEPLOYMENT_TARGET CMAKE_OSX_SYSROOT
        CMAKE_MSVC_RUNTIME_LIBRARY CMAKE_IGNORE_PREFIX_PATH)
    if(DEFINED ${_var} AND NOT "${${_var}}" STREQUAL "")
        string(REPLACE ";" "|" _value "${${_var}}")
        list(APPEND _common_args "-D${_var}:STRING=${_value}")
    endif()
endforeach()

# Qt cannot be added with FetchContent: build/install it separately so its
# CMake integration and host tools are available before configuring VTK.
function(ooc_add_dependency name repository tag prefix)
    cmake_parse_arguments(DEP "QT" "" "ARGS;DEPENDS" ${ARGN})
    set(_generator "${CMAKE_GENERATOR}")
    set(_generator_options)
    set(_launcher)
    set(_configure_override)
    set(_patch)
    set(_install_checks)
    if(DEP_QT)
        if(APPLE)
            # Qt otherwise strips external library paths from installed tools.
            list(APPEND DEP_ARGS
                -DQT_NO_DISABLE_CMAKE_INSTALL_RPATH_USE_LINK_PATH:BOOL=ON
                -DCMAKE_INSTALL_RPATH_USE_LINK_PATH:BOOL=ON)
            set(_install_checks
                COMMAND "${prefix}/libexec/moc" -v
                COMMAND "${prefix}/libexec/rcc" --version)
        endif()
        if(APPLE AND OOC_QT_VERSION VERSION_EQUAL "6.10.2")
            set(_patch PATCH_COMMAND "${CMAKE_COMMAND}" "-DQT_SOURCE_DIR=<SOURCE_DIR>"
                -P "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/PatchQtArmYield.cmake")
        endif()
        find_program(_ninja ninja HINTS
            "${CMAKE_GENERATOR_INSTANCE}/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja"
            REQUIRED)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        set(_generator "Ninja Multi-Config")
        if(MSVC)
            set(_vcvars "${CMAKE_GENERATOR_INSTANCE}/VC/Auxiliary/Build/vcvarsall.bat")
            if(EXISTS "${_vcvars}")
                set(_vcvars_arch amd64)
                if(CMAKE_VS_PLATFORM_NAME STREQUAL "Win32")
                    set(_vcvars_arch amd64_x86)
                elseif(CMAKE_VS_PLATFORM_NAME STREQUAL "ARM64")
                    set(_vcvars_arch amd64_arm64)
                endif()
                configure_file("${CMAKE_CURRENT_FUNCTION_LIST_DIR}/RunMsvcCommand.cmd.in"
                    "${OOC_DEPS_ROOT}/qt-msvc-env.cmd" @ONLY NEWLINE_STYLE CRLF)
                set(_launcher cmd /c call "${OOC_DEPS_ROOT}/qt-msvc-env.cmd")
            elseif(NOT DEFINED ENV{INCLUDE})
                message(FATAL_ERROR
                    "Fetching Qt with MSVC requires a Developer Command Prompt for VS. "
                    "Run cmake and cmake --build from that prompt, or provide Qt6_DIR.")
            endif()
        endif()
        list(APPEND DEP_ARGS "-DCMAKE_MAKE_PROGRAM:FILEPATH=${_ninja}"
            "-DPython3_EXECUTABLE:FILEPATH=${Python3_EXECUTABLE}")
    else()
        if(CMAKE_GENERATOR_PLATFORM)
            list(APPEND _generator_options CMAKE_GENERATOR_PLATFORM "${CMAKE_GENERATOR_PLATFORM}")
        endif()
        if(CMAKE_GENERATOR_TOOLSET)
            list(APPEND _generator_options CMAKE_GENERATOR_TOOLSET "${CMAKE_GENERATOR_TOOLSET}")
        endif()
    endif()
    string(REGEX REPLACE "^ooc-" "" _dependency "${name}")
    string(TOUPPER "${_dependency}" _dependency)
    set(OOC_${_dependency}_SOURCE_DIR "" CACHE PATH
        "Use local ${_dependency} sources instead of downloading")
    set(_download GIT_REPOSITORY "${repository}" GIT_TAG "${tag}"
        GIT_SHALLOW TRUE GIT_SUBMODULES "")
    set(_source "${OOC_DEPS_ROOT}/src/${name}-${tag}")
    if(OOC_${_dependency}_SOURCE_DIR)
        set(_source "${OOC_${_dependency}_SOURCE_DIR}")
        set(_download DOWNLOAD_COMMAND "")
    else()
        find_package(Git REQUIRED)
    endif()
    string(REPLACE ";" "|" _search_prefixes "${_prefixes}")
    if(DEP_QT)
        # A dependency prefix can expose vcpkg headers to Qt's bundled libraries.
        # Its pcre2.h hardcodes DLL imports, even when PCRE2_STATIC is defined.
        set(_configure_override CONFIGURE_COMMAND ${_launcher} "${CMAKE_COMMAND}"
            -G "${_generator}" -S <SOURCE_DIR> -B <BINARY_DIR>
            ${_common_args} "-DCMAKE_INSTALL_PREFIX:PATH=${prefix}"
            "-DCMAKE_PREFIX_PATH:STRING=" ${DEP_ARGS})
    endif()
    ExternalProject_Add(${name}
        PREFIX "${OOC_DEPS_ROOT}/${name}"
        SOURCE_DIR "${_source}"
        BINARY_DIR "${OOC_DEPS_ROOT}/build/${name}-${tag}"
        STAMP_DIR "${OOC_DEPS_ROOT}/stamps/${name}"
        ${_download} UPDATE_COMMAND "" ${_patch}
        CMAKE_GENERATOR "${_generator}" ${_generator_options}
        LIST_SEPARATOR "|"
        CMAKE_ARGS ${_common_args}
            "-DCMAKE_INSTALL_PREFIX:PATH=${prefix}"
            "-DCMAKE_PREFIX_PATH:STRING=${_search_prefixes}" ${DEP_ARGS}
        ${_configure_override}
        BUILD_COMMAND ${_launcher} "${CMAKE_COMMAND}" --build <BINARY_DIR>
            --config "$<CONFIG>" --parallel "${OOC_DEPS_JOBS}"
        INSTALL_COMMAND ${_launcher} "${CMAKE_COMMAND}" --install <BINARY_DIR> --config "$<CONFIG>"
            ${_install_checks}
        DEPENDS ${DEP_DEPENDS}
        USES_TERMINAL_DOWNLOAD TRUE USES_TERMINAL_CONFIGURE TRUE
        USES_TERMINAL_BUILD TRUE USES_TERMINAL_INSTALL TRUE)
endfunction()

if(NOT Qt6_FOUND)
    message(STATUS "Qt missing: fetching QtBase ${OOC_QT_VERSION} during the build")
    ooc_add_dependency(ooc-qt https://github.com/qt/qtbase.git
        "v${OOC_QT_VERSION}" "${_qt_prefix}" QT ARGS
        -DQT_BUILD_TESTS:BOOL=OFF -DQT_BUILD_EXAMPLES:BOOL=OFF
        # Keep host tools such as moc independent of vcpkg's shared PCRE2.
        -DFEATURE_system_pcre2:BOOL=OFF
        -DFEATURE_opengl:BOOL=ON -DFEATURE_widgets:BOOL=ON
        -DFEATURE_concurrent:BOOL=ON)
    list(APPEND _deps ooc-qt)
    list(PREPEND _prefixes "${_qt_prefix}")
    set(_qt_dir "${_qt_prefix}/lib/cmake/Qt6")
else()
    set(_qt_dir "${Qt6_DIR}")
endif()

if(NOT VTK_FOUND)
    message(STATUS "VTK missing: fetching VTK ${OOC_VTK_VERSION} during the build")
    ooc_add_dependency(ooc-vtk https://gitlab.kitware.com/vtk/vtk.git
        "v${OOC_VTK_VERSION}" "${_vtk_prefix}" DEPENDS ${_deps} ARGS
        "-DQt6_DIR:PATH=${_qt_dir}" -DVTK_QT_VERSION:STRING=6
        -DVTK_BUILD_TESTING:BOOL=OFF -DVTK_BUILD_EXAMPLES:BOOL=OFF
        -DVTK_BUILD_ALL_MODULES:BOOL=OFF -DVTK_WRAP_PYTHON:BOOL=OFF
        -DVTK_GROUP_ENABLE_StandAlone:STRING=DONT_WANT
        -DVTK_GROUP_ENABLE_Rendering:STRING=DONT_WANT
        -DVTK_MODULE_ENABLE_VTK_CommonCore:STRING=YES
        -DVTK_MODULE_ENABLE_VTK_CommonDataModel:STRING=YES
        -DVTK_MODULE_ENABLE_VTK_RenderingCore:STRING=YES
        -DVTK_MODULE_ENABLE_VTK_RenderingOpenGL2:STRING=YES
        -DVTK_MODULE_ENABLE_VTK_InteractionStyle:STRING=YES
        -DVTK_MODULE_ENABLE_VTK_GUISupportQt:STRING=YES)
    list(APPEND _deps ooc-vtk)
    list(PREPEND _prefixes "${_vtk_prefix}")
endif()

if(_ooc_need_xerces)
    message(STATUS "Xerces missing: fetching Xerces-C ${OOC_XERCES_VERSION} during the build")
    ooc_add_dependency(ooc-xerces https://github.com/apache/xerces-c.git
        "v${OOC_XERCES_VERSION}" "${_xerces_prefix}" ARGS
        -Dnetwork:BOOL=OFF -Dmessage-loader:STRING=inmemory
        -DCMAKE_DISABLE_FIND_PACKAGE_ICU:BOOL=ON
        -DCMAKE_DISABLE_FIND_PACKAGE_CURL:BOOL=ON)
    list(APPEND _deps ooc-xerces)
    list(PREPEND _prefixes "${_xerces_prefix}")
endif()

set(_app_args)
foreach(_var IN ITEMS Qt6_DIR VTK_DIR E57Format_DIR LAZPERF_DIR PDAL_DIR
        XercesC_INCLUDE_DIR XercesC_LIBRARY_RELEASE XercesC_LIBRARY_DEBUG
        ONNXRUNTIME_INCLUDE_DIR ONNXRUNTIME_LIBRARY OOC_ENABLE_OPENMP
        OOC_PACKAGE)
    if(DEFINED ${_var} AND NOT "${${_var}}" MATCHES "NOTFOUND$" AND
       NOT "${${_var}}" STREQUAL "")
        if((_var STREQUAL "Qt6_DIR" AND NOT Qt6_FOUND) OR
           (_var STREQUAL "VTK_DIR" AND NOT VTK_FOUND) OR
           (_var MATCHES "^XercesC_" AND _ooc_need_xerces))
            continue()
        endif()
        list(APPEND _app_args "-D${_var}:STRING=${${_var}}")
    endif()
endforeach()
string(REPLACE ";" "|" _search_prefixes "${_prefixes}")
ExternalProject_Add(PointSilvaStudio
    SOURCE_DIR "${CMAKE_SOURCE_DIR}" BINARY_DIR "${CMAKE_BINARY_DIR}/app"
    STAMP_DIR "${OOC_DEPS_ROOT}/stamps/app"
    DOWNLOAD_COMMAND "" UPDATE_COMMAND ""
    LIST_SEPARATOR "|"
    CMAKE_ARGS ${_common_args} ${_app_args}
        "-DCMAKE_PREFIX_PATH:STRING=${_search_prefixes}"
        "-DCMAKE_RUNTIME_OUTPUT_DIRECTORY:PATH=${CMAKE_BINARY_DIR}"
        -DOOC_FETCH_DEPENDENCIES:BOOL=OFF
    BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR> --config "$<CONFIG>"
        --parallel "${OOC_DEPS_JOBS}"
    BUILD_ALWAYS TRUE INSTALL_COMMAND "" DEPENDS ${_deps}
    USES_TERMINAL_CONFIGURE TRUE USES_TERMINAL_BUILD TRUE)
message(STATUS "Dependency bootstrap enabled; run cmake --build . --config Release")
