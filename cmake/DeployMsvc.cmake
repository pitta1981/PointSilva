# Runtime DLL target enumeration was added in CMake 3.21.
if(CMAKE_VERSION VERSION_LESS 3.21)
    message(FATAL_ERROR "MSVC runtime deployment requires CMake 3.21 or newer")
endif()

get_target_property(_qt_qmake Qt6::qmake IMPORTED_LOCATION)
get_filename_component(_qt_bin "${_qt_qmake}" DIRECTORY)
find_program(OOC_WINDEPLOYQT windeployqt HINTS "${_qt_bin}" REQUIRED)
get_filename_component(_compiler_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
find_program(OOC_DUMPBIN dumpbin HINTS "${_compiler_bin}" REQUIRED)

# Find the CRT using CMake's Visual Studio installation discovery.
set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
include(InstallRequiredSystemLibraries)
set(_runtime_search_dirs "${_qt_bin}")
if(DEFINED ENV{OOC_PDAL_PREFIX})
    list(APPEND _runtime_search_dirs "$ENV{OOC_PDAL_PREFIX}/bin")
endif()
foreach(_lib IN ITEMS "${XercesC_LIBRARY_RELEASE}" "${XercesC_LIBRARY_DEBUG}"
                      "${ONNXRUNTIME_LIBRARY}")
    if(EXISTS "${_lib}")
        get_filename_component(_lib_dir "${_lib}" DIRECTORY)
        list(APPEND _runtime_search_dirs "${_lib_dir}" "${_lib_dir}/../bin")
    endif()
endforeach()
foreach(_dll IN LISTS CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
    get_filename_component(_dll_dir "${_dll}" DIRECTORY)
    list(APPEND _runtime_search_dirs "${_dll_dir}")
endforeach()
# LLVM OpenMP is outside the normal CRT directory. Keep the VS version and
# architecture discovered by CMake rather than embedding a machine path.
list(APPEND _runtime_search_dirs
    "${MSVC_REDIST_DIR}/debug_nonredist/${CMAKE_MSVC_ARCH}/Microsoft.${MSVC_REDIST_NAME}.OpenMP.LLVM")

configure_file("${CMAKE_CURRENT_LIST_DIR}/DeployMsvcRuntime.cmake.in"
               "${CMAKE_CURRENT_BINARY_DIR}/DeployMsvcRuntime.cmake.in" @ONLY)
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/DeployMsvcRuntime-$<CONFIG>.cmake"
    INPUT "${CMAKE_CURRENT_BINARY_DIR}/DeployMsvcRuntime.cmake.in")
add_custom_command(TARGET PointSilvaStudio POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -P
        "${CMAKE_CURRENT_BINARY_DIR}/DeployMsvcRuntime-$<CONFIG>.cmake"
    COMMENT "Deploying MSVC runtime DLLs and Qt plugins"
    VERBATIM)
