option(OOC_FETCH_DEPENDENCIES "Download and build missing Qt, VTK and Xerces" ON)
set(OOC_USING_SUPERBUILD FALSE)
if(NOT OOC_FETCH_DEPENDENCIES)
    return()
endif()
if(CMAKE_CROSSCOMPILING)
    message(STATUS "Automatic dependency builds disabled when cross-compiling")
    return()
endif()

# Packaging needs the deployment APIs introduced in Qt 6.7.
set(_ooc_qt_min_version 6.0)
if(OOC_PACKAGE)
    set(_ooc_qt_min_version 6.7)
endif()
find_package(Qt6 ${_ooc_qt_min_version} QUIET COMPONENTS Core Widgets Concurrent OpenGLWidgets)
if(Qt6_FOUND)
    find_package(VTK 9.0 QUIET COMPONENTS
        CommonCore CommonDataModel RenderingCore RenderingOpenGL2
        InteractionStyle GUISupportQt)
endif()

# Xerces is needed only when building the bundled E57 library.
set(_ooc_need_xerces FALSE)
find_package(E57Format QUIET)
if(NOT E57Format_FOUND AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/libE57Format/CMakeLists.txt")
    find_package(XercesC 3.2 QUIET)
    if(NOT XercesC_FOUND)
        set(_ooc_need_xerces TRUE)
    endif()
endif()

if(NOT Qt6_FOUND OR NOT VTK_FOUND OR _ooc_need_xerces)
    include("${CMAKE_CURRENT_LIST_DIR}/Superbuild.cmake")
    set(OOC_USING_SUPERBUILD TRUE)
endif()
