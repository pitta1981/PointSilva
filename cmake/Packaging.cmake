# Portable runtime archives. Enable explicitly with -DOOC_PACKAGE=ON.
if(Qt6_VERSION VERSION_LESS 6.7)
    message(FATAL_ERROR "Packaging requires Qt 6.7 or newer for runtime deployment")
endif()
if(NOT PDAL_FOUND OR NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY
   OR NOT OOC_COPC_LIB OR NOT E57Format_FOUND OR NOT OOC_HAVE_RUST_IMPORTER)
    message(FATAL_ERROR "Packages require PDAL, ONNX Runtime, E57, laz-perf and the Rust importer")
endif()

include(GNUInstallDirs)
set(CMAKE_INSTALL_LIBDIR lib)
set_target_properties(PointSilvaStudio PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
if(UNIX AND NOT APPLE)
    find_program(QT_DEPLOY_PATCHELF_EXECUTABLE patchelf REQUIRED)
endif()
if(APPLE)
    set_target_properties(PointSilvaStudio PROPERTIES MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_GUI_IDENTIFIER org.pointsilva.PointSilvaStudio
        MACOSX_BUNDLE_BUNDLE_NAME "PointSilva Studio"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION}"
        MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
        INSTALL_RPATH "@executable_path/../Frameworks")
endif()

install(TARGETS PointSilvaStudio BUNDLE DESTINATION . COMPONENT Runtime
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT Runtime)
# macOS: inside the bundle, so that dragging the app is the whole installation.
if(APPLE)
    set(_models_dir PointSilvaStudio.app/Contents/Resources)
else()
    set(_models_dir .)
endif()
install(DIRECTORY "${CMAKE_SOURCE_DIR}/models" DESTINATION ${_models_dir} COMPONENT Runtime
    FILES_MATCHING PATTERN "*.onnx" PATTERN "*.json")
install(FILES "${CMAKE_SOURCE_DIR}/README.md" "${CMAKE_SOURCE_DIR}/LICENSE"
    "${CMAKE_SOURCE_DIR}/LICENSING.md" DESTINATION . COMPONENT Runtime)
if(UNIX AND NOT APPLE)
    # Launcher entry and icon theme, to be copied under ~/.local/share (or
    # /usr/share) by whoever installs the archive.
    set(_branding "${CMAKE_SOURCE_DIR}/studio/branding")
    install(FILES "${_branding}/pointsilva-studio.desktop"
        DESTINATION share/applications COMPONENT Runtime)
    foreach(_size 16 32 48 64 128 256 512)
        install(FILES "${_branding}/icons/pointsilva-${_size}.png"
            DESTINATION share/icons/hicolor/${_size}x${_size}/apps
            RENAME pointsilva-studio.png COMPONENT Runtime)
    endforeach()
endif()
get_filename_component(_ort_prefix "${ONNXRUNTIME_INCLUDE_DIR}" DIRECTORY)
install(FILES "${_ort_prefix}/LICENSE" "${_ort_prefix}/ThirdPartyNotices.txt"
    DESTINATION licenses/onnxruntime COMPONENT Runtime OPTIONAL)
if(DEFINED ENV{OOC_PDAL_PREFIX})
    install(DIRECTORY "$ENV{OOC_PDAL_PREFIX}/share/" DESTINATION licenses/vcpkg
        COMPONENT Runtime FILES_MATCHING PATTERN copyright)
endif()

if(WIN32)
    # The existing MSVC post-build deployment already collects DLLs and Qt plugins.
    install(DIRECTORY "$<TARGET_FILE_DIR:PointSilvaStudio>/" DESTINATION ${CMAKE_INSTALL_BINDIR}
        COMPONENT Runtime FILES_MATCHING PATTERN "*.dll" PATTERN "*.conf")
    install(FILES "${_ort_prefix}/lib/onnxruntime_providers_shared.dll"
        DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT Runtime OPTIONAL)
else()
    if(APPLE)
        get_filename_component(_qt_libdir "${Qt6_DIR}/../.." ABSOLUTE)
        get_filename_component(_vtk_libdir "${VTK_DIR}/../.." ABSOLUTE)
        get_filename_component(_xerces_libdir "${XercesC_LIBRARY_RELEASE}" DIRECTORY)
        qt_generate_deploy_app_script(TARGET PointSilvaStudio OUTPUT_SCRIPT _deploy NO_TRANSLATIONS
            DEPLOY_TOOL_OPTIONS "-libpath=$ENV{OOC_PDAL_PREFIX}/lib" "-libpath=${_ort_prefix}/lib"
                "-libpath=${_vtk_libdir}" "-libpath=${_xerces_libdir}" "-libpath=${_qt_libdir}")
    else()
        # Override Qt's system-directory exclusions: ship linked libraries apart
        # from glibc and the loader, which must come from the user's Linux system.
        qt6_generate_deploy_script(TARGET PointSilvaStudio OUTPUT_SCRIPT _deploy CONTENT "
            qt6_deploy_runtime_dependencies(
                EXECUTABLE \"$<TARGET_FILE:PointSilvaStudio>\"
                GENERATE_QT_CONF NO_TRANSLATIONS
                POST_EXCLUDE_REGEXES
                    \"/lib(c|m|mvec|dl|pthread|rt|resolv|util|anl)[.]so[^/]*$\"
                    \"/ld-linux[^/]*$\")
        ")
        install(FILES "${_ort_prefix}/lib/libonnxruntime_providers_shared.so"
            DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT Runtime OPTIONAL)
    endif()
    install(SCRIPT "${_deploy}" COMPONENT Runtime)
    if(UNIX AND NOT APPLE)
        # Qt adjusts its plugins, but third-party libraries also need local paths.
        string(CONFIGURE [[
            file(GLOB _libraries "${CMAKE_INSTALL_PREFIX}/lib/*.so*")
            foreach(_library IN LISTS _libraries)
                if(NOT IS_SYMLINK "${_library}")
                    execute_process(COMMAND "@QT_DEPLOY_PATCHELF_EXECUTABLE@"
                        --set-rpath "$ORIGIN" "${_library}" COMMAND_ERROR_IS_FATAL ANY)
                endif()
            endforeach()
        ]] _fix_rpaths @ONLY)
        install(CODE "${_fix_rpaths}" COMPONENT Runtime)
    endif()
    if(APPLE)
        # Fix up non-Qt libraries as well, then sign the final bundle ad hoc.
        string(CONFIGURE [[
            include(BundleUtilities)
            set(_app "${CMAKE_INSTALL_PREFIX}/PointSilvaStudio.app")
            file(GLOB_RECURSE _plugins "${_app}/Contents/PlugIns/*.dylib")
            # Qt 6 framework IDs use @rpath; search the bundle before the SDK.
            fixup_bundle("${_app}" "${_plugins}"
                "${_app}/Contents/Frameworks;@_qt_libdir@;$ENV{OOC_PDAL_PREFIX}/lib;@_ort_prefix@/lib;@_vtk_libdir@;@_xerces_libdir@")
            execute_process(COMMAND codesign --force --deep --sign - "${_app}"
                COMMAND_ERROR_IS_FATAL ANY)
        ]] _fix_bundle @ONLY)
        install(CODE "${_fix_bundle}" COMPONENT Runtime)
    endif()
endif()

set(CPACK_PACKAGE_NAME PointSilvaStudio)
set(CPACK_PACKAGE_FILE_NAME "PointSilvaStudio-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
set(CPACK_INSTALL_CMAKE_PROJECTS "${CMAKE_BINARY_DIR};${CMAKE_PROJECT_NAME};Runtime;/")
if(APPLE)
    # Disk image with the app next to a shortcut to /Applications.
    set(CPACK_GENERATOR DragNDrop)
    set(CPACK_DMG_VOLUME_NAME "PointSilva Studio")
elseif(WIN32)
    set(CPACK_GENERATOR ZIP)
else()
    set(CPACK_GENERATOR TGZ)
endif()
include(CPack)
