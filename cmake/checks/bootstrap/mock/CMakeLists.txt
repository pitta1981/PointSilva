cmake_minimum_required(VERSION 3.20)
project(MockDependency NONE)
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/installed-$<CONFIG>.txt"
    CONTENT "${CMAKE_INSTALL_PREFIX}\n$<CONFIG>\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/installed-$<CONFIG>.txt" DESTINATION share)
