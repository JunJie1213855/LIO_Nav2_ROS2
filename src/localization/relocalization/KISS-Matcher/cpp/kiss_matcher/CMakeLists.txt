cmake_minimum_required(VERSION 3.16...3.31)
project(kiss_matcher VERSION 0.3.0 LANGUAGES CXX)

option(USE_ADDRESS_SANITIZER "Use address sanitizer" OFF)

# Set a default build type if none is specified
if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Setting build type to 'Release' as none was specified.")
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
    # Provide options for cmake-gui or ccmake
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if (USE_ADDRESS_SANITIZER)
    add_compile_options(-fsanitize=address -fsanitize-recover=address)
    add_link_options(-fsanitize=address -fsanitize-recover=address)
endif()

# Position-independent code required for linking into shared libraries (ROS 2 nodes)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(Eigen3 3.3 REQUIRED CONFIG)
find_package(TBB REQUIRED CONFIG)
find_package(robin REQUIRED CONFIG)
find_package(OpenMP REQUIRED COMPONENTS CXX)
include(cmake/CompilerOptions.cmake)

find_library(LZ4_LIBRARY lz4 REQUIRED)

# flann is consumed directly via `#include <flann/flann.hpp>` in our public
# headers (e.g. ROBINMatching.hpp). Historically it came in as a transitive
# include from ROBIN, but the installed ROBIN config does not propagate flann,
# so on systems where flann is not in default search paths (e.g. Homebrew on
# macOS at /opt/homebrew/include) the build fails. Declare it explicitly.
# Findflann.cmake (in cmake/) tries CONFIG mode first and falls back to
# manual discovery for distros that ship libflann-dev without a CMake config
# (notably Ubuntu 22.04).
find_package(flann REQUIRED)

set(TARGET_NAME kiss_matcher_core)
add_library(${TARGET_NAME} STATIC
    core/kiss_matcher/ROBINMatching.cpp
    core/kiss_matcher/FasterPFH.cpp
    core/kiss_matcher/KISSMatcher.cpp
    core/kiss_matcher/GncSolver.cpp
)
add_library(kiss_matcher::kiss_matcher_core ALIAS kiss_matcher_core)

target_link_libraries(${TARGET_NAME}
    PUBLIC
    Eigen3::Eigen
    robin::robin
    flann::flann_cpp
    OpenMP::OpenMP_CXX
    TBB::tbb
    ${LZ4_LIBRARY}
)

set_global_target_properties(${TARGET_NAME})

target_include_directories(${TARGET_NAME}
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core/
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/core>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

install(TARGETS ${TARGET_NAME}
    EXPORT ${PROJECT_NAME}-export
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

install(EXPORT ${PROJECT_NAME}-export
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
    NAMESPACE ${PROJECT_NAME}::
    FILE ${PROJECT_NAME}Targets.cmake
)

install(DIRECTORY core/kiss_matcher DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(FILES
    cmake/${PROJECT_NAME}Config.cmake
    cmake/Findflann.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
)
