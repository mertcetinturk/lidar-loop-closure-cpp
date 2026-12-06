cmake_minimum_required(VERSION 3.23)

project(final_project LANGUAGES CXX)

option(
    USE_SYSTEM_EIGEN3
    "Use the system-installed Eigen3 instead of fetching it"
    OFF
)

include(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/find_dependencies.cmake)

add_library(dataloader STATIC
    dataloader/dataloader.cpp
    dataloader/dataloader.hpp
)

target_include_directories(dataloader
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/dataloader
)

target_link_libraries(dataloader
    PUBLIC
        Eigen3::Eigen
        #kiss_icp
)

target_compile_features(dataloader
    PUBLIC
        cxx_std_17
)

target_compile_options(dataloader
    PRIVATE
        -Wall
        -Wextra
        -Werror
)

###############################

add_library(odometry STATIC
    odometry/odometry.cpp
    odometry/odometry.hpp
)

target_include_directories(odometry
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/odometry
)

target_link_libraries(odometry
    PUBLIC
        Eigen3::Eigen
        kiss_icp_pipeline
)

target_compile_features(odometry
    PUBLIC
        cxx_std_17
)

target_compile_options(odometry
    PRIVATE
        -Wall
        -Wextra
        -Werror
)

##############################

add_library(scan_context STATIC
    scan_context/scan_context.cpp
    scan_context/scan_context.hpp
)

target_include_directories(scan_context
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/scan_context
)

target_link_libraries(scan_context
    PUBLIC
        Eigen3::Eigen
)

target_compile_features(scan_context
    PUBLIC
        cxx_std_17
)

target_compile_options(scan_context
    PRIVATE
        -Wall
        -Wextra
        -Werror
)

###############################
add_executable(loop_closure
    main.cpp
)

target_link_libraries(loop_closure
    PRIVATE
        dataloader
        odometry
        scan_context
)

target_compile_options(loop_closure
    PRIVATE
        -Wall
        -Wextra
        -Werror
)
