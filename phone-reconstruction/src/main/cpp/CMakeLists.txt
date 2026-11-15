cmake_minimum_required(VERSION 3.22)
project(recon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(RECON_BUILD_TESTS "Build the GoogleTest suite (host builds only)" OFF)

find_package(Threads REQUIRED)

# Portable fusion core: depth filtering, the voxel-hashed TSDF and point extraction.
# No Android dependencies, so the same code builds and is tested on the Mac.
add_library(recon_core STATIC
    recon/depth_filter.cpp
    recon/tsdf_volume.cpp
)
target_include_directories(recon_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(recon_core PUBLIC Threads::Threads)
target_compile_options(recon_core PRIVATE -Wall -Wextra)
# Linked into the JNI shared library on Android.
set_target_properties(recon_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(ANDROID)
    # librecon.so: the JNI bridge to com.example.reconstruction.fusion.NativeFusion.
    add_library(recon SHARED jni_bridge.cpp)
    target_compile_options(recon PRIVATE -Wall -Wextra)
    target_link_libraries(recon recon_core log)

    # liborbslam3_jni.so: ORB-SLAM3 (GPL-3.0) behind com.example.reconstruction.tracking.NativeSlam.
    add_subdirectory(slam)
endif()

if(RECON_BUILD_TESTS)
    # Use the archive's extraction time for file timestamps, so the fetch rebuilds cleanly.
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    include(FetchContent)
    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.tar.gz
    )
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)

    enable_testing()
    add_executable(recon_tests
        tests/depth_filter_test.cpp
        tests/tsdf_volume_test.cpp
    )
    target_compile_options(recon_tests PRIVATE -Wall -Wextra)
    target_link_libraries(recon_tests PRIVATE recon_core GTest::gtest_main)

    include(GoogleTest)
    gtest_discover_tests(recon_tests)
endif()
