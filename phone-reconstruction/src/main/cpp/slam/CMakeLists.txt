cmake_minimum_required(VERSION 3.22)
project(orbslam3 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ORB-SLAM3 (GPL-3.0), fetched at a pinned commit and patched by tools/third_party/fetch_orbslam3.sh:
# no Pangolin viewer, Boost serialization optional, a binary vocabulary loader, the active map's status
# for each frame, and a shutdown that joins the threads (tools/third_party/README.md lists the patches).
set(ORB_SLAM3_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ORB_SLAM3)
if(NOT EXISTS ${ORB_SLAM3_DIR}/src/System.cc)
    message(FATAL_ERROR "ORB-SLAM3 isn't fetched: run tools/third_party/fetch_orbslam3.sh")
endif()

option(ORBSLAM3_WITH_SERIALIZATION "Atlas save and load (needs Boost serialization and OpenSSL)" OFF)

if(ANDROID)
    # Eigen is header-only: fetch the release the Mac build uses (Homebrew's eigen@3 is 3.4.1, from
    # the same archive and hash), and use only its headers, without configuring its own project.
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    include(FetchContent)
    FetchContent_Declare(
        eigen
        URL https://gitlab.com/libeigen/eigen/-/archive/3.4.1/eigen-3.4.1.tar.gz
        URL_HASH SHA256=b93c667d1b69265cdb4d9f30ec21f8facbbe8b307cf34c0b9942834c6d4fdbe2
        SOURCE_SUBDIR headers-only
    )
    FetchContent_MakeAvailable(eigen)
    add_library(Eigen3::Eigen INTERFACE IMPORTED)
    target_include_directories(Eigen3::Eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})

    # OpenCV from the org.opencv:opencv package (the same 4.14.0 the app's Java code uses), through
    # its prefab. That exposes one library, opencv_java4, with every module, and no version file.
    find_package(OpenCV REQUIRED CONFIG)
    set(ORBSLAM3_OPENCV_CORE OpenCV::opencv_java4)
    set(ORBSLAM3_OPENCV OpenCV::opencv_java4)
else()
    if(APPLE)
        # Host build: Homebrew's eigen@3 and opencv@4 are keg-only. They match the Android versions
        # (Eigen 3.4, OpenCV 4.x); Homebrew's unversioned eigen and opencv are 5.x.
        list(APPEND CMAKE_PREFIX_PATH /opt/homebrew/opt/eigen@3 /opt/homebrew/opt/opencv@4)
    endif()
    find_package(Eigen3 3.4 REQUIRED NO_MODULE)
    find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc features2d calib3d)
    set(ORBSLAM3_OPENCV_CORE opencv_core)
    set(ORBSLAM3_OPENCV opencv_core opencv_imgproc opencv_features2d opencv_calib3d)
endif()
find_package(Threads REQUIRED)

# The upstream code is built as is, so its warnings are not ours to fix.
set(ORBSLAM3_UPSTREAM_OPTIONS -w)

# DBoW2: the bag-of-words vocabulary (BSD). Also used alone by the vocabulary converter.
add_library(orbslam3_dbow2 STATIC
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DBoW2/BowVector.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DBoW2/FORB.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DBoW2/FeatureVector.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DBoW2/ScoringObject.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DUtils/Random.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DUtils/Timestamp.cpp
)
target_include_directories(orbslam3_dbow2 SYSTEM PUBLIC ${ORB_SLAM3_DIR} ${ORB_SLAM3_DIR}/include)
target_link_libraries(orbslam3_dbow2 PUBLIC ${ORBSLAM3_OPENCV_CORE})

# g2o: graph optimisation (BSD), ORB-SLAM3's trimmed copy.
add_library(orbslam3_g2o STATIC
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/types/types_sba.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/types/types_six_dof_expmap.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/types/types_seven_dof_expmap.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/hyper_graph_action.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/hyper_graph.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/marginal_covariance_cholesky.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/matrix_structure.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/batch_stats.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/parameter.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/cache.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimizable_graph.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/solver.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimization_algorithm_factory.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/estimate_propagator.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/factory.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/sparse_optimizer.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/hyper_dijkstra.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/parameter_container.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimization_algorithm.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimization_algorithm_with_hessian.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/optimization_algorithm_gauss_newton.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/jacobian_workspace.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/robust_kernel.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/robust_kernel_factory.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/robust_kernel_impl.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/timeutil.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/os_specific.c
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/string_tools.cpp
    ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/property.cpp
)
target_include_directories(orbslam3_g2o SYSTEM PUBLIC ${ORB_SLAM3_DIR})
target_compile_definitions(orbslam3_g2o PRIVATE UNIX)
target_link_libraries(orbslam3_g2o PUBLIC Eigen3::Eigen)

# ORB-SLAM3 itself, without the viewer (Viewer.cc, MapDrawer.cc).
add_library(orbslam3_core STATIC
    ${ORB_SLAM3_DIR}/src/System.cc
    ${ORB_SLAM3_DIR}/src/Tracking.cc
    ${ORB_SLAM3_DIR}/src/LocalMapping.cc
    ${ORB_SLAM3_DIR}/src/LoopClosing.cc
    ${ORB_SLAM3_DIR}/src/ORBextractor.cc
    ${ORB_SLAM3_DIR}/src/ORBmatcher.cc
    ${ORB_SLAM3_DIR}/src/FrameDrawer.cc
    ${ORB_SLAM3_DIR}/src/Converter.cc
    ${ORB_SLAM3_DIR}/src/MapPoint.cc
    ${ORB_SLAM3_DIR}/src/KeyFrame.cc
    ${ORB_SLAM3_DIR}/src/Atlas.cc
    ${ORB_SLAM3_DIR}/src/Map.cc
    ${ORB_SLAM3_DIR}/src/Optimizer.cc
    ${ORB_SLAM3_DIR}/src/Frame.cc
    ${ORB_SLAM3_DIR}/src/KeyFrameDatabase.cc
    ${ORB_SLAM3_DIR}/src/Sim3Solver.cc
    ${ORB_SLAM3_DIR}/src/ImuTypes.cc
    ${ORB_SLAM3_DIR}/src/G2oTypes.cc
    ${ORB_SLAM3_DIR}/src/CameraModels/Pinhole.cpp
    ${ORB_SLAM3_DIR}/src/CameraModels/KannalaBrandt8.cpp
    ${ORB_SLAM3_DIR}/src/OptimizableTypes.cpp
    ${ORB_SLAM3_DIR}/src/MLPnPsolver.cpp
    ${ORB_SLAM3_DIR}/src/GeometricTools.cc
    ${ORB_SLAM3_DIR}/src/TwoViewReconstruction.cc
    ${ORB_SLAM3_DIR}/src/Config.cc
    ${ORB_SLAM3_DIR}/src/Settings.cc
)
# SYSTEM, so our own code built with -Wall doesn't warn about upstream headers.
target_include_directories(orbslam3_core SYSTEM PUBLIC
    ${ORB_SLAM3_DIR}
    ${ORB_SLAM3_DIR}/include
    ${ORB_SLAM3_DIR}/include/CameraModels
    ${ORB_SLAM3_DIR}/Thirdparty/Sophus
)
target_link_libraries(orbslam3_core PUBLIC
    orbslam3_dbow2 orbslam3_g2o Eigen3::Eigen ${ORBSLAM3_OPENCV} Threads::Threads
)
if(ORBSLAM3_WITH_SERIALIZATION)
    find_package(Boost REQUIRED CONFIG COMPONENTS serialization)
    find_package(OpenSSL REQUIRED)
    # Public: it changes what the headers declare.
    target_compile_definitions(orbslam3_core PUBLIC ORBSLAM3_WITH_SERIALIZATION)
    target_link_libraries(orbslam3_core PUBLIC Boost::serialization OpenSSL::Crypto)
endif()

foreach(target orbslam3_dbow2 orbslam3_g2o orbslam3_core)
    target_compile_options(${target} PRIVATE ${ORBSLAM3_UPSTREAM_OPTIONS})
    # Linked into the JNI shared library on Android.
    set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()

if(ANDROID)
    # liborbslam3_jni.so: the JNI bridge to com.example.reconstruction.tracking.NativeSlam.
    add_library(orbslam3_jni SHARED slam_jni.cpp)
    target_compile_options(orbslam3_jni PRIVATE -Wall -Wextra)
    target_link_libraries(orbslam3_jni PRIVATE orbslam3_core log)
else()
    # ORBvoc.txt -> ORBvoc.bin, run once by tools/third_party/fetch_orbslam3.sh.
    add_executable(bin_vocabulary ${ORB_SLAM3_DIR}/Tools/bin_vocabulary.cc)
    target_compile_options(bin_vocabulary PRIVATE ${ORBSLAM3_UPSTREAM_OPTIONS})
    target_link_libraries(bin_vocabulary PRIVATE orbslam3_dbow2)

    # Runs a EuRoC sequence in monocular-inertial mode and writes the trajectory (TUM format).
    find_package(OpenCV 4 REQUIRED COMPONENTS imgcodecs)
    add_executable(run_euroc_mono_inertial tools/run_euroc_mono_inertial.cpp)
    target_compile_options(run_euroc_mono_inertial PRIVATE -Wall -Wextra)
    target_link_libraries(run_euroc_mono_inertial PRIVATE orbslam3_core opencv_imgcodecs)
endif()
