# CMake project for libxunjing_slam.so (arm64-v8a release, C++17) v0.3.0.
#
# v0.2.0: synthetic stereo-inertial-iekf engine linked (third_party/slam + Eigen).
# v0.3.0: adds the self-developed feature-based stereo VO (third_party/stereo_vo,
#         copied verbatim from xunjing/slam-research/vio_eval/stereo_vo/src/stereo_vo.cpp)
#         using the OpenCV 4.10.0 Android SDK (shared libopencv_java4.so + c++_shared).
#         OpenCV SDK lives in <workspace>/.toolchains/opencv-android-sdk (see README_FEATURE_VO_ANDROID.md).
#         The upstream stereo_vo CLI entry is compiled as xunjing_stereo_vo_main via
#         -Dmain=xunjing_stereo_vo_main; no algorithm changes.
#
# Built through Android Gradle Plugin externalNativeBuild:
#   ./gradlew :app:assembleRelease
# Optional host-side metadata test:
#   cmake -S . -B build-host -DXUNJING_BUILD_HOST_TESTS=ON && cmake --build build-host
cmake_minimum_required(VERSION 3.22.1)
project(xunjing_slam VERSION 2.0.0 LANGUAGES CXX)

# Passed explicitly by app/build.gradle:
#   -DXUNJING_VERSION=0.3.0 -DXUNJING_ENGINE_VERSION=0.1.0 -DXUNJING_OPENCV_VERSION=4.10.0
#   -DXUNJING_BUILD_TYPE=release|debug -DANDROID_STL=c++_shared
set(XUNJING_VERSION "2.0.0" CACHE STRING "Version reported by nativeInfo()")
set(XUNJING_BUILD_TYPE "release" CACHE STRING "Build type reported by nativeInfo()")
set(XUNJING_ENGINE_VERSION "0.1.0" CACHE STRING "Version of the linked stereo-inertial-iekf engine")
set(XUNJING_OPENCV_VERSION "4.10.0" CACHE STRING "OpenCV Android SDK version linked for stereo_vo")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(XUNJING_SLAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/slam")
set(XUNJING_EIGEN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen")
set(XUNJING_VO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/stereo_vo")
# Default OpenCV SDK location: <workspace>/.toolchains/opencv-android-sdk/OpenCV-android-sdk/sdk/native
set(XUNJING_OPENCV_SDK "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../.toolchains/opencv-android-sdk/OpenCV-android-sdk/sdk/native"
    CACHE PATH "OpenCV Android SDK native dir (jni/include + libs/<abi>)")
get_filename_component(XUNJING_OPENCV_SDK "${XUNJING_OPENCV_SDK}" ABSOLUTE)
# Target ABI: arm64-v8a for the user release; x86_64 only for -PbenchX86 native emulator benchmark.
set(XUNJING_TARGET_ABI "arm64-v8a" CACHE STRING "Target ABI (arm64-v8a or x86_64)")
set(XUNJING_OPENCV_LIB "${XUNJING_OPENCV_SDK}/libs/${XUNJING_TARGET_ABI}/libopencv_java4.so")

if(NOT EXISTS "${XUNJING_OPENCV_SDK}/jni/include/opencv2/core.hpp")
    message(FATAL_ERROR "OpenCV Android SDK headers not found under XUNJING_OPENCV_SDK=${XUNJING_OPENCV_SDK}. "
                        "Extract opencv-4.10.0-android-sdk.zip into <workspace>/.toolchains/opencv-android-sdk/ "
                        "(see README_FEATURE_VO_ANDROID.md).")
endif()
if(NOT EXISTS "${XUNJING_OPENCV_LIB}")
    message(FATAL_ERROR "OpenCV Android shared library not found: ${XUNJING_OPENCV_LIB} (XUNJING_TARGET_ABI=${XUNJING_TARGET_ABI})")
endif()

# ---------------------------------------------------------------------------
# Synthetic stereo-inertial-iekf research engine (v0.2.0; copied snapshot).
# Pure C++17 + Eigen; no OpenCV. Exceptions/RTTI enabled for this target.
# ---------------------------------------------------------------------------
add_library(xunjing_slam_engine STATIC
    ${XUNJING_SLAM_ROOT}/src/fusion/engine.cpp
    ${XUNJING_SLAM_ROOT}/src/vision/sgbm_stereo.cpp)

target_include_directories(xunjing_slam_engine SYSTEM PUBLIC
    ${XUNJING_EIGEN_ROOT}
    ${XUNJING_SLAM_ROOT}/include)

target_compile_features(xunjing_slam_engine PUBLIC cxx_std_17)
target_compile_options(xunjing_slam_engine PRIVATE
    -ffunction-sections -fdata-sections)
set_target_properties(xunjing_slam_engine PROPERTIES
    POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# Self-developed feature stereo VO (upstream stereo_vo.cpp, verbatim) +
# OpenCV 4.10.0 Android SDK shared library. No -Werror on copied upstream code.
# ---------------------------------------------------------------------------
add_library(xunjing_stereo_vo STATIC
    ${XUNJING_VO_ROOT}/stereo_vo.cpp)

# Rename the upstream CLI entry so our JNI bridge can call it in-process.
set_source_files_properties(${XUNJING_VO_ROOT}/stereo_vo.cpp PROPERTIES
    COMPILE_DEFINITIONS "main=xunjing_stereo_vo_main")

target_include_directories(xunjing_stereo_vo SYSTEM PRIVATE
    ${XUNJING_EIGEN_ROOT}
    ${XUNJING_OPENCV_SDK}/jni/include)

target_compile_features(xunjing_stereo_vo PUBLIC cxx_std_17)
target_compile_options(xunjing_stereo_vo PRIVATE
    -ffunction-sections -fdata-sections -Wall -Wextra)
set_target_properties(xunjing_stereo_vo PROPERTIES
    POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# libxunjing_slam.so: metadata + JNI bridges (synthetic engine + feature VO)
# + native VO evaluation. Links the OpenCV shared library; AGP packages
# libopencv_java4.so from app/src/main/jniLibs/arm64-v8a and libc++_shared.so
# (ANDROID_STL=c++_shared set by app/build.gradle).
# ---------------------------------------------------------------------------
add_library(xunjing_slam SHARED
    src/native_info.cpp
    src/jni_bridge.cpp
    src/slam_bridge.cpp
    src/vo_eval.cpp
    src/vo_bridge.cpp)

target_include_directories(xunjing_slam PUBLIC include)
target_include_directories(xunjing_slam SYSTEM PRIVATE ${XUNJING_EIGEN_ROOT})

target_compile_definitions(xunjing_slam PRIVATE
    XUNJING_VERSION="${XUNJING_VERSION}"
    XUNJING_BUILD_TYPE="${XUNJING_BUILD_TYPE}"
    XUNJING_ENGINE_VERSION="${XUNJING_ENGINE_VERSION}"
    XUNJING_OPENCV_VERSION="${XUNJING_OPENCV_VERSION}")

# Only our own bridge sources use -Werror; copied research/VO sources don't.
target_compile_options(xunjing_slam PRIVATE
    -Wall -Wextra -Wpedantic -Werror
    -ffunction-sections -fdata-sections)

target_link_libraries(xunjing_slam PRIVATE
    xunjing_slam_engine
    xunjing_stereo_vo
    "${XUNJING_OPENCV_LIB}")

target_link_options(xunjing_slam PRIVATE
    -Wl,--gc-sections
    -Wl,-z,max-page-size=16384
    -Wl,--build-id=sha1
    # Hide symbols from static libc++/libc++abi, engine and stereo_vo archives so
    # only our JNI entry points are exported from the release .so.
    -Wl,--exclude-libs,ALL)

if(XUNJING_BUILD_TYPE STREQUAL "release")
    # Deliverable is a stripped release .so; debug symbols are not shipped.
    target_link_options(xunjing_slam PRIVATE -Wl,--strip-all)
endif()

set_target_properties(xunjing_slam PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    OUTPUT_NAME "xunjing_slam")

# ---------------------------------------------------------------------------
# v2.0.0 libmono_slam.so: PURE MONOCULAR, IMU-FREE real-time SLAM support.
#   * self-developed mono_vo engine (task-15, xunjing/slam-research/mono_vo)
#   * YOLO COCO-80 detector (task-17, xunjing/slam-research/semantic_mvp,
#     OpenCV DNN, YOLOv8n-320 ONNX bundled in assets)
#   * JNI bridges: MonoSlamEngine (float[] binary pack, no JSON per frame),
#     MonoYolo (async detection from a separate Java executor thread).
# The v1 libxunjing_slam.so above is kept untouched for Studio/classic/old SLAM.
# ---------------------------------------------------------------------------
set(XUNJING_MONO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/mono_vo")
set(XUNJING_SEMANTIC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/semantic")

add_library(mono_slam SHARED
    stream_vio.cpp
    mono_slam_jni.cpp
    yolo_jni.cpp
    klt_relrot_jni.cpp
    loop_closure_jni.cpp
    semantic_seg_core.cpp
    semantic_seg_jni.cpp
    ${XUNJING_MONO_ROOT}/src/mono_vo_loop_closure.cpp
    ${XUNJING_MONO_ROOT}/src/mono_vo_engine.cpp
    ${XUNJING_SEMANTIC_ROOT}/src/yolo_detector.cpp)

target_include_directories(mono_slam PRIVATE
    ${XUNJING_MONO_ROOT}/include
    ${XUNJING_SEMANTIC_ROOT}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/onnxruntime/include  # v27: ORT NNAPI/CPU for semantic 2D
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/slam/include)  # v24.1: ikd-Tree online map index
target_include_directories(mono_slam SYSTEM PRIVATE
    ${XUNJING_OPENCV_SDK}/jni/include
    ${XUNJING_EIGEN_ROOT})  # v6.0: mono_vo 2.0.0 BA uses Eigen3 header-only
target_compile_features(mono_slam PRIVATE cxx_std_17)
target_compile_definitions(mono_slam PRIVATE
    XUNJING_VERSION="${XUNJING_VERSION}"
    XUNJING_OPENCV_VERSION="${XUNJING_OPENCV_VERSION}"
    XUNJING_HAVE_ORT=1)
target_compile_options(mono_slam PRIVATE
    -O2 -ffunction-sections -fdata-sections
    -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -Wno-sign-compare)
target_link_libraries(mono_slam PRIVATE
    "${XUNJING_OPENCV_LIB}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../jniLibs/${ANDROID_ABI}/libonnxruntime.so"  # v27 ORT Android 1.19.2
    log)
target_link_options(mono_slam PRIVATE
    -Wl,--gc-sections
    -Wl,-z,max-page-size=16384
    -Wl,--build-id=sha1
    -Wl,--exclude-libs,ALL
    -Wl,--strip-all)
set_target_properties(mono_slam PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    OUTPUT_NAME "mono_slam")

# ---------------------------------------------------------------------------
# v24-A libcharuco_calib.so: in-app ChArUco monocular intrinsics + per-frame
# board pose (OpenCV 4.10 objdetect/aruco + calib3d).  Rotation-only hand-eye
# and profile writing live in CharucoCalibActivity.java (OnDeviceHandEye).
# New target only; no existing target/flag is modified.
# ---------------------------------------------------------------------------
add_library(charuco_calib SHARED
    charuco_core.cpp
    charuco_jni.cpp)

target_include_directories(charuco_calib SYSTEM PRIVATE
    ${XUNJING_OPENCV_SDK}/jni/include)
target_compile_features(charuco_calib PRIVATE cxx_std_17)
target_compile_definitions(charuco_calib PRIVATE
    XUNJING_VERSION="${XUNJING_VERSION}"
    XUNJING_OPENCV_VERSION="${XUNJING_OPENCV_VERSION}")
target_compile_options(charuco_calib PRIVATE
    -O2 -ffunction-sections -fdata-sections
    -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -Wno-sign-compare)
target_link_libraries(charuco_calib PRIVATE
    "${XUNJING_OPENCV_LIB}"
    log)
target_link_options(charuco_calib PRIVATE
    -Wl,--gc-sections
    -Wl,-z,max-page-size=16384
    -Wl,--build-id=sha1
    -Wl,--exclude-libs,ALL
    -Wl,--strip-all)
set_target_properties(charuco_calib PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    OUTPUT_NAME "charuco_calib")

# ---------------------------------------------------------------------------
# Optional workstation-side unit test for the C++ metadata layer.
# Off during the Android build; does not require JNI/OpenCV/the engines.
# ---------------------------------------------------------------------------
option(XUNJING_BUILD_HOST_TESTS "Build the host-side nativeInfo test" OFF)
if(XUNJING_BUILD_HOST_TESTS)
    enable_testing()
    add_executable(host_native_info_test
        tests/host_native_info_test.cpp
        src/native_info.cpp)
    target_include_directories(host_native_info_test PRIVATE include)
    target_compile_definitions(host_native_info_test PRIVATE
        XUNJING_VERSION="${XUNJING_VERSION}"
        XUNJING_BUILD_TYPE="host-test"
        XUNJING_ENGINE_VERSION="${XUNJING_ENGINE_VERSION}"
        XUNJING_OPENCV_VERSION="${XUNJING_OPENCV_VERSION}")
    target_compile_options(host_native_info_test PRIVATE
        -Wall -Wextra -Wpedantic -Werror
        -ffunction-sections -fdata-sections)
    target_link_options(host_native_info_test PRIVATE -Wl,--gc-sections)
    add_test(NAME host_native_info_test COMMAND host_native_info_test)
endif()
