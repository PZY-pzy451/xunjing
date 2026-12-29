cmake_minimum_required(VERSION 3.18)
project(dense_ondevice LANGUAGES CXX)

# On-device v5 dense reconstruction library (task-29).
# Recommended Android integration: copy prebuilt/<abi>/libdense_ondevice.so to
# app/src/main/jniLibs/<abi>/ (android-build already packages libopencv_java4.so
# and libc++_shared.so).  This CMake project is for rebuilding from source with
# the NDK / OpenCV Android SDK:
#
#   cmake -S . -B build/android-x86_64 -DCMAKE_TOOLCHAIN_FILE=<ndk>/build/cmake/android.toolchain.cmake \
#         -DANDROID_ABI=x86_64 -DANDROID_PLATFORM=android-29 \
#         -DXUNJING_OPENCV_SDK=<opencv-android-sdk>/sdk/native
#   cmake --build build/android-x86_64
#
# Output is libdense_ondevice.so; it links dynamically against libopencv_java4.so
# (OpenCV 4.10 Android SDK) and libc++_shared.so — no extra libraries bundled.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(XUNJING_OPENCV_SDK
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.toolchains/opencv-android-sdk/OpenCV-android-sdk/sdk/native"
    CACHE PATH "OpenCV Android SDK native dir (jni/include + libs/<abi>)")
get_filename_component(XUNJING_OPENCV_SDK "${XUNJING_OPENCV_SDK}" ABSOLUTE)

if(NOT ANDROID_ABI)
  set(ANDROID_ABI "x86_64")
endif()
set(OPENCV_LIB "${XUNJING_OPENCV_SDK}/libs/${ANDROID_ABI}/libopencv_java4.so")
if(NOT EXISTS "${OPENCV_LIB}")
  message(FATAL_ERROR "libopencv_java4.so not found: ${OPENCV_LIB} (set ANDROID_ABI / XUNJING_OPENCV_SDK)")
endif()

add_library(dense_ondevice SHARED
  src/dense_ondevice.cpp
  src/ondevice_jni.cpp)
target_compile_definitions(dense_ondevice PRIVATE XUNJING_ONDEVICE_NO_MAIN)
target_include_directories(dense_ondevice PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${XUNJING_OPENCV_SDK}/jni/include)
target_compile_options(dense_ondevice PRIVATE
  -O2 -Wall -Wextra -Wno-deprecated-declarations -Wno-unused-function
  -fvisibility=hidden)
target_link_libraries(dense_ondevice PRIVATE "${OPENCV_LIB}")
set_target_properties(dense_ondevice PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  OUTPUT_NAME dense_ondevice)

# Host CLI build (WSL/Linux, OpenCV 4.10 at /opt/opencv-4.10.0):
#   cmake -S . -B build/host -DXUNJING_BUILD_HOST_CLI=ON -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/host
option(XUNJING_BUILD_HOST_CLI "Build host CLI (Linux, OpenCV 4.10 at /opt/opencv-4.10.0)" OFF)
set(XUNJING_HOST_OPENCV_PREFIX "/tmp/ocv410_align_install" CACHE PATH "Host OpenCV 4.10 install prefix (needs core,imgproc,imgcodecs,dnn,features2d,calib3d,flann)")
if(XUNJING_BUILD_HOST_CLI)
  add_executable(dense_ondevice_cli src/dense_ondevice.cpp)
  target_include_directories(dense_ondevice_cli PRIVATE src ${XUNJING_HOST_OPENCV_PREFIX}/include/opencv4)
  target_link_directories(dense_ondevice_cli PRIVATE ${XUNJING_HOST_OPENCV_PREFIX}/lib)
  target_link_libraries(dense_ondevice_cli PRIVATE opencv_dnn opencv_features2d opencv_calib3d opencv_flann opencv_imgcodecs opencv_imgproc opencv_core)
  set_target_properties(dense_ondevice_cli PROPERTIES BUILD_RPATH "${XUNJING_HOST_OPENCV_PREFIX}/lib")
endif()
