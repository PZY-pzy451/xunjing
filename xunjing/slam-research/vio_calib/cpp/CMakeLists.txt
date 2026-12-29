cmake_minimum_required(VERSION 3.16)
project(xunjing_dyn_calib LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(DYN_CALIB_BUILD_CLI "Build dyn_calib_cli" ON)
option(DYN_CALIB_BUILD_JNI "Build libdyn_calib_jni.so (JNI; Android NDK)" OFF)

# Header-only Eigen3. Host: apt /usr/include/eigen3; Android: pass -DEIGEN3_INCLUDE_DIR=<path to dir containing Eigen/>.
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(TARGET Eigen3::Eigen)
  set(DYN_EIGEN_TARGET Eigen3::Eigen)
else()
  find_path(DYN_EIGEN_INCLUDE_DIR NAMES Eigen/Core
            HINTS ENV EIGEN3_INCLUDE_DIR
            PATHS /usr/include/eigen3 /usr/local/include/eigen3
                  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen"
                  "${CMAKE_CURRENT_SOURCE_DIR}/../../android/app/src/main/cpp/third_party/eigen"
            REQUIRED)
  message(STATUS "Eigen include: ${DYN_EIGEN_INCLUDE_DIR}")
endif()

add_library(dyn_calib_core STATIC src/dyn_calib.cpp)
target_include_directories(dyn_calib_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
if(TARGET Eigen3::Eigen)
  target_link_libraries(dyn_calib_core PUBLIC Eigen3::Eigen)
else()
  target_include_directories(dyn_calib_core PUBLIC "${DYN_EIGEN_INCLUDE_DIR}")
endif()
target_compile_options(dyn_calib_core PRIVATE -O2 -Wall -Wextra -Wno-unused-parameter)

if(DYN_CALIB_BUILD_CLI)
  add_executable(dyn_calib_cli cli/dyn_calib_cli.cpp)
  target_link_libraries(dyn_calib_cli PRIVATE dyn_calib_core)
  target_compile_options(dyn_calib_cli PRIVATE -O2 -Wall -Wextra)
endif()

if(DYN_CALIB_BUILD_JNI)
  add_library(dyn_calib_jni SHARED jni/dyn_calib_jni.cpp)
  target_link_libraries(dyn_calib_jni PRIVATE dyn_calib_core)
  target_compile_options(dyn_calib_jni PRIVATE -O2 -fvisibility=hidden -Wall -Wextra)
  # Android NDK CMake toolchain provides jni.h in the sysroot; link liblog for future logging use.
  if(ANDROID)
    find_library(ANDROID_LOG_LIB log)
    if(ANDROID_LOG_LIB)
      target_link_libraries(dyn_calib_jni PRIVATE ${ANDROID_LOG_LIB})
    endif()
  endif()
endif()
