cmake_minimum_required(VERSION 3.16)
project(xunjing_vio_minimal LANGUAGES CXX)

# task-11: self-developed minimal stereo feature-reprojection VO/VIO prototype.
# Lives entirely under xunjing/slam-research/vio_eval; does not modify or link
# any other project directory's build.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d video)
message(STATUS "OpenCV ${OpenCV_VERSION}: ${OpenCV_LIBS}")

# Eigen3 (header-only) for small pose/rotation maths.
find_package(Eigen3 3.3 QUIET NO_MODULE)
set(VIO_EIGEN_TARGET "")
if(TARGET Eigen3::Eigen)
  set(VIO_EIGEN_TARGET Eigen3::Eigen)
else()
  find_path(VIO_EIGEN3_INCLUDE_DIR NAMES Eigen/Core
            PATHS /usr/include/eigen3 /usr/local/include/eigen3 REQUIRED)
endif()

add_executable(stereo_vo src/stereo_vo.cpp)
target_include_directories(stereo_vo SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
if(VIO_EIGEN_TARGET)
  target_link_libraries(stereo_vo PRIVATE ${OpenCV_LIBS} ${VIO_EIGEN_TARGET})
else()
  target_include_directories(stereo_vo SYSTEM PRIVATE ${VIO_EIGEN3_INCLUDE_DIR})
  target_link_libraries(stereo_vo PRIVATE ${OpenCV_LIBS})
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(stereo_vo PRIVATE -Wall -Wextra)
endif()

# Optional: loose-coupled VIO (IMU prediction + VO pose measurement update).
# Uses only headers of stereo-inertial-iekf (read-only include path); does not
# modify or rebuild that project.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../stereo-inertial-iekf/include/xunjing/slam/imu/imu_propagation.hpp"
   AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/vio_loose.cpp")
  add_executable(vio_loose src/vio_loose.cpp)
  target_include_directories(vio_loose PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../stereo-inertial-iekf/include")
  target_include_directories(vio_loose SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
  if(VIO_EIGEN_TARGET)
    target_link_libraries(vio_loose PRIVATE ${OpenCV_LIBS} ${VIO_EIGEN_TARGET})
  else()
    target_include_directories(vio_loose SYSTEM PRIVATE ${VIO_EIGEN3_INCLUDE_DIR})
    target_link_libraries(vio_loose PRIVATE ${OpenCV_LIBS})
  endif()
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(vio_loose PRIVATE -Wall -Wextra)
  endif()
  message(STATUS "vio_loose target enabled (uses stereo-inertial-iekf IMU headers read-only)")
else()
  message(STATUS "vio_loose target skipped (stereo-inertial-iekf headers not found)")
endif()
