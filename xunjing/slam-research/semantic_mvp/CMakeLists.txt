cmake_minimum_required(VERSION 3.16)
project(xunjing_semantic_yolo VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# For the host build, point OpenCV_DIR at the minimal OpenCV 4.10 installed by
# scripts/build_opencv410_wsl.sh:
#   cmake -S . -B build-cmake -DOpenCV_DIR=/opt/opencv-4.10.0/lib/cmake/opencv4
#   cmake --build build-cmake -j2
find_package(OpenCV 4.8 REQUIRED COMPONENTS core imgproc imgcodecs dnn)
find_package(Threads REQUIRED)
message(STATUS "OpenCV ${OpenCV_VERSION} from ${OpenCV_DIR}")

# Reusable detector library. On Android this same source/header pair can be
# compiled with the OpenCV 4.10 Android SDK (libopencv_java4.so); see
# INTEGRATION_ANDROID.md.
add_library(xunjing_yolo STATIC src/yolo_detector.cpp)
target_include_directories(xunjing_yolo PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(xunjing_yolo PUBLIC ${OpenCV_LIBS})
set_target_properties(xunjing_yolo PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(yolo_cli tools/yolo_cli.cpp)
target_link_libraries(yolo_cli PRIVATE xunjing_yolo)
target_compile_options(yolo_cli PRIVATE -Wall -Wextra)

add_executable(test_yolo tests/test_yolo.cpp)
target_link_libraries(test_yolo PRIVATE xunjing_yolo Threads::Threads)
target_compile_options(test_yolo PRIVATE -Wall -Wextra)
