cmake_minimum_required(VERSION 3.16)
project(detecting_person LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(PkgConfig REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

pkg_check_modules(GST REQUIRED IMPORTED_TARGET
  gstreamer-1.0
  gstreamer-app-1.0
  gstreamer-video-1.0
)

find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS /usr/include/aarch64-linux-gnu /usr/include
)
find_library(TENSORRT_LIB nvinfer
  HINTS /usr/lib/aarch64-linux-gnu /lib/aarch64-linux-gnu
)

find_path(CUDA_INCLUDE_DIR cuda_runtime.h
  HINTS /usr/local/cuda/include
)
find_library(CUDART_LIB cudart
  HINTS /usr/local/cuda/targets/sbsa-linux/lib /usr/local/cuda/lib64
)

if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIB)
  message(FATAL_ERROR "TensorRT headers or libnvinfer not found")
endif()
if(NOT CUDA_INCLUDE_DIR OR NOT CUDART_LIB)
  message(FATAL_ERROR "CUDA runtime headers or libcudart not found")
endif()

add_executable(Detecting_Person
  Detecting_Person.cpp
  camera.cpp
  yolo_trt.cpp
  web_preview.cpp
)
target_include_directories(Detecting_Person PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${OpenCV_INCLUDE_DIRS}
  ${TENSORRT_INCLUDE_DIR}
  ${CUDA_INCLUDE_DIR}
)
target_link_libraries(Detecting_Person PRIVATE
  ${OpenCV_LIBS}
  ${TENSORRT_LIB}
  ${CUDART_LIB}
  PkgConfig::GST
  Threads::Threads
)
target_compile_options(Detecting_Person PRIVATE -O2 -Wall -Wextra)

add_executable(Cocomo_Person Cocomo_Person.cpp)
target_include_directories(Cocomo_Person PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(Cocomo_Person PRIVATE Threads::Threads)
target_compile_options(Cocomo_Person PRIVATE -O2 -Wall -Wextra)
