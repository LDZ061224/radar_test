cmake_minimum_required(VERSION 3.20)
project(detector_project LANGUAGES CXX CUDA)

# set(CMAKE_CXX_STANDARD 20)
# set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)  # 禁用 GNU 扩展，避免特性检测
# set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

find_package(TensorRT REQUIRED VERSION 8.6)
find_package(OpenCV REQUIRED)
find_package(CUDAToolkit REQUIRED VERSION 12.4)
find_package(TBB REQUIRED)

add_library(detector SHARED
    detector.cpp
    detector.cu
)

target_include_directories(detector PUBLIC
    ${OpenCV_INCLUDE_DIRS}
    ${TensorRT_INCLUDE_DIRS}
    ${CUDAToolkit_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/src
)

target_link_libraries(detector PUBLIC
    ${OpenCV_LIBS}
    CUDA::cudart
    ${TensorRT_LIBRARIES}
    TBB::tbb
    robot
)