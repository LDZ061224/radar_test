# find_package(OpenCV REQUIRED)
# find_package(PCL REQUIRED COMPONENTS common io kdtree segmentation)
# find_package(VTK)
# find_package(glog REQUIRED)
# find_package(livox_sdk REQUIRED)
# find_library(LIVOX_SDK_LIBRARY liblivox_sdk_static.a /usr/local/lib)
# # set(livox_sdk /home/lzc/Livox-SDK-master)
# # find_package(livox_sdk REQUIRED)
# set(LIVOX_SDK_PATH "/home/lzc/Livox-SDK-master/sdk_core")
# # link_directories(${LIVOX_SDK_PATH}/lib)
# include_directories(${LIVOX_SDK_PATH}/include)

# # find_library(LIVOX_SDK_LIBRARY liblivox_sdk_static.a /usr/local/lib   /usr/local/include)
# add_library(livox SHARED
#         livox.cpp
# )

# target_include_directories(livox PUBLIC
#     ${OpenCV_INCLUDE_DIRS}
#     ${PCL_INCLUDE_DIRS}
#     ${PROJECT_SOURCE_DIR}/src
#     ${LIVOX_SDK_PATH}/include
#     ${livox_sdk_INCLUDE_DIRS}
# )

# target_link_libraries(livox PUBLIC
#     ${OpenCV_LIBS}
#     ${PCL_LIBRARIES}
#     ${livox_sdk_LIBRARIES}
#     ${GLOG_LIBRARY}
#     glog::glog
#     /usr/local/include

#     -lpthread
#     -lrt
# )

cmake_minimum_required(VERSION 3.5)
project(MyProject)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()


# Find dependencies
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io kdtree segmentation)
find_package(VTK)
find_package(glog REQUIRED)

# Manually specify Livox SDK path
set(LIVOX_SDK_PATH "/home/lzc/Livox-SDK-master")
set(LIVOX_SDK_LIB_PATH "${LIVOX_SDK_PATH}/build/sdk_core")
set(LIVOX_SDK_INCLUDE_PATH "${LIVOX_SDK_PATH}/sdk_core/include")

# Include directories
include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/src
    ${LIVOX_SDK_INCLUDE_PATH}
)

# Add custom library
add_library(livox SHARED
    livox.cpp
)

# Link directories
link_directories(${LIVOX_SDK_LIB_PATH})

# Link libraries
target_link_libraries(livox PUBLIC
    ${OpenCV_LIBS}
    ${PCL_LIBRARIES}
    ${GLOG_LIBRARY}
    glog::glog
    livox_sdk_static  # Link the static library
    -lpthread
    -lrt
)
