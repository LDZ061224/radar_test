cmake_minimum_required(VERSION 3.10)
project(sample LANGUAGES CUDA CXX)
# find_package(cnpy REQUIRED)
find_library(SERIAL_LIBRARIES serial)
find_package(fmt REQUIRED)
find_package(Open3D REQUIRED)  
find_package (PCL 1.12 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(VTK REQUIRED)
include_directories(${VTK_INCLUDE_DIRS})
# 在CMake中关闭LTO
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
set(PCL_INCLUDE_DIRS /usr/local/include/pcl-1.12)
# set(MV_CAMERA_LIB "/opt/MVS/lib/64/libMvCameraControl.so")
# link_directories(/usr/lib/x86_64-linux-gnu)
# find_library(PCL_IO_LIBRARY pcl_io HINTS /usr/lib/x86_64-linux-gnu)
# if(NOT PCL_IO_LIBRARY)
#     message(FATAL_ERROR "pcl_io library not found!")
# endif()
# find_library(LIBUSB_LIBRARY usb-1.0 HINTS /usr/lib/x86_64-linux-gnu)
# if(NOT LIBUSB_LIBRARY)
#     message(FATAL_ERROR "libusb library not found!")
# endif()
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
# add_compile_definitions(_GLIBCXX_USE_CXX11_ABI=1)
# add_executable(sample main.cpp)
#add_definitions(-D_GLIBCXX_USE_CXX11_ABI=0)
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -D_GLIBCXX_USE_CXX11_ABI=0")
# set(CMAKE_INSTALL_RPATH "/opt/MVS/lib/64;/opt/MVS/lib/32;/usr/lib/x86_64-linux-gnu")
# set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(MV_CAMERA_LIB "/opt/MVS/lib/64/libMvCameraControl.so")
if(NOT EXISTS ${MV_CAMERA_LIB})
    message(FATAL_ERROR "迈威相机库不存在：${MV_CAMERA_LIB}，请检查SDK路径！")
endif()
include_directories(hikvision_camera/include hikvision_camera/hikvisioncamera.h)
include_directories("/usr/include/libserial") 
add_executable(sample 
    main.cpp
    ThreadControl.cpp
    sample_radar.cpp
    hikvision_camera/hikvisioncamera.cpp
)
include_directories(
    /usr/local/include
    ${PCL_INCLUDE_DIRS}
) 

target_link_libraries(sample PRIVATE
    detector
    locator
    tracker
    robot
    myserial
    serial
    livox
    ${VTK_LIBRARIES}
    ${PCL_COMMON_LIBRARIES}
    ${PCL_IO_LIBRARIES}
    ${PCL_LIBRARIES}
    yaml-cpp
    # ${LIBUSB_LIBRARY}
)
# target_include_directories(sample 
#     cnpy
# )

target_link_libraries(sample PRIVATE
    cnpy
    fmt::fmt
    ${MV_CAMERA_LIB} 
    usb-1.0
    Open3D::Open3D
)
target_include_directories(sample PRIVATE
    -lcnpy
    ${PROJECT_SOURCE_DIR}/src
    ${PROJECT_SOURCE_DIR}/samples
)
