find_package(OpenCV REQUIRED)
find_package(Eigen3 3.4 REQUIRED)

add_library(myserial SHARED
    myserial.cpp
)

target_include_directories(myserial PUBLIC
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/src
)

target_link_libraries(myserial PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
)