cmake_minimum_required(VERSION 3.10)
project(orbslam3_reloc CXX)
# Build: cmake -S scripts/orbslam3/reloc -B <build> -DORB3_DIR=<built ORB-SLAM3 4452a3c tree> && cmake --build <build>
if(NOT ORB3_DIR)
  message(FATAL_ERROR "pass -DORB3_DIR=<built ORB-SLAM3 source tree>")
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3 -std=c++14 -march=native -g -rdynamic")
find_package(OpenCV 4.2 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)
include_directories(${ORB3_DIR} ${ORB3_DIR}/include ${ORB3_DIR}/include/CameraModels ${ORB3_DIR}/Thirdparty/Sophus
                    ${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS} ${Pangolin_INCLUDE_DIRS})
add_executable(orbslam3_reloc orbslam3_reloc.cc)
target_link_libraries(orbslam3_reloc ${ORB3_DIR}/lib/libORB_SLAM3.so ${ORB3_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so
                      ${ORB3_DIR}/Thirdparty/g2o/lib/libg2o.so ${OpenCV_LIBS} ${Pangolin_LIBRARIES} -lboost_serialization -lcrypto)
set_target_properties(orbslam3_reloc PROPERTIES BUILD_RPATH
  "${ORB3_DIR}/lib;${ORB3_DIR}/Thirdparty/DBoW2/lib;${ORB3_DIR}/Thirdparty/g2o/lib")
