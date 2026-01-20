cmake_minimum_required(VERSION 3.16)

project(tag_localization)

# 默认使用C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# set(CMAKE_BUILD_TYPE "Release")
if( NOT CMAKE_BUILD_TYPE )
  message(STATUS "1 CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}") 
  set( CMAKE_BUILD_TYPE Release)
else()
  message(STATUS "2 CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}") 
endif()
message(STATUS "3 CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}")

# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG -march=native")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

# release with debug info
# SET(CMAKE_BUILD_TYPE "RelWithDebInfo")
# set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-g") # cmake default: "-O2 -g -DNDEBUG"
# set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g -DNDEBUG")
# set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g")

# for gdb debug
# SET(CMAKE_BUILD_TYPE "Debug")
# SET(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -g -ggdb")
# the end.

add_definitions(-D_WX_TEST) # define '_WX_TEST' macro
# add_compile_definitions(_OPEN_CV_SHOW_=1)
# add_compile_definitions(SHOW_FLOW_PATCHES)
# add_definitions(-DSHOW_TRACKED_POINTS)
# add_definitions(-D_USE_RVV_INTRINSIC_)

option(ENABLE_GPERF "enable gperf" OFF)
option(USE_SP_MATCHER "extract superpoint from kf" OFF)
if(USE_SP_MATCHER)
  add_definitions(-D_USE_SUPERPOINT_)
endif()

set(Eigen3_DIR "/root/SETUP/eigen-3.4.0_install/share/eigen3/cmake")
find_package(Eigen3 REQUIRED)
# set(Ceres_DIR "/root/SETUP/ceres210_install/lib/cmake/Ceres")
# find_package(Ceres REQUIRED)
# set(glog_DIR "/home/lwx/setup/glog_install/glog-0.6.0/install/lib/cmake/glog/")
# find_package(glog REQUIRED)
# find_package(yaml-cpp REQUIRED)
# find_package(TBB REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d highgui)
# find_package(OpenCV 4 REQUIRED)


# 输出 OpenCV 的版本信息
message(STATUS "Found OpenCV version: ${OpenCV_VERSION}")

find_package(catkin REQUIRED COMPONENTS 
  roscpp
  sensor_msgs
  std_msgs
  roslib
  message_filters
  cv_bridge
)

catkin_package(
  #INCLUDE_DIRS include
#  LIBRARIES binocular_sensor
  CATKIN_DEPENDS roscpp std_msgs rosmsg
#  DEPENDS system_lib
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include
  ${EIGEN3_INCLUDE_DIR}
#   thirdparty/onnxruntime-linux-x64-1.20.1/include
#   thirdparty/onnxruntime-linux-x64-1.20.1/include/onnxruntime
#   thirdparty/opengv/include
#   "./"
#   "/usr/local/include"
)

link_directories(
  ${catkin_LIB_DIRS}
#   lib
#   thirdparty/onnxruntime-linux-x64-1.20.1/lib64
)

link_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

# for gperftools
if(ENABLE_GPERF)
include_directories(
  /root/SETUP/gperftools_install/include
)

link_directories(/root/SETUP/gperftools_install/lib)
endif()

MESSAGE(STATUS "aaaa This is sophus library dir " ${Sophus_LIBRARIES})



################################################################################
###
### test apriltag
###
# project(apriltag VERSION 3.4.5 LANGUAGES C)
option(BUILD_EXAMPLES "Build example executables" OFF)
option(BUILD_TESTING "Build testing" OFF)
set(APRILTAG_ROOT_PATH "../../../apriltag")
set(APRILTAG_LIB_NAME "apriltag")
aux_source_directory(${APRILTAG_ROOT_PATH}/common COMMON_SRC)
set(APRILTAG_SRCS ${APRILTAG_ROOT_PATH}/apriltag.c ${APRILTAG_ROOT_PATH}/apriltag_pose.c ${APRILTAG_ROOT_PATH}/apriltag_quad_thresh.c)

include_directories(
  ${APRILTAG_ROOT_PATH}
  ${APRILTAG_ROOT_PATH}/test
)

# Library
file(GLOB TAG_FILES ${APRILTAG_ROOT_PATH}/tag*.c)
add_library(${APRILTAG_LIB_NAME} ${APRILTAG_SRCS} ${COMMON_SRC} ${TAG_FILES})
set_property(TARGET ${APRILTAG_LIB_NAME} PROPERTY POSITION_INDEPENDENT_CODE ON)
find_package(Threads REQUIRED)
target_link_libraries(${APRILTAG_LIB_NAME} PUBLIC Threads::Threads)
target_link_libraries(${APRILTAG_LIB_NAME} PUBLIC m)

# apriltag_demo
add_executable(apriltag_demo src/apriltag_demo.c)
target_link_libraries(apriltag_demo ${APRILTAG_LIB_NAME})

# opencv_demo
# add_executable(opencv_demo src/opencv_demo.cc)
# target_link_libraries(opencv_demo apriltag ${OpenCV_LIBRARIES})


add_library(getline OBJECT ${APRILTAG_ROOT_PATH}/test/getline.c)

add_executable(test_detection src/test_detection.c)
target_link_libraries(test_detection ${APRILTAG_LIB_NAME} getline)

# Add the pose estimation test executable
add_executable(test_tag_pose_estimation src/test_tag_pose_estimation.c)
target_link_libraries(test_tag_pose_estimation ${APRILTAG_LIB_NAME} getline)

if(BUILD_TESTING)
# test images with true detection
set(TEST_IMAGE_NAMES
    "33369213973_9d9bb4cc96_c"
    "34085369442_304b6bafd9_c"
    "34139872896_defdb2f8d9_c"
)

foreach(IMG IN LISTS TEST_IMAGE_NAMES)
    add_test(NAME test_detection_${IMG}
             COMMAND $<TARGET_FILE:test_detection> data/${IMG}
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
endforeach()

# Add pose estimation tests for each image
foreach(IMG IN LISTS TEST_IMAGE_NAMES)
    add_test(NAME test_tag_pose_estimation_${IMG}
             COMMAND $<TARGET_FILE:test_tag_pose_estimation> 
             data/${IMG}.jpg data/${IMG}.txt
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
endforeach()
endif()



################################################################################
###
### tag_localization
###
add_executable(${PROJECT_NAME}
  ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/ros_communication.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/tag_localization.cpp
)

target_link_libraries(${PROJECT_NAME} 
  ${catkin_LIBRARIES}
  ${APRILTAG_LIB_NAME}
  # yaml-cpp
  # -lprofiler # for gperftools
  # -ltcmalloc
#   glog::glog
)