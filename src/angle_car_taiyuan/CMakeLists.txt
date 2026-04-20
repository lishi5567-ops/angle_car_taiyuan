cmake_minimum_required(VERSION 2.8.3)
project(angle_car_taiyuan)
add_compile_options(-std=c++14)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -pthread -fopenmp")

find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

find_package(catkin REQUIRED COMPONENTS  roscpp roslib std_msgs sensor_msgs pcl_conversions tf PilotautoInfos_msgs chassis_msgs
        pcl_ros cv_bridge angle_msgs)

find_package(Boost REQUIRED COMPONENTS )

generate_messages(DEPENDENCIES std_msgs)

catkin_package(
        INCLUDE_DIRS include
        LIBRARIES angle_car_taiyuan
        CATKIN_DEPENDS pcl_ros roscpp sensor_msgs PilotautoInfos_msgs
        DEPENDS pcl_ros roscpp sensor_msgs  system_lib angle_msgs
)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
file(WRITE ${CMAKE_BINARY_DIR}/test_cpuid.cpp "#include <cpuid.h>")
try_compile(HAS_CPUID ${CMAKE_BINARY_DIR} ${CMAKE_BINARY_DIR}/test_cpuid.cpp)
file(REMOVE ${CMAKE_BINARY_DIR}/test_cpuid.cpp)
if(HAS_CPUID)
  add_compile_definitions(HAS_CPUID)
endif()

include_directories(include ${catkin_INCLUDE_DIRS}  ${OpenCV_INCLUDE_DIRS} )

add_executable(angle_car_taiyuan src/main.cpp)
target_link_libraries(angle_car_taiyuan ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} )
