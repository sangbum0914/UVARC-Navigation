cmake_minimum_required(VERSION 3.5)
project(stereo_tracker)

#set(CMAKE_CXX_COMPILER "/usr/bin/g++-5")
#set(CMAKE_C_COMPILER "/usr/bin/gcc-5")

# set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_CXX_FLAGS "-std=c++11")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# set macro variables from *.cmake file
# find_package(catkin REQUIRED COMPONENTS
#     roscpp
#     std_msgs
#     sensor_msgs
#     cv_bridge
#     message_filters
#     )

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)


# add include directories
# include_directories(
#     ${EIGEN3_INCLUDE_DIRS}
#     ${OpenCV_INCLUDE_DIRS}
#     )
    
# add executable files
add_executable(stereo_tracker_node
    src/stracker_node.cpp
    src/stracker.cpp
    # src/stracker.h
    )

# Library linking
# target_link_libraries(stereo_tracker ${catkin_LIBRARIES} ${OpenCV_LIBS})

ament_target_dependencies(stereo_tracker_node
    rclcpp
    std_msgs
    sensor_msgs
    cv_bridge
    message_filters
    Eigen3
    OpenCV
)

install(TARGETS stereo_tracker_node
    DESTINATION lib/${PROJECT_NAME})

ament_package()
