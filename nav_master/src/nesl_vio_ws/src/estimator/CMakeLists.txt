cmake_minimum_required(VERSION 3.8)
project(estimator)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

find_package(rosidl_default_generators REQUIRED)

find_package(OpenCV REQUIRED)# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
    ${EIGEN3_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

add_executable(estimator_node
    src/estimator_node.cpp
    src/core/msckf.cpp
    src/core/mapmanager.cpp
    src/utils/Attitude.cpp
    src/utils/utils.cpp
    src/utils/NavEarth.cpp)

ament_target_dependencies(estimator_node
    rclcpp
    std_msgs
    sensor_msgs
    nav_msgs
    tf2
    tf2_ros
    Eigen3
    Boost
    OpenCV
)


install(TARGETS estimator_node
DESTINATION lib/${PROJECT_NAME})

ament_package()
