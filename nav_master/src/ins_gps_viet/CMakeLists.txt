cmake_minimum_required(VERSION 3.8)
project(ins_gps_viet)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_language(Fortran CXX)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

include_directories(
  include
  ${Eigen3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

set(DEPENDENCIES
  "rclcpp"
  "std_msgs"
  "sensor_msgs"
  "rosbag2_cpp"
  "nav_msgs"
  "geometry_msgs"
  "tf2_eigen"
  "tf2_ros"
  "px4_msgs"
)

add_library(incsl_lib SHARED
            src/cores/ins_gps.cpp
            src/utils/nav_convert.cpp
            src/utils/math_tools.cpp
)

add_executable(incsl src/nodes/incsl_node.cpp)

target_link_libraries(incsl
                      incsl_lib
                      ${BOOST_LIBRARIES}
                      ${PX4_MSGS_LIBRARIES}
                      $<BUILD_INTERFACE:${px4_msgs_INCLUDE_DIR}>
                      $<INSTALL_INTERFACE:include>
)

# rosidl_generate_interfaces(${PROJECT_NAME} ${PX4_MSGS}
# 	${msg_files}
# 	DEPENDENCIES builtin_interfaces
# 	DEPENDENCIES std_msgs
# 	ADD_LINTER_TESTS
# )

target_include_directories(incsl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(incsl PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

ament_target_dependencies(incsl
                          rclcpp
                          std_msgs
                          sensor_msgs
                          nav_msgs
                          rosbag2_cpp
                          geometry_msgs
                          tf2_eigen
                          tf2_ros
                          px4_msgs
)

ament_target_dependencies(incsl_lib
                          rclcpp
                          std_msgs
                          sensor_msgs
                          nav_msgs
                          rosbag2_cpp
                          geometry_msgs
                          tf2_eigen
                          tf2_ros
                          px4_msgs
)

install(TARGETS
  incsl
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/)

install(DIRECTORY
  include/
  DESTINATION include)

install(TARGETS
  incsl_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  
)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
