cmake_minimum_required(VERSION 3.16)
project(my_epuck_project_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_library(LGPIO_LIBRARY NAMES lgpio liblgpio.so.1
  PATHS /lib/aarch64-linux-gnu /usr/lib/aarch64-linux-gnu REQUIRED)

add_library(motor_core
  src/quadrature_decoder.cpp
  src/diffdrive_control_core.cpp
)
target_include_directories(motor_core PUBLIC include)
target_compile_options(motor_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(d500_core
  src/d500_parser.cpp
)
target_include_directories(d500_core PUBLIC include)
target_compile_options(d500_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(real_diffdrive_node_cpp
  src/real_diffdrive_node_cpp.cpp
  src/lgpio_motor_hardware.cpp
)
target_include_directories(real_diffdrive_node_cpp PRIVATE include)
target_compile_options(real_diffdrive_node_cpp PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(real_diffdrive_node_cpp motor_core ${LGPIO_LIBRARY})
ament_target_dependencies(real_diffdrive_node_cpp
  rclcpp geometry_msgs nav_msgs std_msgs tf2_ros)

add_executable(d500_ros2_scan_cpp src/d500_ros2_scan_cpp.cpp)
target_include_directories(d500_ros2_scan_cpp PRIVATE include)
target_compile_options(d500_ros2_scan_cpp PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(d500_ros2_scan_cpp d500_core)
ament_target_dependencies(d500_ros2_scan_cpp rclcpp sensor_msgs nav_msgs)

install(TARGETS motor_core d500_core real_diffdrive_node_cpp d500_ros2_scan_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
ament_package()
