cmake_minimum_required(VERSION 3.8)
project(mecanum_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Tìm các thư viện phụ thuộc
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Khai báo file thực thi (Executable)
add_executable(mecanum_serial_bridge_node src/mecanum_serial_bridge_node.cpp)
ament_target_dependencies(mecanum_serial_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  tf2_ros
)

# Cài đặt file thực thi để ROS 2 có thể gọi được
install(TARGETS
  mecanum_serial_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
