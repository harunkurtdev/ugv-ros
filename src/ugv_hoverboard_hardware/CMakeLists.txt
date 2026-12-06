cmake_minimum_required(VERSION 3.8)
project(ugv_hoverboard_hardware CXX)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Protocol, speed loop and battery guard: no ROS, unit-tested on its own.
add_library(hoverboard_link STATIC src/link.cpp src/serial_port.cpp)
target_include_directories(hoverboard_link PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(hoverboard_link PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(${PROJECT_NAME} SHARED src/hoverboard_system.cpp)
target_link_libraries(${PROJECT_NAME} hoverboard_link)
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs diagnostic_msgs)
pluginlib_export_plugin_description_file(hardware_interface ugv_hoverboard_hardware.xml)

install(TARGETS ${PROJECT_NAME} hoverboard_link
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link test/test_link.cpp)
  target_link_libraries(test_link hoverboard_link)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
