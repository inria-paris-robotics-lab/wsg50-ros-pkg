cmake_minimum_required(VERSION 3.10)
project(wsg_50_interface)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(class_loader REQUIRED)
find_package(wsg_50_driver REQUIRED)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

set(SOURCES
  src/wsg_ros_interface.cpp
  src/wsg_50.cpp
)

add_library(${PROJECT_NAME} SHARED ${SOURCES})

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  controller_interface
  ament_index_cpp
  class_loader
  wsg_50_driver
)

pluginlib_export_plugin_description_file(hardware_interface wsg_50_hardware.xml)

install(DIRECTORY include/
  DESTINATION include/
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES wsg_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  rclcpp
  hardware_interface
  pluginlib
  wsg_50_driver
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
