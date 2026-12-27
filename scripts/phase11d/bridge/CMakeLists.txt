cmake_minimum_required(VERSION 3.16)
project(phase11d_crisp_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH "@loader_path/../lib;${CRISP_PIXI_LIB}")

find_package(ament_cmake REQUIRED)
find_package(controller_manager 4.43.0 EXACT REQUIRED)
find_package(hardware_interface 4.43.0 EXACT REQUIRED)
find_package(pluginlib REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(phase11d_effort SHARED hardware.cpp)
target_link_libraries(phase11d_effort PRIVATE
  hardware_interface::hardware_interface pluginlib::pluginlib)
pluginlib_export_plugin_description_file(hardware_interface hardware.xml)
add_executable(crisp_bridge main.cpp)
target_link_libraries(crisp_bridge PRIVATE phase11d_effort
  controller_manager::controller_manager robot_state_publisher::robot_state_publisher_node
  ${geometry_msgs_TARGETS} ${CMAKE_DL_LIBS})
install(TARGETS phase11d_effort crisp_bridge LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES controller.yaml DESTINATION share/${PROJECT_NAME})
ament_package()
