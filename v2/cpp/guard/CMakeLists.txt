cmake_minimum_required(VERSION 3.16)
project(robot_vla_guard)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_vla_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
add_executable(execution_guard src/execution_guard.cpp)
target_compile_features(execution_guard PRIVATE cxx_std_17)
ament_target_dependencies(execution_guard rclcpp robot_vla_interfaces std_msgs std_srvs)
if(APPLE)
  # Link the installed paths directly so incremental installs need no Mach-O rewrites.
  set_target_properties(execution_guard PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "@loader_path/../../../robot_vla_interfaces/lib;@loader_path/../../../../.pixi/envs/default/lib")
endif()
install(TARGETS execution_guard DESTINATION lib/${PROJECT_NAME})
ament_package()
