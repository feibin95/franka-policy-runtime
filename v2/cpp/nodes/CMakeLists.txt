find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_vla_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(json-c CONFIG REQUIRED HINTS /opt/homebrew/opt/json-c)

add_executable(vla_native_policy policy_node.cpp)
target_link_libraries(vla_native_policy PRIVATE vla_policy)
ament_target_dependencies(vla_native_policy PUBLIC rclcpp robot_vla_interfaces std_msgs)

add_executable(vla_native_episode episode.cpp)
target_link_libraries(vla_native_episode PRIVATE vla_sim json-c::json-c)
ament_target_dependencies(vla_native_episode PUBLIC rclcpp robot_vla_interfaces std_msgs std_srvs)
