find_package(ament_cmake REQUIRED)
add_executable(${PROJECT_NAME}_mocap_node
version.cpp
mocap_node.cpp
data_model.cpp
mocap_config.cpp
rigid_body_publisher.cpp
)

ament_target_dependencies(mocap_nokov_mocap_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

target_link_libraries(${PROJECT_NAME}_mocap_node
    ${nokov_sdk_LIBRARIES}
    ${PROJECT_NAME}__rosidl_typesupport_cpp
)

set_target_properties(${PROJECT_NAME}_mocap_node PROPERTIES
                    OUTPUT_NAME mocap_node PREFIX "")
#target_compile_definitions(
#  ${PROJECT_NAME}_mocap_node PRIVATE
#  RCLCPP_LOG_MIN_SEVERITY=RCLCPP_LOG_MIN_SEVERITY_FATAL
#)

install(
TARGETS ${PROJECT_NAME}_mocap_node
DESTINATION lib/${PROJECT_NAME}
)
