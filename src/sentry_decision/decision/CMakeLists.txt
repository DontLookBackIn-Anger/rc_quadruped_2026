cmake_minimum_required(VERSION 3.8)
project(decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 寻找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 2. 生成自定义消息 (视觉通信)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VisionEnable.msg"
  "msg/VisionBoxColor.msg"
)

# 3. 设置头文件路径
include_directories(include)

# 4. 编译 C++ 节点
add_executable(rc_decision_node src/rc_decision.cpp)
ament_target_dependencies(rc_decision_node rclcpp geometry_msgs std_msgs)

# 5. 链接自定义消息库
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(rc_decision_node "${cpp_typesupport_target}")

# 6. 编译视觉通信测试节点
add_executable(vision_test_node src/test.cpp)
ament_target_dependencies(vision_test_node rclcpp geometry_msgs std_msgs)
target_link_libraries(vision_test_node "${cpp_typesupport_target}")

# 7. 安装可执行文件
install(TARGETS
  rc_decision_node
  vision_test_node
  DESTINATION lib/${PROJECT_NAME}
)

# 7. 安装 launch 和 config 文件夹（非常重要，否则 launch 找不到 yaml）
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# 8. 安装头文件（如果你将来要作为库给别人调用）
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
