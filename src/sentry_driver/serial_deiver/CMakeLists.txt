cmake_minimum_required(VERSION 3.8)
project(serial_deiver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 寻找核心功能包依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 2. 寻找消息生成工具并编译自定义 msg 文件
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RcDog.msg"
)

# 3. 添加 C++ 节点可执行文件
add_executable(ecu_bridge_node
  src/ecu_bridge_node.cpp
  src/serial_driver.cpp
)

# 4. 指定头文件包含目录
target_include_directories(ecu_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 5. 链接 ROS 2 核心库
ament_target_dependencies(ecu_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
)

# 6. 将自定义消息库链接到 C++ 节点
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(ecu_bridge_node "${cpp_typesupport_target}")

# 7. 安装可执行文件
install(TARGETS ecu_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# 8. 安装头文件
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# 9. 安装 launch 文件夹
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 10. 安装 config 文件夹
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
