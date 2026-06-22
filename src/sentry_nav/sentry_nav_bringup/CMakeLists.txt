cmake_minimum_required(VERSION 3.8)
project(sentry_nav_bringup)
find_package(ament_cmake_auto REQUIRED)   # 查找ament_cmake_auto包，这是ROS2中自动化构建工具包

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify    # 排除代码格式化检查
    ament_cmake_cpplint       # 排除 C++ 风格检查
    ament_cmake_flake8        # 排除 Python 风格检查
  )
  # 自动查找依赖的测试工具包
  ament_lint_auto_find_test_dependencies()
endif()
# 使用 ament_auto_package自动处理ROS2包的构建和安装
ament_auto_package(
  # 指定安装时需要包含的文件夹
  INSTALL_TO_SHARE
  launch             # launch
  map                # map
  pcd                # 点云
  config             # 配置
  behavior_trees     # 行为树
  rviz               # Rviz
)
