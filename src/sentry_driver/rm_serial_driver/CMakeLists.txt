cmake_minimum_required(VERSION 3.10)
project(rm_serial_driver)

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror -O3)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


## Find dependencies ##

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()


## Build ##

# ament_auto_add_library(${PROJECT_NAME} SHARED
# DIRECTORY src
# )
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/serial_driver_node.cpp
  src/protocol/variable_robot_protocol.cpp
  src/transporter_driver/uart_transporter.cpp
  src/virtual_serial_node.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN fyt::serial_driver::SerialDriverNode
  EXECUTABLE ${PROJECT_NAME}_node
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN fyt::serial_driver::VirtualSerialNode
  EXECUTABLE virtual_serial_node
)

target_include_directories(${PROJECT_NAME}_node PUBLIC include)
target_include_directories(${PROJECT_NAME} PUBLIC include)

## Testing ##

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest)
endif()

## Install ##

ament_auto_package(
  INSTALL_TO_SHARE
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)