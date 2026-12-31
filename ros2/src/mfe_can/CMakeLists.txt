cmake_minimum_required(VERSION 3.16)
project(mfe_can LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fs_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(can_node
  src/can_node.cpp
  src/can_interface.cpp
)

target_compile_features(can_node PRIVATE cxx_std_20)
set_target_properties(can_node PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(can_node PRIVATE include)
target_compile_options(can_node PRIVATE -Wall -Wextra)
ament_target_dependencies(can_node rclcpp fs_msgs)
target_link_libraries(can_node Threads::Threads)

install(TARGETS can_node DESTINATION lib/${PROJECT_NAME})

ament_package()
