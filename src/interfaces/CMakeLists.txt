cmake_minimum_required(VERSION 3.8)
project(rm_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 声明你要编译的 msg 接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VirtualCmd.msg"
  "msg/Target.msg"
  "msg/GimbalState.msg"
  "msg/DebugInfo.msg"
  DEPENDENCIES std_msgs
)

ament_package()