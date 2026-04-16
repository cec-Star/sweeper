cmake_minimum_required(VERSION 3.5)
project(sweeper_planner)

# 设置 C++ 标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# 设置编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ==================== 依赖包查找 ====================
# 核心依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)

# 消息和服务依赖
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Nav2 相关依赖
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_voxel_grid REQUIRED)

# 其他工具依赖
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(TBB REQUIRED)
find_package(OpenCV REQUIRED)

# 自定义依赖
find_package(ccpp_creater REQUIRED)

# ==================== ROS 接口生成 ====================
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/StartSweepNav.action"
  DEPENDENCIES nav_msgs std_msgs geometry_msgs nav2_msgs
)

# ==================== 包含目录 ====================
include_directories(include)

# ==================== 依赖变量 ====================
set(COMMON_DEPENDENCIES
  rclcpp
  rclcpp_action
  rclcpp_components
  nav_msgs
  nav2_msgs
  std_msgs
  geometry_msgs
  nav2_util
  nav2_costmap_2d
  nav2_voxel_grid
  tf2_ros
  tf2_geometry_msgs
  yaml-cpp
  ccpp_creater
)

# ==================== 库文件构建 ====================
# 清扫导航动作服务器库
add_library(sweep_nav_action_server SHARED
  src/sweep_nav_action_server.cpp
  src/astar_planner.cpp
)

# 设置库的依赖
ament_target_dependencies(sweep_nav_action_server
  ${COMMON_DEPENDENCIES}
)

# 添加 OpenCV 包含目录
target_include_directories(sweep_nav_action_server PRIVATE ${OpenCV_INCLUDE_DIRS})

# 链接 ROS 接口
rosidl_target_interfaces(sweep_nav_action_server
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# ==================== 可执行文件构建 ====================
# 清扫导航动作服务器可执行文件
add_executable(sweep_nav_action_server_main
  src/sweep_nav_action_server_main.cpp
)

# 设置可执行文件的依赖
ament_target_dependencies(sweep_nav_action_server_main
  ${COMMON_DEPENDENCIES}
)

# 添加 OpenCV 包含目录
target_include_directories(sweep_nav_action_server_main PRIVATE ${OpenCV_INCLUDE_DIRS})

# 链接 ROS 接口
rosidl_target_interfaces(sweep_nav_action_server_main
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# 链接库文件
target_link_libraries(sweep_nav_action_server_main
  sweep_nav_action_server
  ${YAML_CPP_LIBRARIES}
  ccpp_creater::BSpline_lib 
  ${OpenCV_LIBS}
)

# ==================== 安装配置 ====================
# 安装库文件
install(TARGETS
  sweep_nav_action_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# 安装可执行文件
install(TARGETS
  sweep_nav_action_server_main
  DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件
install(DIRECTORY include/ DESTINATION include/)

# ==================== 测试配置 ====================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# ==================== 包配置 ====================
ament_package()
