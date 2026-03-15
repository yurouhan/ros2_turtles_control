cmake_minimum_required(VERSION 3.8)
project(turtles_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(turtlesim REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
# 查找 ament_index_cpp 头文件的真实父目录（由于二级子目录问题）
find_path(AMENT_INDEX_CPP_INCLUDE_DIR
  NAMES "ament_index_cpp/get_package_share_directory.hpp"
  PATHS ${ament_index_cpp_INCLUDE_DIRS} /opt/ros/jazzy/include
  PATH_SUFFIXES ament_index_cpp
  REQUIRED
)

add_executable(turtles_spawn src/turtles_spawn.cpp)

# 添加手动找到的包含路径
target_include_directories(turtles_spawn PRIVATE ${AMENT_INDEX_CPP_INCLUDE_DIR})

# 添加 ROS 依赖（现在包含 ament_index_cpp）
ament_target_dependencies(
  turtles_spawn
  "rclcpp"
  "turtlesim"
  "std_msgs"
  "std_srvs"
  "geometry_msgs"
  "ament_index_cpp"   # ← 关键：添加这一行
)

# 链接其他库
target_link_libraries(turtles_spawn
  "${cpp_typesupport_target}"
  nlohmann_json::nlohmann_json
)

# 保留原有的公共包含目录
target_include_directories(turtles_spawn PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_compile_features(turtles_spawn PUBLIC c_std_99 cxx_std_17)

install(TARGETS turtles_spawn
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()