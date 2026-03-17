cmake_minimum_required(VERSION 3.8)
project(my_second_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(my_first_package_msgs REQUIRED) # 액션 인터페이스가 정의된 패키지


add_executable(dist_turtle_action_server src/dist_turtle_action_server.cpp)


ament_target_dependencies(dist_turtle_action_server
  rclcpp
  rclcpp_action
  geometry_msgs
  turtlesim
  my_first_package_msgs
)


install(TARGETS dist_turtle_action_server
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()