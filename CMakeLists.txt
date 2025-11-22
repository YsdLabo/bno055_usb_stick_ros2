cmake_minimum_required(VERSION 3.8)
project(bno055_usb_stick_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
add_compile_options(-Wunused-parameter)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(bno055_usb_stick_ros2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread date_time)

add_executable(bno055_usb_stick_node src/bno055_usb_stick_node.cpp)
ament_target_dependencies(
  bno055_usb_stick_node
  bno055_usb_stick_ros2_msgs
  rclcpp
  sensor_msgs
  BOOST
  tf2_ros
  tf2_geometry_msgs
)
#target_link_libraries(bno055_usb_stick_node
#  rclcpp
#  sensor_msgs
#  ${Boost_LIBRARIES}
#)

target_include_directories(bno055_usb_stick_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

#ヘッダーファイルと実行ファイルをインストール
install(
  TARGETS bno055_usb_stick_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
