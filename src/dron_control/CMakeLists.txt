cmake_minimum_required(VERSION 3.16)
project(dron_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_executable(mission_controller src/mission_controller.cpp)
target_link_libraries(mission_controller
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(teleop_keyboard src/teleop_keyboard.cpp)
target_link_libraries(teleop_keyboard
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

add_executable(target_pilot src/target_pilot.cpp)
target_link_libraries(target_pilot
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(follow_controller src/follow_controller.cpp)
target_link_libraries(follow_controller
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(target_detector src/target_detector.cpp)
target_include_directories(target_detector PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(target_detector
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  ${OpenCV_LIBS}
)

add_executable(cloud_colorizer src/cloud_colorizer.cpp)
target_link_libraries(cloud_colorizer
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_executable(interceptor_controller src/interceptor_controller.cpp)
target_link_libraries(interceptor_controller
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(gui_track src/gui_track.cpp)
target_link_libraries(gui_track
  rclcpp::rclcpp
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

install(TARGETS mission_controller teleop_keyboard target_pilot follow_controller target_detector
  cloud_colorizer interceptor_controller gui_track
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()