cmake_minimum_required(VERSION 3.8)
project(marvelmind_nav)

# Find all necessary ROS 2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate C++ interfaces from your .msg files
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HedgePos.msg"
  "msg/HedgePosA.msg"
  "msg/HedgePosAng.msg"
  "msg/BeaconPosA.msg"
  "msg/HedgeImuRaw.msg"
  "msg/HedgeImuFusion.msg"
  "msg/BeaconDistance.msg"
  DEPENDENCIES std_msgs
)

# Get the C++ typesupport target for the generated messages
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Create the C library from the hardware driver
add_library(marvelmind_nav_lib src/marvelmind_hedge.c)
target_include_directories(marvelmind_nav_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Create the main executable
add_executable(hedge_rcv_bin src/hedge_rcv_bin.cpp)
ament_target_dependencies(hedge_rcv_bin rclcpp std_msgs)
target_link_libraries(hedge_rcv_bin marvelmind_nav_lib ${cpp_typesupport_target})

# Create the test subscriber executable
add_executable(subscriber_test src/subscriber_test.cpp)
ament_target_dependencies(subscriber_test rclcpp std_msgs visualization_msgs)
target_link_libraries(subscriber_test ${cpp_typesupport_target})

# --- INSTALL RULES ---
install(
  TARGETS
  marvelmind_nav_lib
  hedge_rcv_bin
  subscriber_test
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_package()
