cmake_minimum_required(VERSION 3.8)
project(barc)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ECU.msg"
  "msg/MyIMU.msg"
  "msg/MyPlanning.msg"
  "msg/PosInfo.msg"
  "msg/Prediction.msg"
  "msg/RacingInfo.msg"
  "msg/SelectedStates.msg"
  "msg/SimulatorStates.msg"
  "msg/Theta.msg"
  "msg/VelEst.msg"
  "msg/XyPrediction.msg"
  DEPENDENCIES std_msgs
)

# Install entire Python package structure
install(
  DIRECTORY barc/
  DESTINATION lib/python3.10/site-packages/${PROJECT_NAME}
  FILES_MATCHING 
  PATTERN "*.py"
  PATTERN "__pycache__" EXCLUDE
)

# Install Python executables
install(PROGRAMS
  barc/plannerMain.py
  barc/controllerMain.py
  barc/TrajectoryPlanner.py
  barc/plotCarTrajectory.py
  barc/stateEstimator.py
  barc/vehicleSimulator.py
  DESTINATION lib/${PROJECT_NAME}
)

# CRITICAL: Install launch files
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py"
)

# Install data files (if they exist)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/barc/data")
  install(
    DIRECTORY barc/data/Planner_Refs/
    DESTINATION share/${PROJECT_NAME}/data/Planner_Refs
    FILES_MATCHING PATTERN "*.mat"
  )
endif()

# Install config files (if they exist)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(
    DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config
    FILES_MATCHING PATTERN "*.yaml"
  )
endif()

# Export dependencies
ament_export_dependencies(rosidl_default_runtime)

ament_package()
