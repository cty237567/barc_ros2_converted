# BARC ROS 2 Conversion Project

This repository contains the converted ROS 2 packages for the Berkeley Autonomous Race Car (BARC) system.

## Overview
- **Original**: ROS 1 BARC autonomous racing system
- **Converted**: ROS 2 Humble compatible packages
- **Purpose**: LPV-MPC controller for waypoint tracking and autonomous racing

## Packages

### 1. barc
- **Description**: Main BARC ROS 2 package with autonomous racing algorithms
- **Key Features**:
  - LPV-MPC path following controller
  - Vehicle simulator
  - State estimator
  - Trajectory planner
  - Custom ROS 2 messages

### 2. marvelmind_nav
- **Description**: Marvelmind GPS positioning system messages
- **Purpose**: Provides GPS message types for vehicle localization

## System Requirements
- Ubuntu 22.04 LTS
- ROS 2 Humble
- Python 3.10
- Dependencies: scipy, numpy, matplotlib, opencv-python

## Key Components

### Custom Messages
- `ECU.msg` - Electronic Control Unit commands
- `PosInfo.msg` - Position and trajectory information  
- `SimulatorStates.msg` - Vehicle simulation states
- `MyPlanning.msg` - Trajectory planning data
- `RacingInfo.msg` - Racing telemetry

### Core Nodes
- `vehicleSimulator.py` - Vehicle dynamics simulation
- `stateEstimator.py` - LPV state estimation
- `controllerMain.py` - LPV-MPC path following controller
- `TrajectoryPlanner.py` - Reference trajectory generation

### Launch Files
- `barc_system.launch.py` - Complete system launch
- `barc_simple.launch.py` - Basic testing launch

## Configuration
- Parameters: `config/barc_params.yaml`
- Trajectory data: `data/Planner_Refs/`
- Message definitions: `msg/`

## Conversion Notes
- Migrated from ROS 1 to ROS 2 Humble
- Fixed Python package structure
- Resolved EmPy version compatibility issues
- Updated message naming conventions
- Added proper parameter declarations

## Future Work
- Integration with F1Tenth simulator
- Path planning algorithm comparison
- Multi-vehicle coordination
- Learning-based improvements

## Authors
- Original BARC: Berkeley AutoRace Team
- ROS 2 Conversion: [Your Name]

## License
MIT License (as per original BARC project)
EOF

# Create .gitignore
cat > .gitignore << 'EOF'
# ROS 2 build artifacts
build/
install/
log/

# Python
__pycache__/
*.py[cod]
*$py.class
*.so
.Python
env/
.venv/
venv/

# IDE
.vscode/
.idea/
*.swp
*.swo
*~

# OS
.DS_Store
Thumbs.db

# Temporary files
*.tmp
*.bak
*.orig
EOF

# Create CHANGELOG
cat > CHANGELOG.md << 'EOF'
# Changelog

All notable changes to the BARC ROS 2 conversion project.

## [1.0.0] - 2024-01-XX

### Added
- Complete ROS 2 Humble conversion of BARC autonomous racing system
- Custom message types with proper ROS 2 naming conventions
- LPV-MPC path following controller
- Vehicle dynamics simulator
- State estimator with polytopic gain scheduling
- Trajectory planner with MATLAB data support
- Launch files for system orchestration
- Parameter configuration files

### Fixed
- EmPy version compatibility issues
- Python package structure for ROS 2
- Message field naming (camelCase → snake_case)
- Parameter declaration requirements
- NumPy array conversion errors
- Division by zero in state estimator

### Changed
- Build system from catkin to ament_cmake
- Message generation from ROS 1 to ROS 2 format
- Python imports for ROS 2 compatibility
- Control loop structure for rclpy

### Technical Details
- Resolved `rosidl_adapter` template issues
- Fixed CMake target duplication
- Updated vehicle parameter loading
- Improved error handling in MPC solver
