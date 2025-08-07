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
