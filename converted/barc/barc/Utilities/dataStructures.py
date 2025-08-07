#!/usr/bin/env python3
"""
    File name: dataStructures.py (Migrated to ROS 2)
    Author: Original authors (adapted for ROS 2)
    Date: August 2, 2025
    Python Version: 3.x
"""
import numpy as np
import rclpy
from rclpy.node import Node
from typing import Type

# Import the correct ROS 2 message types.
# The package name 'barc' is used as the root for imports.
from barc.msg import PosInfo, ECU, MyPlanning

class LMPCprediction:
    """Object collecting the predictions and Sample Set (SS) at each time step."""
    def __init__(self, N: int, n: int, d: int, TimeLMPC: int, numSS_Points: int, Laps: int):
        """
        Initialization.
        Args:
            N: Horizon length.
            n, d: State and input dimensions.
            TimeLMPC: Maximum simulation time length.
            numSS_Points: Number of points used to build SS at each time step.
            Laps: Number of laps to record.
        """
        self.oneStepPredictionError = np.zeros((n, TimeLMPC, Laps))
        self.PredictedStates        = np.zeros((N + 1, n, TimeLMPC, Laps))
        self.PredictedInputs        = np.zeros((N, d, TimeLMPC, Laps))
        self.SSused                 = np.zeros((n, numSS_Points, TimeLMPC, Laps))
        self.Qfunused               = np.zeros((numSS_Points, TimeLMPC, Laps))

class EstimatorData:
    """Data from the estimator, handled via a ROS 2 subscription."""
    def __init__(self, parent_node: Node):
        """
        Initializes the subscriber.
        Args:
            parent_node: The ROS 2 node that will host this subscriber.
        """
        self.node = parent_node
        self.CurrentState = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        # Create a ROS 2 subscription.
        self.node.create_subscription(
            PosInfo,
            "pos_info",
            self.estimator_callback,
            10)

    def estimator_callback(self, msg: PosInfo):
        """Unpack the messages from the estimator."""
        self.CurrentState = [msg.v_x, msg.v_y, msg.psi_dot, msg.x, msg.y, msg.psi]

class PlanningData:
    """Object collecting data from the planning node via a ROS 2 subscription."""
    def __init__(self, parent_node: Node):
        """
        Initializes the subscriber and data structures.
        Args:
            parent_node: The ROS 2 node that will host this subscriber.
        """
        self.node = parent_node
        
        # Get the horizon length 'N' from the node's parameters.
        # A default value is provided for safety.
        N = self.node.get_parameter("N").get_parameter_value().integer_value

        self.x_d        = np.zeros(N)
        self.y_d        = np.zeros(N)
        self.psi_d      = np.zeros(N)
        self.vx_d       = np.ones(N)
        self.curv_d     = np.zeros(N)
        
        # Create a ROS 2 subscription.
        self.node.create_subscription(
            MyPlanning,
            'My_Planning',
            self.my_planning_callback,
            10)

    def my_planning_callback(self, data: MyPlanning):
        """Callback to update the planned trajectory data."""
        self.x_d        = data.x_d
        self.y_d        = data.y_d
        self.psi_d      = data.psi_d
        self.vx_d       = data.vx_d
        self.curv_d     = data.curv_d

class ClosedLoopDataObj:
    """Object collecting closed-loop data points for analysis."""
    def __init__(self, dt: float, Time: float, v0: float):
        """
        Initialization.
        Args:
            dt: Discretization time.
            Time: Maximum time [s] which can be recorded.
            v0: Velocity initial condition.
        """
        self.dt = dt
        self.Points = int(Time / dt)
        self.u = np.zeros((self.Points, 2))
        self.x = np.zeros((self.Points + 1, 6))
        self.x_glob = np.zeros((self.Points + 1, 6))
        self.SimTime = np.zeros(self.Points)
        self.elapsedTime = np.zeros(self.Points)
        
        # Set initial conditions
        self.x[0, 0] = v0
        self.x_glob[0, 0] = v0
        self.iterations = 0

    def updateInitialConditions(self, x: np.ndarray, x_glob: np.ndarray):
        """Clears memory and resets initial conditions."""
        self.x[0, :] = x
        self.x_glob[0, :] = x_glob
        
        # Reset the rest of the data arrays
        self.x[1:, :] = 0.0
        self.x_glob[1:, :] = 0.0
        self.u[:, :] = 0.0
        self.SimTime[:] = 0.0
        self.elapsedTime[:] = 0.0
        self.iterations = 0

    def addMeasurement(self, xMeasuredGlob: np.ndarray, xMeasuredLoc: np.ndarray, uApplied: np.ndarray, i: int, solverTime: float):
        """Add a point to the ClosedLoopData object at a specific index."""
        if i < self.Points:
            self.x[i, :] = xMeasuredLoc
            self.x_glob[i, :] = xMeasuredGlob
            self.u[i, :] = uApplied
            if i > 0:
                self.SimTime[i] = self.SimTime[i-1] + self.dt
            self.elapsedTime[i] = solverTime
            self.iterations = i
        else:
            print("Warning: Exceeded maximum recording time. Data not stored.")

