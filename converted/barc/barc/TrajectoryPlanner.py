#!/usr/bin/env python3
"""
    File name: TrajectoryPlanner.py  (ROS 2 compatible)
    Author:  Eugenio Alcala   •  euge2838@gmail.com
    First written: 18 Jul 2019 – ported to ROS 2 in 2025
"""

import os, sys, datetime
import numpy as np
import scipy.io as sio
import matplotlib.pyplot as plt   # kept: may still be used externally
# --------------------------------------------------
# ROS 2
import rclpy
from rclpy.node import Node
# --------------------------------------------------
# local paths
HERE = os.path.dirname(__file__)
sys.path.extend([
    os.path.join(HERE, 'ControllerObject'),
    os.path.join(HERE, 'Utilities')
])
# --------------------------------------------------
from barc.msg import MyPlanning, RacingInfo        # renamed ROS 2 .msg files
np.set_printoptions(formatter={'float': lambda x: f"{x:0.3f}"})

# ================================================================
#                         Main  Node
# ================================================================
class TrajectoryPlanner(Node):
    """Publishes the pre-computed racing references."""

    def __init__(self):
        super().__init__('trajectory_planner')

        # ---- parameters ----
        self.declare_parameter('control.N', 20)
        self.declare_parameter('TrajectoryPlanner.Planning_Track', 1)
        self.N              = self.get_parameter('control.N').get_parameter_value().integer_value
        self.Planning_Track = self.get_parameter('TrajectoryPlanner.Planning_Track').get_parameter_value().integer_value

        # ---- publishers / subscribers ----
        self.planning_pub = self.create_publisher(MyPlanning, 'My_Planning', 1)
        self.racing_data  = RacingDataClass(self)                 # subscribes internally

        # ---- timer ----
        self.loop_rate = 30.0
        self.dt        = 1.0 / self.loop_rate
        self.create_timer(self.dt, self.timer_cb)

        # ---- load offline references ----
        base = '/home/vd/ros2_ws/src/barc/barc/data/Planner_Refs'
        self.load_planner_refs(base)

        # Pre-allocate message (lists preferred in ROS 2 Python)
        self.refs = MyPlanning()
        self.refs.x_d   = []
        self.refs.y_d   = []
        self.refs.psi_d = []
        self.refs.vx_d  = []
        self.refs.curv_d = []

        self.get_logger().info('TrajectoryPlanner ready')

    # ------------------------------------------------------------
    #                       Callbacks
    # ------------------------------------------------------------
    def timer_cb(self):
        """Publish references at fixed rate.  
        (Original logic: publish empty arrays until RacingInfo says lap ≥ 1;
        code remains ready for the commented-out indexing section.)
        """
        # Example of how you would enable the original indexing logic:
        # if self.racing_data.LapNumber >= 1:
        #     k = int(self.racing_data.PlannerCounter)
        #     self.refs.x_d   = self.X_Planner[0, k:k+self.N+1].tolist()
        #     self.refs.y_d   = self.Y_Planner[0, k:k+self.N+1].tolist()
        #     self.refs.psi_d = self.PSI_Planner[0, k:k+self.N+1].tolist()
        #     self.refs.vx_d  = self.VEL_Planner[0, k:k+self.N+1].tolist()
        #     self.refs.curv_d= self.CURV_Planner[0, k:k+self.N  ].tolist()

        # At start (lap 0) publish empty vectors, exactly as original script.
        self.planning_pub.publish(self.refs)

    # ------------------------------------------------------------
    #                     Helper functions
    # ------------------------------------------------------------
    def load_planner_refs(self, planning_path: str):
        """Load MATLAB ® reference files exactly like the ROS 1 script."""
        if self.Planning_Track == 1:
            mat = sio.loadmat(os.path.join(planning_path, 'GOOD_PLAN_REFS_1_.mat'))
            self.TrackCounter = int(mat['zero_cross_index'][0][0])
        elif self.Planning_Track == 2:
            mat = sio.loadmat(os.path.join(planning_path, 'GOOD_PLAN_REFS_2_.mat'))
            self.TrackCounter = 275
        elif self.Planning_Track == 3:
            mat = sio.loadmat(os.path.join(planning_path, 'GOOD_PLAN_REFS_3_.mat'))
            self.TrackCounter = 275
        else:                                        # default to pack 4
            mat = sio.loadmat(os.path.join(planning_path, 'GOOD_PLAN_REFS_4_.mat'))
            self.TrackCounter = int(mat['zero_cross_index'][0][0])

        # store loaded arrays (same names as original script)
        self.CURV_Planner = mat['pCURV']
        self.VEL_Planner  = mat['pnew_Vx']
        self.X_Planner    = mat['pxp']
        self.Y_Planner    = mat['pyp']
        self.PSI_Planner  = mat['pyaw']
        self.get_logger().info(f'Loaded planner references for track {self.Planning_Track}')

# ----------------------------------------------------------------
#               Simple subscriber for Racing_Info
# ----------------------------------------------------------------
class RacingDataClass:
    def __init__(self, node: Node):
        self.LapNumber = 0
        self.PlannerCounter = 0
        node.create_subscription(RacingInfo, 'Racing_Info', self.cb, 1)

    def cb(self, msg: RacingInfo):
        self.LapNumber      = msg.lap_number
        self.PlannerCounter = msg.planner_counter

# ================================================================
#                          entry point
# ================================================================
def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
