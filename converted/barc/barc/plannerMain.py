#!/usr/bin/env python3
"""
    File name: plannerMain.py (ROS 2 Compatible)
    Author: Eugenio Alcala (adapted for ROS 2)
    Email: eugenio.alcala@upc.edu
    Date: 25/11/2019 (migrated for ROS 2)
    Python Version: 3.5+
"""

import os
import sys
import datetime
import numpy as np
from numpy import hstack
import scipy.io as sio
import pickle
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from scipy.interpolate import interp1d
from scipy import signal

# ROS 2 imports
import rclpy
from rclpy.node import Node

# Add paths for local imports (corrected paths)
sys.path.append(os.path.join(os.path.dirname(__file__), 'ControllerObject'))
sys.path.append(os.path.join(os.path.dirname(__file__), 'PlannerObject'))
sys.path.append(os.path.join(os.path.dirname(__file__), 'Utilities'))

# Local imports with corrected paths
from barc.Utilities.trackInitialization import Map, wrap
from barc.msg import MyPlanning, RacingInfo
from barc.Utilities.utilities import Regression, Curvature
from barc.Utilities.dataStructures import LMPCprediction, EstimatorData, ClosedLoopDataObj
from barc.PlannerObject.LPV_MPC_Planner import LPV_MPC_Planner

np.set_printoptions(formatter={'float': lambda x: "{0:0.3f}".format(x)})

class RacingDataClass:
    """Simple class to store racing information (unchanged from original)"""
    def __init__(self):
        self.LapNumber = 0
        self.PlannerCounter = 0
        self.TimeCounter = 0

class TrajectoryPlannerNode(Node):
    def __init__(self):
        super().__init__('trajectory_planner')
        
        # Declare parameters with defaults (unchanged values from original)
        self.declare_parameter('halfWidth', 0.3)
        self.declare_parameter('Frequency', 20)
        self.declare_parameter('Testing', 1)
        self.declare_parameter('Visualization', 1)
        self.declare_parameter('N', 20)
        self.declare_parameter('trackShape', 'oval')
        
        # Get parameters using ROS 2 API
        self.HW = self.get_parameter('halfWidth').get_parameter_value().double_value
        loop_rate = self.get_parameter('Frequency').get_parameter_value().integer_value
        self.dt = 1.0 / loop_rate
        self.Testing = self.get_parameter('Testing').get_parameter_value().integer_value
        self.visualization = self.get_parameter('Visualization').get_parameter_value().integer_value
        self.N = self.get_parameter('N').get_parameter_value().integer_value
        
        # ROS 2 Publishers
        self.planning_refs = self.create_publisher(MyPlanning, 'My_Planning', 1)
        
        # Initialize map and data structures (pass self as parent node)
        self.map = Map(self)
        self.refs = MyPlanning()
        self.refs.x_d = []
        self.refs.y_d = []
        self.refs.psi_d = []
        self.refs.vx_d = []
        self.refs.curv_d = []
        
        # Mode and data initialization (unchanged logic)
        if self.Testing == 0:
            self.racing_info = RacingDataClass()
            self.estimatorData = EstimatorData(self)  # Pass self as parent node
            try:
                mode = self.get_parameter('control.mode').get_parameter_value().string_value
            except:
                mode = "default"
        else:
            mode = "simulations"
            self.racing_info = RacingDataClass()
        
        # Initialize variables (unchanged from original)
        self.first_it = 1
        self.Xlast = 0.0
        self.Ylast = 0.0
        self.Thetalast = 0.0
        self.Counter = 0
        self.ALL_LOCAL_DATA = np.zeros((1000, 7))
        self.References = np.zeros((1000, 5))
        self.ELAPSD_TIME = np.zeros((1000, 1))
        self.TimeCounter = 0
        self.PlannerCounter = 0
        self.start_LapTimer = datetime.datetime.now()
        
        # Visualization setup (unchanged logic)
        if self.visualization == 1:
            self.fig, self.axtr, self.line_tr, self.line_pred, self.line_trs, self.line_cl, self.line_gps_cl, self.rec, self.rec_sim = self.InitFigure_XY(self.map, mode, self.HW)
        
        # LPV-MPC parameters (unchanged from original)
        Q = -np.diag([-0.000000000000088, -9.703658572659423, -0.5, 0.000000000213635, -0.153591566469547])
        L = -np.array([1.00702414775175, 0.187661946033823, -0.0, 0.0, -0.0329493219494661])
        R = np.diag([0.8, 0.0])  # [delta, a]
        dR = np.array([6.0, 6.0])  # [d_delta, d_a]
        
        # Initialize planner (pass self as parent node)
        self.Planner = LPV_MPC_Planner(self, Q, R, dR, L, self.N, self.dt, self.map, "OSQP")
        
        # Filter (unchanged from original)
        self.b_filter, self.a_filter = signal.ellip(4, 0.01, 120, 0.125)
        
        # State and prediction arrays (unchanged)
        self.LPV_X_Pred = np.zeros((self.N, 5))
        self.Xref = np.zeros(self.N + 1)
        self.Yref = np.zeros(self.N + 1)
        self.Thetaref = np.zeros(self.N + 1)
        self.xp = np.zeros(self.N)
        self.yp = np.zeros(self.N)
        self.yaw = np.zeros(self.N)
        self.SS = np.zeros(self.N + 1)
        self.GlobalState = np.zeros(6)
        self.LocalState = np.zeros(5)
        
        # Create timer for main loop (ROS 2 equivalent of rospy.Rate)
        self.timer = self.create_timer(self.dt, self.main_loop)
        
        self.get_logger().info('Trajectory Planner Node initialized')

    def main_loop(self):
        """Main control loop (logic unchanged from original)"""
        
        if self.racing_info.LapNumber >= 1 or self.Testing == 1:
            startTimer = datetime.datetime.now()
            
            # GETTING INITIAL STATE (unchanged logic)
            if self.Testing == 0:
                self.GlobalState[:] = self.estimatorData.CurrentState
                self.LocalState[:] = np.array([self.GlobalState[0], self.GlobalState[1], self.GlobalState[2], 0.0, 0.0])
                S_realDist, self.LocalState[4], self.LocalState[3], insideTrack = self.map.getLocalPosition(self.GlobalState[3], self.GlobalState[4], self.GlobalState[5])
            else:
                self.LocalState[:] = np.array([1.0, 0, 0, 0, 0])
                S_realDist, self.LocalState[4], self.LocalState[3], insideTrack = self.map.getLocalPosition(self.xp[0], self.yp[0], self.yaw[0])
            
            # OPTIMIZATION (unchanged logic)
            if self.first_it == 1:
                x0 = self.LocalState[:]
                accel_rate = 0.2
                xx, uu = self.predicted_vectors_generation(self.N, x0, accel_rate, self.dt)
                self.Planner.solve(x0, xx, uu, 0, 0, 0, self.first_it, self.HW)
                self.first_it += 1
            else:
                if self.Planner.xPred.shape[0] > 1:
                    LPV_X_Pred, A_L, B_L, C_L = self.Planner.LPVPrediction(self.Planner.xPred[1, :], self.SS[:], self.Planner.uPred)
                    self.Planner.solve(self.Planner.xPred[1, :], 0, 0, A_L, B_L, C_L, self.first_it, self.HW)
            
            # SAVE CONTROL COMMANDS (unchanged logic)
            self.uPred = self.Planner.uPred
            self.xPred = self.Planner.xPred
            
            # GET POSITION OF THE CAR OVER THE PREDICTION HORIZON (unchanged logic)
            for i in range(0, self.N):
                self.SS[i], _, _ = self.map.getLocalPosition(self.xPred[i, 3], self.xPred[i, 4], self.xPred[i, 2])
                self.Xref[i], self.Yref[i], self.Thetaref[i] = self.map.getGlobalPosition(self.SS[i], 0)
            
            # Get last point for N+1
            self.SS[self.N] = self.SS[self.N-1] + 0.1
            self.Xref[self.N], self.Yref[self.N], self.Thetaref[self.N] = self.map.getGlobalPosition(self.SS[self.N], 0)
            
            # PLOTTING (unchanged logic, adapted for ROS 2 logging)
            if self.visualization == 1:
                try:
                    self.getCarPosition(self.xp, self.yp, self.yaw)
                    self.PlotTrajectory(self.map, self.Xref, self.Yref, self.Thetaref, self.xp, self.yp, self.yaw, self.SS, 0, self.HW)
                except Exception as e:
                    self.get_logger().warn(f"Plotting error: {e}")
            
            # INTERPOLATION (unchanged logic)
            SSinterp = np.linspace(self.SS[0], self.SS[-1], 1000)
            
            # Interpolate reference trajectory
            f_x = interp1d(self.SS, self.Xref, kind='cubic', fill_value="extrapolate")
            f_y = interp1d(self.SS, self.Yref, kind='cubic', fill_value="extrapolate")
            f_yaw = interp1d(self.SS, self.Thetaref, kind='cubic', fill_value="extrapolate")
            
            self.X_interp = f_x(SSinterp)
            self.Y_interp = f_y(SSinterp)
            self.Yaw_interp = f_yaw(SSinterp)
            
            # Compute velocity and curvature (unchanged logic)
            self.Vx_interp = np.ones(len(SSinterp)) * 1.5  # Simple velocity profile
            
            # Curvature computation (unchanged)
            self.Curv_interp = np.zeros(len(SSinterp))
            for i in range(len(SSinterp)):
                self.Curv_interp[i] = Curvature(SSinterp[i], self.map.PointAndTangent)
            
            # Filter curvature (unchanged)
            try:
                self.Curv_interp_filtered = signal.filtfilt(self.b_filter, self.a_filter, self.Curv_interp)
            except:
                self.Curv_interp_filtered = self.Curv_interp
            
            # PUBLISHING (ROS 2 compatible)
            self.refs.x_d = self.X_interp.tolist()
            self.refs.y_d = self.Y_interp.tolist()
            self.refs.psi_d = self.Yaw_interp.tolist()
            self.refs.vx_d = self.Vx_interp.tolist()
            self.refs.curv_d = self.Curv_interp_filtered.tolist()
            self.planning_refs.publish(self.refs)
            
            # DATA LOGGING (unchanged logic)
            if self.Counter < 1000:
                self.ALL_LOCAL_DATA[self.Counter, :] = np.hstack((self.LocalState, self.uPred[0, :]))
                self.References[self.Counter, :] = np.array([self.Xref[0], self.Yref[0], self.Thetaref[0], self.Vx_interp[0], self.Curv_interp_filtered[0]])
            
            # Timing and counters (unchanged logic)
            endTimer = datetime.datetime.now()
            deltaTimer = endTimer - startTimer
            if self.Counter < 1000:
                self.ELAPSD_TIME[self.Counter, :] = deltaTimer.total_seconds()
            
            self.TimeCounter += 1
            self.PlannerCounter += 1
            self.Counter += 1
            
            # Log every 100 iterations (Python 3 print syntax)
            if self.Counter % 100 == 0:
                self.get_logger().info(f'Planning iteration: {self.Counter}, Elapsed time: {deltaTimer.total_seconds():.4f}s')

    def predicted_vectors_generation(self, Hp, LocalState, accel_rate, Ts):
        """Generate predicted vectors for MPC initialization (unchanged logic)"""
        xx = np.zeros((Hp, 5))
        uu = np.zeros((Hp, 2))
        
        for i in range(Hp):
            xx[i, :] = [LocalState[0] + i * accel_rate * Ts, LocalState[1], LocalState[2], 
                       LocalState[3] + i * 0.1, LocalState[4] + i * LocalState[0] * Ts]
            uu[i, :] = [0.0, accel_rate]
        
        return xx, uu

    def getCarPosition(self, xp, yp, yaw):
        """Get car position for visualization (unchanged logic)"""
        if self.Testing == 0:
            xp[0] = self.GlobalState[3]
            yp[0] = self.GlobalState[4]
            yaw[0] = self.GlobalState[5]
        else:
            # For testing, use predicted position
            if hasattr(self, 'xPred') and self.xPred.shape[0] > 0:
                xp[0] = self.xPred[0, 3]
                yp[0] = self.xPred[0, 4]
                yaw[0] = self.xPred[0, 2]

    def InitFigure_XY(self, map_obj, mode, HW):
        """Initialize visualization figure (unchanged logic)"""
        fig, axtr = plt.subplots(figsize=(10, 8))
        
        # Plot track boundaries
        track_points = 100
        s_track = np.linspace(0, map_obj.TrackLength, track_points)
        x_inner = np.zeros(track_points)
        y_inner = np.zeros(track_points)
        x_outer = np.zeros(track_points)
        y_outer = np.zeros(track_points)
        
        for i, s in enumerate(s_track):
            pos_inner = map_obj.getGlobalPosition(s, -HW)
            pos_outer = map_obj.getGlobalPosition(s, HW)
            x_inner[i] = float(pos_inner[0])
            y_inner[i] = float(pos_inner[1])
            x_outer[i] = float(pos_outer[0])
            y_outer[i] = float(pos_outer[1])
        
        # Plot track
        axtr.plot(x_inner, y_inner, 'k-', linewidth=2, label='Inner boundary')
        axtr.plot(x_outer, y_outer, 'k-', linewidth=2, label='Outer boundary')
        
        # Initialize plot lines
        line_tr, = axtr.plot([], [], 'r-', linewidth=2, label='Reference')
        line_pred, = axtr.plot([], [], 'b--', linewidth=1, label='Prediction')
        line_trs, = axtr.plot([], [], 'g-', linewidth=1, label='Trajectory')
        line_cl, = axtr.plot([], [], 'mo', markersize=8, label='Vehicle')
        line_gps_cl, = axtr.plot([], [], 'co', markersize=6)
        
        # Vehicle representation
        rec = patches.Rectangle((0, 0), 0.4, 0.2, linewidth=1, edgecolor='r', facecolor='red')
        rec_sim = patches.Rectangle((0, 0), 0.4, 0.2, linewidth=1, edgecolor='b', facecolor='blue')
        axtr.add_patch(rec)
        axtr.add_patch(rec_sim)
        
        axtr.set_xlabel('X [m]')
        axtr.set_ylabel('Y [m]')
        axtr.set_title(f'Trajectory Planning - Mode: {mode}')
        axtr.axis('equal')
        axtr.grid(True)
        axtr.legend()
        
        plt.ion()
        plt.show()
        
        return fig, axtr, line_tr, line_pred, line_trs, line_cl, line_gps_cl, rec, rec_sim

    def PlotTrajectory(self, map_obj, Xref, Yref, Thetaref, xp, yp, yaw, SS, mode, HW):
        """Plot trajectory for visualization (unchanged logic)"""
        try:
            # Update reference trajectory
            self.line_tr.set_data(Xref, Yref)
            
            # Update vehicle position
            self.line_cl.set_data([xp[0]], [yp[0]])
            
            # Update vehicle rectangle
            if hasattr(self, 'rec'):
                self.rec.set_xy((xp[0] - 0.2, yp[0] - 0.1))
                self.rec.angle = np.degrees(yaw[0])
            
            # Refresh plot
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
            
        except Exception as e:
            self.get_logger().warn(f"Plotting error: {e}")

def main(args=None):
    """Main function for ROS 2 node"""
    rclpy.init(args=args)
    
    try:
        planner_node = TrajectoryPlannerNode()
        rclpy.spin(planner_node)
    except KeyboardInterrupt:
        pass
    finally:
        if 'planner_node' in locals():
            planner_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
