#!/usr/bin/env python3
"""
    File name: plotCarTrajectory.py (ROS 2 Compatible)
    Author: J. Noonan / Eugenio Alcala (adapted for ROS 2)
    Email: jpnoonan@berkeley.edu / euge2838@gmail.com
    Date: Updated for ROS 2 (Python 3.5+)
    
    This code provides a way to see the car's trajectory, orientation, and velocity profile in 
    real time with reference to the track defined a priori.
"""

import os
import sys
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import scipy.io as sio
import threading
import time

# ROS 2 imports
import rclpy
from rclpy.node import Node

# Add paths for local imports (corrected paths)
sys.path.append(os.path.join(os.path.dirname(__file__), 'ControllerObject'))
sys.path.append(os.path.join(os.path.dirname(__file__), 'Utilities'))

# Local imports with corrected paths
from barc.Utilities.trackInitialization import Map
from barc.msg import PosInfo, Prediction, SimulatorStates, MyPlanning, RacingInfo
# Import for GPS (assuming similar message structure or comment out if not available)
# from marvelmind_nav.msg import HedgePos, HedgeImuFusion

np.set_printoptions(formatter={'float': lambda x: "{0:0.1f}".format(x)})

class RealTimePlottingNode(Node):
    def __init__(self):
        super().__init__('real_time_plotting')
        
        # Declare parameters with defaults (from original code)
        self.declare_parameter('control.mode', 'default')
        self.declare_parameter('visualization.plotGPS', False)
        self.declare_parameter('Planning_Track', 1)
        self.declare_parameter('halfWidth', 0.8)
        
        # Get parameters using ROS 2 API
        self.mode = self.get_parameter('control.mode').get_parameter_value().string_value
        self.plotGPS = self.get_parameter('visualization.plotGPS').get_parameter_value().bool_value
        self.Planning_Track = self.get_parameter('Planning_Track').get_parameter_value().integer_value
        
        # Initialize map (pass self as parent node)
        self.map = Map(self)
        
        # Data collection class
        self.data = EstimationMeasuresPlanningData(self, self.mode, self.plotGPS)
        
        # Plotting parameters (unchanged from original)
        self.loop_rate = 30.0
        
        # State view toggle (unchanged from original)
        self.StateView = False
        
        # Thread lock for data synchronization
        self._lock = threading.Lock()
        
        # Initialize trajectory data (unchanged logic)
        self.ClosedLoopTraj_gps_x = []
        self.ClosedLoopTraj_gps_y = []
        self.ClosedLoopTraj_x = []
        self.ClosedLoopTraj_y = []
        self.flagHalfLap = False
        
        # Load planning data (unchanged logic)
        planning_path = '/home/vd/ros2_ws/src/barc/barc/data/Planner_Refs'
        try:
            if self.Planning_Track == 1:
                mat_data = sio.loadmat(planning_path + '/GOOD_PLAN_REFS_1_.mat')
            elif self.Planning_Track == 2:
                mat_data = sio.loadmat(planning_path + '/GOOD_PLAN_REFS_2_.mat')
            elif self.Planning_Track == 3:
                mat_data = sio.loadmat(planning_path + '/GOOD_PLAN_REFS_3_.mat')
            elif self.Planning_Track == 4:
                mat_data = sio.loadmat(planning_path + '/GOOD_PLAN_REFS_4_.mat')
            else:
                mat_data = {'pxp': [[0]], 'pyp': [[0]]}
            
            self.X_Planner_Pts = mat_data['pxp']
            self.Y_Planner_Pts = mat_data['pyp']
        except Exception as e:
            self.get_logger().warn(f"Could not load planning data: {e}")
            self.X_Planner_Pts = [[0]]
            self.Y_Planner_Pts = [[0]]
        
        # Initialize figure based on StateView (unchanged logic)
        if self.StateView:
            self.fig, self.linevx, self.linevy, self.linewz, self.lineepsi, self.lineey, self.line_tr, self.line_pred = self._initializeFigure(self.map)
        else:
            (self.fig, self.axtr, self.line_planning, self.line_tr, self.line_pred, self.line_SS, 
             self.line_cl, self.line_gps_cl, self.rec, self.rec_sim, self.rec_planning) = self._initializeFigure_xy(
                self.map, self.mode, self.X_Planner_Pts, self.Y_Planner_Pts)
        
        # Create timer for main plotting loop (ROS 2 equivalent of rospy.Rate)
        self.timer = self.create_timer(1.0/self.loop_rate, self.main_plotting_loop)
        
        self.get_logger().info('Real-time plotting node initialized')

    def main_plotting_loop(self):
        """Main plotting loop (logic unchanged from original)"""
        with self._lock:
            estimatedStates = self.data.readEstimatedData()
            s, ey, epsi, insideMap = self.map.getLocalPosition(estimatedStates[3], estimatedStates[4], estimatedStates[5])
            
            # Lap detection logic (unchanged)
            if s > self.map.TrackLength / 2:
                self.flagHalfLap = True
            
            if (s < self.map.TrackLength / 4) and self.flagHalfLap:
                self.ClosedLoopTraj_gps_x = []
                self.ClosedLoopTraj_gps_y = []
                self.ClosedLoopTraj_x = []
                self.ClosedLoopTraj_y = []
                self.flagHalfLap = False
            
            x, y = estimatedStates[3], estimatedStates[4]
            
            # Data collection (unchanged logic)
            if self.plotGPS:
                self.ClosedLoopTraj_gps_x.append(self.data.MeasuredData[0])
                self.ClosedLoopTraj_gps_y.append(self.data.MeasuredData[1])
            
            self.ClosedLoopTraj_x.append(x)
            self.ClosedLoopTraj_y.append(y)
            
            psi = estimatedStates[5]
            l, w = 0.4, 0.2
            
            # Update plot data (unchanged logic)
            self.line_cl.set_data(self.ClosedLoopTraj_x, self.ClosedLoopTraj_y)
            
            if self.plotGPS:
                self.line_gps_cl.set_data(self.ClosedLoopTraj_gps_x, self.ClosedLoopTraj_gps_y)
            
            if self.StateView:
                self.linevx.set_data(0.0, estimatedStates[0])
                self.linevy.set_data(0.0, estimatedStates[1])
                self.linewz.set_data(0.0, estimatedStates[2])
                self.lineepsi.set_data(0.0, epsi)
                self.lineey.set_data(0.0, ey)
            
            # Update car position visualization (unchanged logic)
            self.line_tr.set_data(estimatedStates[3], estimatedStates[4])
            car_x, car_y = getCarPosition(x, y, psi, w, l)
            self.rec.set_xy(np.array([car_x, car_y]).T)
            
            # Update simulation car if applicable (unchanged logic)
            if self.mode == "simulations":
                if len(self.data.sim_x) > 0:
                    x_sim = self.data.sim_x[-1]
                    y_sim = self.data.sim_y[-1]
                    psi_sim = self.data.sim_psi[-1]
                    car_sim_x, car_sim_y = getCarPosition(x_sim, y_sim, psi_sim, w, l)
                    self.rec_sim.set_xy(np.array([car_sim_x, car_sim_y]).T)
            
            # Update title with velocity information (unchanged logic)
            if hasattr(self.data, 'vx_d') and len(self.data.vx_d) > 0:
                StringValue = f"Vx = {estimatedStates[0]:0.2f}, Vx_Ref = {self.data.vx_d[0]:0.2f}"
            else:
                StringValue = f"Vx = {estimatedStates[0]:0.2f}"
            
            self.axtr.set_title(StringValue)
            
            # Redraw if inside map (unchanged logic)
            if insideMap == 1:
                try:
                    self.fig.canvas.draw()
                    self.fig.canvas.flush_events()
                except Exception as e:
                    self.get_logger().warn(f"Plotting error: {e}")

    def _initializeFigure_xy(self, map_obj, mode, X_Planner_Pts, Y_Planner_Pts):
        """Initialize XY figure (unchanged logic from original)"""
        xdata, ydata = [], []
        fig = plt.figure(figsize=(10, 8))
        plt.ion()
        axtr = plt.axes()
        
        # Generate track boundary points (unchanged logic)
        Points = int(np.floor(10 * (map_obj.PointAndTangent[-1, 3] + map_obj.PointAndTangent[-1, 4])))
        Points1 = np.zeros((Points, 3))
        Points2 = np.zeros((Points, 3))
        Points0 = np.zeros((Points, 3))
        
        for i in range(0, int(Points)):
            Points1[i, :] = map_obj.getGlobalPosition(i * 0.1, map_obj.halfWidth)
            Points2[i, :] = map_obj.getGlobalPosition(i * 0.1, -map_obj.halfWidth)
            Points0[i, :] = map_obj.getGlobalPosition(i * 0.1, 0)
        
        # Plot track layout (unchanged logic)
        plt.plot(map_obj.PointAndTangent[:, 0], map_obj.PointAndTangent[:, 1], 'o')
        plt.plot(Points0[:, 0], Points0[:, 1], '--')
        plt.plot(Points1[:, 0], Points1[:, 1], '-b')
        plt.plot(Points2[:, 0], Points2[:, 1], '-b')
        
        # Initialize plot lines (unchanged logic)
        line_cl, = axtr.plot(xdata, ydata, '-k')
        line_gps_cl, = axtr.plot(xdata, ydata, '--ob')
        line_tr, = axtr.plot(xdata, ydata, '-or')
        line_SS, = axtr.plot(xdata, ydata, 'og')
        line_pred, = axtr.plot(xdata, ydata, '-or')
        line_planning, = axtr.plot(xdata, ydata, '-ok')
        
        # Vehicle patches (unchanged logic)
        v = np.array([[1., 1.], [1., -1.], [-1., -1.], [-1., 1.]])
        rec = patches.Polygon(v, alpha=0.7, closed=True, fc='r', ec='k', zorder=10)
        axtr.add_patch(rec)
        
        rec_sim = patches.Polygon(v, alpha=0.7, closed=True, fc='G', ec='k', zorder=10)
        if mode == "simulations":
            axtr.add_patch(rec_sim)
        
        rec_planning = patches.Polygon(v, alpha=0.7, closed=True, fc='k', ec='k', zorder=10)
        
        plt.show()
        
        return fig, axtr, line_planning, line_tr, line_pred, line_SS, line_cl, line_gps_cl, rec, rec_sim, rec_planning

    def _initializeFigure(self, map_obj):
        """Initialize state view figure (unchanged logic from original)"""
        xdata, ydata = [], []
        plt.ion()
        fig = plt.figure(figsize=(40, 20))
        
        # Create subplots for different states (unchanged logic)
        axvx = fig.add_subplot(3, 2, 1)
        linevx, = axvx.plot(xdata, ydata, 'or-')
        axvx.set_ylim([0, 1.5])
        plt.ylabel("vx")
        plt.xlabel("t")
        
        axvy = fig.add_subplot(3, 2, 2)
        linevy, = axvy.plot(xdata, ydata, 'or-')
        plt.ylabel("vy")
        plt.xlabel("s")
        
        axwz = fig.add_subplot(3, 2, 3)
        linewz, = axwz.plot(xdata, ydata, 'or-')
        plt.ylabel("wz")
        plt.xlabel("s")
        
        axepsi = fig.add_subplot(3, 2, 4)
        lineepsi, = axepsi.plot(xdata, ydata, 'or-')
        axepsi.set_ylim([-np.pi/2, np.pi/2])
        plt.ylabel("epsi")
        plt.xlabel("s")
        
        axey = fig.add_subplot(3, 2, 5)
        lineey, = axey.plot(xdata, ydata, 'or-')
        axey.set_ylim([-map_obj.halfWidth, map_obj.halfWidth])
        plt.ylabel("ey")
        plt.xlabel("s")
        
        # Track visualization subplot (unchanged logic)
        Points = np.floor(10 * (map_obj.PointAndTangent[-1, 3] + map_obj.PointAndTangent[-1, 4]))
        Points1 = np.zeros((int(Points), 2))
        Points2 = np.zeros((int(Points), 2))
        Points0 = np.zeros((int(Points), 2))
        
        for i in range(0, int(Points)):
            x_temp, y_temp, _ = map_obj.getGlobalPosition(i * 0.1, map_obj.halfWidth)
            Points1[i, :] = [x_temp, y_temp]
            x_temp, y_temp, _ = map_obj.getGlobalPosition(i * 0.1, -map_obj.halfWidth)
            Points2[i, :] = [x_temp, y_temp]
            x_temp, y_temp, _ = map_obj.getGlobalPosition(i * 0.1, 0)
            Points0[i, :] = [x_temp, y_temp]
        
        axtr = fig.add_subplot(3, 2, 6)
        plt.plot(map_obj.PointAndTangent[:, 0], map_obj.PointAndTangent[:, 1], 'o')
        plt.plot(Points0[:, 0], Points0[:, 1], '--')
        plt.plot(Points1[:, 0], Points1[:, 1], '-b')
        plt.plot(Points2[:, 0], Points2[:, 1], '-b')
        line_tr, = axtr.plot(xdata, ydata, '-or')
        line_pred, = axtr.plot(xdata, ydata, '-or')
        
        plt.show()
        
        return fig, linevx, linevy, linewz, lineepsi, lineey, line_tr, line_pred

class EstimationMeasuresPlanningData:
    """Object collecting closed loop data points (ROS 2 compatible)"""
    def __init__(self, parent_node, mode, plotGPS):
        self.node = parent_node
        
        # Initialize data arrays (unchanged from original)
        self.s = []
        self.ey = []
        self.epsi = []
        self.LapNumber = 0
        self.PlannerCounter = 0
        self.MeasuredData = [0.0, 0.0]
        self.EstimatedData = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.sim_x = [0.0]
        self.sim_y = [0.0]
        self.sim_psi = [0.0]
        
        # Try to declare and get N parameter
        try:
            self.node.declare_parameter('N', 20)
            N = self.node.get_parameter('N').get_parameter_value().integer_value
        except:
            N = 20
        
        self.x_d = np.zeros(N + 1)
        self.y_d = np.zeros(N + 1)
        self.psi_d = np.zeros(N + 1)
        self.vx_d = np.zeros(N + 1)
        
        # ROS 2 Subscriptions (equivalent to rospy.Subscriber)
        if mode == "simulations":
            self.sim_sub = self.node.create_subscription(
                SimulatorStates, "simulatorStates", self.simState_callback, 10)
        
        # Uncomment if GPS messages are available
        # if plotGPS:
        #     self.gps_sub = self.node.create_subscription(
        #         HedgePos, "hedge_pos", self.gps_callback, 10)
        
        self.pos_sub = self.node.create_subscription(
            PosInfo, "pos_info", self.pos_info_callback, 10)
        self.pred_sub = self.node.create_subscription(
            Prediction, "OL_predictions", self.prediction_callback, 10)
        self.planning_sub = self.node.create_subscription(
            MyPlanning, "My_Planning", self.My_Planning_callback, 10)

    def simState_callback(self, msg):
        """Simulation state callback (unchanged logic)"""
        self.sim_x.append(msg.x)
        self.sim_y.append(msg.y)
        self.sim_psi.append(msg.psi)

    def gps_callback(self, msg):
        """GPS callback (unchanged logic)"""
        self.MeasuredData = [msg.x_m, msg.y_m]

    def pos_info_callback(self, msg):
        """Position info callback (unchanged logic)"""
        self.EstimatedData = [msg.v_x, msg.v_y, msg.psi_dot, msg.x, msg.y, msg.psi]

    def prediction_callback(self, msg):
        """Prediction callback (unchanged logic)"""
        self.s = msg.s
        self.ey = msg.ey
        self.epsi = msg.epsi

    def My_Planning_callback(self, msg):
        """Planning callback (unchanged logic)"""
        self.x_d = np.array(msg.x_d)
        self.y_d = np.array(msg.y_d)
        self.psi_d = np.array(msg.psi_d)
        self.vx_d = np.array(msg.vx_d)

    def readEstimatedData(self):
        """Read estimated data (unchanged logic)"""
        return self.EstimatedData

def getCarPosition(x, y, psi, w, l):
    """Get car position for visualization (unchanged logic from original)"""
    car_x = [x + l * np.cos(psi) - w * np.sin(psi), x + l * np.cos(psi) + w * np.sin(psi),
             x - l * np.cos(psi) + w * np.sin(psi), x - l * np.cos(psi) - w * np.sin(psi)]
    car_y = [y + l * np.sin(psi) + w * np.cos(psi), y + l * np.sin(psi) - w * np.cos(psi),
             y - l * np.sin(psi) - w * np.cos(psi), y - l * np.sin(psi) + w * np.cos(psi)]
    return car_x, car_y

def main(args=None):
    """Main function for ROS 2 node"""
    rclpy.init(args=args)
    
    try:
        plotting_node = RealTimePlottingNode()
        rclpy.spin(plotting_node)
    except KeyboardInterrupt:
        pass
    finally:
        if 'plotting_node' in locals():
            plotting_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
