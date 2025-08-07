#!/usr/bin/env python3
"""
    File name: stateEstimator.py (ROS 2 Compatible)
    Author: Eugenio Alcala (adapted for ROS 2)
    Email: eugenio.alcala@upc.edu
    Python Version: 3.5+
    
    This is basically a estimation algorithm based on a polytopic gain scheduling
    approach, similar to Extended Kalman Filter although better.
"""

import os
import sys
from datetime import datetime
import math
import numpy as np
import scipy.io as sio
import threading

# ROS 2 imports
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

# Add paths for local imports (corrected paths)
sys.path.append(os.path.join(os.path.dirname(__file__), 'Utilities'))

# Local imports with corrected paths
from barc.Utilities.trackInitialization import wrap
from barc.msg import ECU, PosInfo, VelEst, SimulatorStates, MyIMU
# Uncomment if marvelmind GPS is available
# from marvelmind_nav.msg import HedgeImuFusion, HedgePos

# Mathematical imports (unchanged from original)
from numpy import eye, zeros, diag, tan, cos, sin, vstack, linalg, pi
from numpy import ones, polyval, size, dot, add
from scipy.linalg import inv, cholesky

np.set_printoptions(formatter={'float': lambda x: "{0:0.3f}".format(x)})

class StateEstimatorNode(Node):
    def __init__(self):
        super().__init__('state_estimation')
        
        # Declare parameters with defaults (from original code)
        self.declare_parameter('simulator.init_vx', 0.1)
        
        # Get parameters using ROS 2 API
        init_vx = self.get_parameter('simulator.init_vx').get_parameter_value().double_value
        
        # Initialize parameters (unchanged from original)
        a_delay = 0.0
        df_delay = 0.0
        loop_rate = 200.0
        
        # Initialize time
        self.t0 = self.get_clock().now().nanoseconds / 1e9
        
        # Initialize sensor classes (pass self as parent node)
        self.imu = ImuClass(self, self.t0)
        self.gps = GpsClass(self, self.t0)
        self.enc = EncClass(self, self.t0)
        self.ecu = EcuClass(self, self.t0)
        self.sim = SimulatorClass(self, self.t0)
        self.est = Estimator(self, self.t0, loop_rate, a_delay, df_delay)
        
        # Message initialization (unchanged logic)
        self.estMsg = PosInfo()
        
        # Data storage arrays (unchanged from original)
        self.saved_x_est = []
        self.saved_y_est = []
        self.saved_vx_est = []
        self.saved_vy_est = []
        self.saved_psi_est = []
        self.saved_psiDot_est = []
        self.saved_ax_est = []
        self.saved_ay_est = []
        self.saved_switch = []
        
        # Create timer for main loop (ROS 2 equivalent of rospy.Rate)
        self.timer = self.create_timer(1.0/loop_rate, self.main_estimation_loop)
        
        # Thread lock for data synchronization
        self._lock = threading.Lock()
        
        # Sleep for initialization (equivalent of rospy.sleep)
        import time
        time.sleep(0.1)
        
        self.get_logger().info('State Estimator Node initialized')

    def main_estimation_loop(self):
        """Main estimation loop (logic unchanged from original)"""
        with self._lock:
            # State estimation (unchanged logic)
            self.est.estimateState(self.imu, self.gps, self.enc, self.ecu, self.sim, 
                                  self.est.GS_LPV_Est, self.est.Continuous_AB_Comp, self.est.L_Gain_Comp)
            
            # Save estimator input (unchanged logic)
            self.saved_x_est.append(self.estMsg.x)
            self.saved_y_est.append(self.estMsg.y)
            self.saved_vx_est.append(self.estMsg.v_x)
            self.saved_vy_est.append(self.estMsg.v_y)
            self.saved_psi_est.append(self.estMsg.psi)
            self.saved_psiDot_est.append(self.estMsg.psi_dot)
            self.saved_ax_est.append(self.estMsg.a_x)
            self.saved_ay_est.append(self.estMsg.a_y)
            
            # Save estimator output (unchanged logic)
            self.est.saveHistory()
            
            # Prepare and publish message (unchanged logic)
            self.estMsg.header.stamp = self.get_clock().now().to_msg()
            self.estMsg.v = np.sqrt(self.est.vx_est**2 + self.est.vy_est**2)
            self.estMsg.x = self.est.x_est
            self.estMsg.y = self.est.y_est
            self.estMsg.v_x = self.est.vx_est
            self.estMsg.v_y = self.est.vy_est
            self.estMsg.psi = self.est.yaw_est
            self.estMsg.psi_dot = self.est.psiDot_est
            self.estMsg.a_x = self.est.ax_est
            self.estMsg.a_y = self.est.ay_est
            self.estMsg.u_a = self.ecu.a
            self.estMsg.u_df = self.ecu.df
            
            self.est.state_pub_pos.publish(self.estMsg)

    def save_data_on_shutdown(self):
        """Save data when shutting down (unchanged logic from original)"""
        # Package loss statistics (Python 3 print syntax)
        print("gps x      package lost:", float(self.est.x_count)/float(self.est.pkg_count))
        print("gps y      package lost:", float(self.est.y_count)/float(self.est.pkg_count))
        print("enc v      package lost:", float(self.est.v_meas_count)/float(self.est.pkg_count))
        print("imu ax     package lost:", float(self.est.ax_count)/float(self.est.pkg_count))
        print("imu ay     package lost:", float(self.est.ay_count)/float(self.est.pkg_count))
        print("imu psiDot package lost:", float(self.est.psiDot_count)/float(self.est.pkg_count))
        
        # Save data to files (unchanged paths and logic)
        homedir = os.path.expanduser("~")
        pathSave = os.path.join(homedir, "barc_data/estimator_output.npz")
        np.savez(pathSave, yaw_est_his=self.saved_psi_est, psiDot_est_his=self.saved_psiDot_est,
                 x_est_his=self.saved_x_est, y_est_his=self.saved_y_est, vx_est_his=self.saved_vx_est,
                 vy_est_his=self.saved_vy_est, ax_est_his=self.saved_ax_est, ay_est_his=self.saved_ay_est,
                 gps_time=self.est.gps_time, imu_time=self.est.imu_time, enc_time=self.est.enc_time,
                 inp_x_his=self.est.x_his, inp_y_his=self.est.y_his, inp_v_meas_his=self.est.v_meas_his,
                 inp_ax_his=self.est.ax_his, inp_ay_his=self.est.ay_his, inp_psiDot_his=self.est.psiDot_his,
                 inp_a_his=self.est.inp_a_his, inp_df_his=self.est.inp_df_his, flagVy=self.saved_switch,
                 roll_his=self.est.roll_his, pitch_his=self.est.pitch_his, wx_his=self.est.wx_his,
                 wy_his=self.est.wy_his, wz_his=self.est.wz_his, v_rl_his=self.est.v_rl_his,
                 v_rr_his=self.est.v_rr_his, v_fl_his=self.est.v_fl_his, v_fr_his=self.est.v_fr_his,
                 psi_raw_his=self.est.psi_raw_his)
        
        # Save individual sensor data (unchanged logic)
        pathSave = os.path.join(homedir, "barc_data/estimator_imu.npz")
        np.savez(pathSave, psiDot_his=self.imu.psiDot_his, roll_his=self.imu.roll_his,
                 pitch_his=self.imu.pitch_his, yaw_his=self.imu.yaw_his, ax_his=self.imu.ax_his,
                 ay_his=self.imu.ay_his, imu_time=self.imu.time_his)
        
        pathSave = os.path.join(homedir, "barc_data/estimator_gps.npz")
        np.savez(pathSave, x_his=self.gps.x_his, y_his=self.gps.y_his, gps_time=self.gps.time_his)
        
        pathSave = os.path.join(homedir, "barc_data/estimator_enc.npz")
        np.savez(pathSave, v_fl_his=self.enc.v_fl_his, v_fr_his=self.enc.v_fr_his,
                 v_rl_his=self.enc.v_rl_his, v_rr_his=self.enc.v_rr_his, enc_time=self.enc.time_his)
        
        pathSave = os.path.join(homedir, "barc_data/estimator_ecu.npz")
        np.savez(pathSave, a_his=self.ecu.a_his, df_his=self.ecu.df_his, ecu_time=self.ecu.time_his)
        
        print("Finished saving state estimation data")

class Estimator(object):
    """Object collecting estimated state data (unchanged logic from original)"""
    def __init__(self, parent_node, t0, loop_rate, a_delay, df_delay):
        self.node = parent_node
        
        # Initialize parameters (unchanged from original)
        dt = 1.0 / loop_rate
        self.dt = dt
        self.a_delay = a_delay
        self.df_delay = df_delay
        self.motor_his = [0.0]*int(a_delay/dt) if a_delay > 0 else [0.0]
        self.servo_his = [0.0]*int(df_delay/dt) if df_delay > 0 else [0.0]
        
        # Variables (unchanged from original)
        self.n_states = 6
        self.n_meas = 5
        self.L_gain = np.zeros((self.n_states, self.n_meas))
        
        # Load estimator gains (unchanged paths and logic)
        estimator_path = '/home/vd/barc_data/OBSERVER_6states_WORKS'
        self.Est_Gains_LS = sio.loadmat(estimator_path+'/Estimator_Gains_LS.mat')['Llmi']
        self.SchedVars_Limits_LS = sio.loadmat(estimator_path+'/Estimator_Gains_LS.mat')['SchedVars_Limits']
        self.Est_Gains_HS = sio.loadmat(estimator_path+'/Estimator_Gains_HS.mat')['Llmi']
        self.SchedVars_Limits_HS = sio.loadmat(estimator_path+'/Estimator_Gains_HS.mat')['SchedVars_Limits']
        
        self.index = 0
        self.C_obs = np.array([[1., 0., 0., 0., 0., 0.],  # vx
                               [0., 0., 1., 0., 0., 0.],  # omega
                               [0., 0., 0., 1., 0., 0.],  # x
                               [0., 0., 0., 0., 1., 0.],  # y
                               [0., 0., 0., 0., 0., 1.]]) # yaw
        
        # ROS 2 Publisher
        self.state_pub_pos = self.node.create_publisher(PosInfo, 'pos_info', 1)
        
        # Initialize state variables (unchanged from original)
        self.t0 = t0
        init_vx = self.node.get_parameter('simulator.init_vx').get_parameter_value().double_value
        
        self.x_est = 0.0
        self.y_est = 0.0
        self.vx_est = init_vx
        self.vy_est = 0.0
        self.v_est = 0.0
        self.ax_est = 0.0
        self.ay_est = 0.0
        self.yaw_est = 0.0
        self.psiDot_est = 0.0
        self.states_est = np.array([self.vx_est, self.vy_est, self.psiDot_est, self.x_est, self.y_est, self.yaw_est])
        
        # Time management (ROS 2 compatible)
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        self.prev_time = self.curr_time
        
        # History arrays (unchanged from original)
        self.x_est_his = []
        self.y_est_his = []
        self.vx_est_his = []
        self.vy_est_his = []
        self.v_est_his = []
        self.ax_est_his = []
        self.ay_est_his = []
        self.yaw_est_his = []
        self.psiDot_est_his = []
        self.time_his = []
        
        # Measurement/input sequence (unchanged from original)
        self.x_his = []
        self.y_his = []
        self.v_meas_his = []
        self.vy_meas_his = []
        self.ax_his = []
        self.ay_his = []
        self.psiDot_his = []
        self.inp_a_his = []
        self.inp_df_his = []
        self.psi_raw_his = []
        
        # Additional sensor data (unchanged from original)
        self.wx_his = []
        self.wy_his = []
        self.wz_his = []
        self.roll_his = []
        self.pitch_his = []
        self.v_rl_his = []
        self.v_rr_his = []
        self.v_fl_his = []
        self.v_fr_his = []
        
        # Package loss counters (unchanged from original)
        self.pkg_count = 0
        self.x_count = 0
        self.y_count = 0
        self.v_meas_count = 0
        self.ax_count = 0
        self.ay_count = 0
        self.psiDot_count = 0
        
        self.gps_time = []
        self.enc_time = []
        self.imu_time = []

    def estimateState(self, imu, gps, enc, ecu, sim, observer, AB_comp, L_comp):
        """State estimation main function (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        
        self.motor_his.append(ecu.a)
        self.servo_his.append(ecu.df)
        
        if self.curr_time > 0.02:
            y = np.array([enc.v_meas, imu.psiDot, gps.x, gps.y, imu.yaw])
        else:
            y = np.array([self.vx_est, imu.psiDot, gps.x, gps.y, sim.yaw])
        
        u = [self.servo_his.pop(0), self.motor_his.pop(0)]
        observer(self.states_est, y, u, AB_comp, L_comp)

    def GS_LPV_Est(self, states_est, y_meas, u, Continuous_AB_Comp, L_Gain_Comp):
        """Gain Scheduling LPV Estimator (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        Ts = self.curr_time - self.prev_time
        self.prev_time = self.curr_time
        
        states_est = self.states_est
        
        if self.curr_time > 0.02:
            steer = u[0]
            Vx = states_est[0]
            Vy = states_est[1]
            Theta = states_est[5]
        else:
            steer = u[0]
            Vx = y_meas[0]
            Vy = 0.0
            Theta = y_meas[4]
        
        Continuous_AB_Comp(Vx, Vy, Theta, steer)
        L_Gain_Comp(Vx, Vy, Theta, steer)
        
        self.states_est = states_est + (self.dt * dot((self.A_obs + dot(self.L_gain, self.C_obs)), states_est) +
                                       self.dt * dot(self.B_obs, u) - self.dt * dot(self.L_gain, y_meas))
        
        self.vx_est = self.states_est[0]
        self.vy_est = self.states_est[1]
        self.psiDot_est = self.states_est[2]
        self.x_est = self.states_est[3]
        self.y_est = self.states_est[4]
        self.yaw_est = self.states_est[5]
        
        self.ax_est = 0
        self.ay_est = 0
        self.index += 1

    def Continuous_AB_Comp(self, vx, vy, theta, steer):
        """LPV State Space computation (unchanged logic from original)"""
        lf, lr, m, I, Cf, Cr, mu = 0.125, 0.125, 1.98, 0.03, 60, 60, 0.05
        
        B11 = -(np.sin(steer) * Cf) / m
        B21 = (np.cos(steer) * Cf) / m
        B31 = (lf * Cf * np.cos(steer)) / I
        
        self.B_obs = np.array([[B11, 1.], [B21, 0.], [B31, 0.], [0., 0.], [0., 0.], [0., 0.]])
        
        A11 = -mu
        A12 = (np.sin(steer) * Cf) / (m*vx)
        A13 = (np.sin(steer) * Cf * lf) / (m*vx) + vy
        A22 = -(Cr + Cf * np.cos(steer)) / (m*vx)
        A23 = -(lf * Cf * np.cos(steer) - lr * Cr) / (m*vx) - vx
        A32 = -(lf * Cf * np.cos(steer) - lr * Cr) / (I*vx)
        A33 = -(lf * lf * Cf * np.cos(steer) + lr * lr * Cr) / (I*vx)
        
        self.A_obs = np.array([[A11, A12, A13, 0., 0., 0.], [0., A22, A23, 0., 0., 0.],
                               [0., A32, A33, 0., 0., 0.], [np.cos(theta), -np.sin(theta), 0., 0., 0., 0.],
                               [np.sin(theta), np.cos(theta), 0., 0., 0., 0.], [0., 0., 1., 0., 0., 0.]])

    def L_Gain_Comp(self, vx, vy, theta, steer):
        """Scheduling-based polytopic estimator gain (unchanged logic from original)"""
        mu = np.zeros((16, 1))
        
        if vx > self.SchedVars_Limits_LS[0,1]:
            SchedVars_Limits = self.SchedVars_Limits_HS
            Est_Gains = self.Est_Gains_HS
        else:
            SchedVars_Limits = self.SchedVars_Limits_LS
            Est_Gains = self.Est_Gains_LS
        
        result = np.zeros((self.n_states, self.n_meas))
        
        M_vx_despl_min = (SchedVars_Limits[0,1] - vx) / (SchedVars_Limits[0,1] - SchedVars_Limits[0,0])
        M_vy_despl_min = (SchedVars_Limits[1,1] - vy) / (SchedVars_Limits[1,1] - SchedVars_Limits[1,0])
        M_steer_min = (SchedVars_Limits[3,1] - steer) / (SchedVars_Limits[3,1] - SchedVars_Limits[3,0])
        M_theta_min = (SchedVars_Limits[3,1] - theta) / (SchedVars_Limits[3,1] - SchedVars_Limits[3,0])
        
        # Polytopic weights computation (unchanged logic)
        mu[0] = M_vx_despl_min * M_vy_despl_min * M_steer_min * M_theta_min
        mu[1] = M_vx_despl_min * M_vy_despl_min * M_steer_min * (1-M_theta_min)
        mu[2] = M_vx_despl_min * M_vy_despl_min * (1-M_steer_min) * M_theta_min
        mu[3] = M_vx_despl_min * M_vy_despl_min * (1-M_steer_min) * (1-M_theta_min)
        mu[4] = M_vx_despl_min * (1-M_vy_despl_min) * M_steer_min * M_theta_min
        mu[5] = M_vx_despl_min * (1-M_vy_despl_min) * M_steer_min * (1-M_theta_min)
        mu[6] = M_vx_despl_min * (1-M_vy_despl_min) * (1-M_steer_min) * M_theta_min
        mu[7] = M_vx_despl_min * (1-M_vy_despl_min) * (1-M_steer_min) * (1-M_theta_min)
        mu[8] = (1-M_vx_despl_min) * M_vy_despl_min * M_steer_min * M_theta_min
        mu[9] = (1-M_vx_despl_min) * M_vy_despl_min * M_steer_min * (1-M_theta_min)
        mu[10] = (1-M_vx_despl_min) * M_vy_despl_min * (1-M_steer_min) * M_theta_min
        mu[11] = (1-M_vx_despl_min) * M_vy_despl_min * (1-M_steer_min) * (1-M_theta_min)
        mu[12] = (1-M_vx_despl_min) * (1-M_vy_despl_min) * M_steer_min * M_theta_min
        mu[13] = (1-M_vx_despl_min) * (1-M_vy_despl_min) * M_steer_min * (1-M_theta_min)
        mu[14] = (1-M_vx_despl_min) * (1-M_vy_despl_min) * (1-M_steer_min) * M_theta_min
        mu[15] = (1-M_vx_despl_min) * (1-M_vy_despl_min) * (1-M_steer_min) * (1-M_theta_min)
        
        for i in range(0, 16):
            result += mu[i] * Est_Gains[:,:,i]
        
        self.L_gain = result

    def saveHistory(self):
        """Save history data (unchanged logic from original)"""
        self.time_his.append(self.curr_time)
        self.x_est_his.append(self.x_est)
        self.y_est_his.append(self.y_est)
        self.vx_est_his.append(self.vx_est)
        self.vy_est_his.append(self.vy_est)
        self.v_est_his.append(self.v_est)
        self.ax_est_his.append(self.ax_est)
        self.ay_est_his.append(self.ay_est)
        self.yaw_est_his.append(self.yaw_est)
        self.psiDot_est_his.append(self.psiDot_est)

# Sensor classes (ROS 2 compatible versions)
class SimulatorClass(object):
    """Object collecting simulator measurement data (ROS 2 compatible)"""
    def __init__(self, parent_node, t0):
        self.node = parent_node
        
        # ROS 2 Subscription
        self.sim_sub = self.node.create_subscription(
            SimulatorStates, 'simulatorStates', self.simulator_callback, 1)
        
        # Initialize variables (unchanged from original)
        init_vx = self.node.get_parameter('simulator.init_vx').get_parameter_value().double_value
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = init_vx
        self.vy = 0.0
        self.psiDot = 0.0

    def simulator_callback(self, data):
        """Simulator callback (unchanged logic from original)"""
        self.x = data.x
        self.y = data.y
        self.yaw = data.psi
        self.vx = data.vx
        self.vy = data.vy
        self.psiDot = data.psi_dot

class ImuClass(object):
    """Object collecting IMU measurement data (ROS 2 compatible)"""
    def __init__(self, parent_node, t0):
        self.node = parent_node
        
        # ROS 2 Subscription
        self.imu_sub = self.node.create_subscription(
            MyIMU, 'imu/data', self.imu_callback, 1)
        
        # Initialize variables (unchanged from original)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.ax = 0.0
        self.ay = 0.0
        self.psiDot = 0.0
        
        # History arrays (unchanged from original)
        self.roll_his = [0.0]
        self.pitch_his = [0.0]
        self.yaw_his = [0.0]
        self.ax_his = [0.0]
        self.ay_his = [0.0]
        self.psiDot_his = [0.0]
        
        # Time management (ROS 2 compatible)
        self.t0 = t0
        self.time_his = [0.0]
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        self.prev_time = self.curr_time

    def imu_callback(self, data):
        """IMU callback (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        
        self.roll = data.roll
        self.pitch = data.pitch
        self.yaw = data.yaw
        self.psiDot = data.psi_dot
        self.ax = data.ax
        self.ay = data.ay
        
        self.saveHistory()

    def saveHistory(self):
        """Save IMU history (unchanged logic from original)"""
        self.time_his.append(self.curr_time)
        self.yaw_his.append(self.yaw)
        self.psiDot_his.append(self.psiDot)
        self.ax_his.append(self.ax)
        self.ay_his.append(self.ay)
        self.roll_his.append(self.roll)
        self.pitch_his.append(self.pitch)

class GpsClass(object):
    """Object collecting GPS measurement data (ROS 2 compatible)"""
    def __init__(self, parent_node, t0):
        self.node = parent_node
        
        # ROS 2 Subscription (uncomment if GPS is available)
        # self.gps_sub = self.node.create_subscription(
        #     HedgePos, 'hedge_pos', self.gps_callback, 1)
        
        # Initialize variables (unchanged from original)
        self.angle = 0.0
        self.x = 0.0
        self.y = 0.0
        self.x_ply = 0.0
        self.y_ply = 0.0
        
        # History arrays (unchanged from original)
        self.angle_his = np.array([0.0])
        self.x_his = np.array([0.0])
        self.y_his = np.array([0.0])
        self.x_ply_his = np.array([0.0])
        self.y_ply_his = np.array([0.0])
        
        # Time management (ROS 2 compatible)
        self.t0 = t0
        self.time_his = np.array([0.0])
        self.time_ply_his = np.array([0.0])
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0

    def gps_callback(self, data):
        """GPS callback (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        dist = np.sqrt((data.x_m-self.x_his[-1])**2+(data.y_m-self.y_his[-1])**2)
        
        self.x = data.x_m
        self.y = data.y_m
        
        # Polynomial interpolation (unchanged logic from original)
        n_intplt = 50
        if size(self.x_ply_his,0) > n_intplt:
            x_intplt = self.x_ply_his[-n_intplt:]
            y_intplt = self.y_ply_his[-n_intplt:]
            t_intplt = self.time_ply_his[-n_intplt:]-self.time_ply_his[-n_intplt]
            t_matrix = vstack([t_intplt**2, t_intplt, ones(n_intplt)]).T
            c_X = linalg.lstsq(t_matrix, x_intplt)[0]
            c_Y = linalg.lstsq(t_matrix, y_intplt)[0]
            self.x_ply = polyval(c_X, self.curr_time-self.time_ply_his[-n_intplt])
            self.y_ply = polyval(c_Y, self.curr_time-self.time_ply_his[-n_intplt])
        
        self.saveHistory()

    def saveHistory(self):
        """Save GPS history (unchanged logic from original)"""
        self.time_his = np.append(self.time_his, self.curr_time)
        self.angle_his = np.append(self.angle_his, self.angle)
        self.x_his = np.append(self.x_his, self.x)
        self.y_his = np.append(self.y_his, self.y)
        self.x_ply_his = np.append(self.x_ply_his, self.x_ply)
        self.y_ply_his = np.append(self.y_ply_his, self.y_ply)
        self.time_ply_his = np.append(self.time_ply_his, self.curr_time)

class EncClass(object):
    """Object collecting encoder measurement data (ROS 2 compatible)"""
    def __init__(self, parent_node, t0):
        self.node = parent_node
        
        # ROS 2 Subscription
        self.enc_sub = self.node.create_subscription(
            VelEst, 'vel_est', self.enc_callback, 1)
        
        # Initialize variables (unchanged from original)
        self.v_fl = 0.0
        self.v_fr = 0.0
        self.v_rl = 0.0
        self.v_rr = 0.0
        self.v_meas = 0.0
        
        # History arrays (unchanged from original)
        self.v_fl_his = []
        self.v_fr_his = []
        self.v_rl_his = []
        self.v_rr_his = []
        self.v_meas_his = []
        
        # Time and counting variables (unchanged from original)
        self.v_count = 0
        self.v_prev = 0.0
        self.t0 = t0
        self.time_his = []
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0

    def enc_callback(self, data):
        """Encoder callback (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        
        self.v_fl = data.vel_fl
        self.v_fr = data.vel_fr
        self.v_rl = data.vel_bl
        self.v_rr = data.vel_br
        v_est = (self.v_rl + self.v_rr)/2
        
        if v_est != self.v_prev:
            self.v_meas = v_est
            self.v_prev = v_est
            self.v_count = 0
        else:
            self.v_count += 1
            if self.v_count > 40:
                self.v_meas = 0
        
        self.saveHistory()

    def saveHistory(self):
        """Save encoder history (unchanged logic from original)"""
        self.time_his.append(self.curr_time)
        self.v_fl_his.append(self.v_fl)
        self.v_fr_his.append(self.v_fr)
        self.v_rl_his.append(self.v_rl)
        self.v_rr_his.append(self.v_rr)
        self.v_meas_his.append(self.v_meas)

class EcuClass(object):
    """Object collecting ECU command data (ROS 2 compatible)"""
    def __init__(self, parent_node, t0):
        self.node = parent_node
        
        # ROS 2 Subscription
        self.ecu_sub = self.node.create_subscription(
            ECU, 'ecu', self.ecu_callback, 1)
        
        # Initialize variables (unchanged from original)
        self.a = 0.0
        self.df = 0.0
        
        # History arrays (unchanged from original)
        self.a_his = []
        self.df_his = []
        
        # Time management (ROS 2 compatible)
        self.t0 = t0
        self.time_his = []
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0

    def ecu_callback(self, data):
        """ECU callback (unchanged logic from original)"""
        self.curr_time = self.node.get_clock().now().nanoseconds / 1e9 - self.t0
        
        self.a = data.motor
        self.df = data.servo
        
        self.saveHistory()

    def saveHistory(self):
        """Save ECU history (unchanged logic from original)"""
        self.time_his.append(self.curr_time)
        self.a_his.append(self.a)
        self.df_his.append(self.df)

def main(args=None):
    """Main function for ROS 2 node"""
    rclpy.init(args=args)
    
    try:
        estimator_node = StateEstimatorNode()
        rclpy.spin(estimator_node)
    except KeyboardInterrupt:
        pass
    finally:
        if 'estimator_node' in locals():
            estimator_node.save_data_on_shutdown()
            estimator_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
