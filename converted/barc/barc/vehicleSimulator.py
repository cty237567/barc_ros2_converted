#!/usr/bin/env python3
"""
    File  : vehicleSimulator.py  (ROS 2 compatible)
    Author: Shuqi Xu, updated by Eugenio Alcala – ROS 2 port 2025
"""

# --- standard & third-party ---
import os, sys
from numpy import tan, arctan, cos, sin, pi
from numpy.random import randn
import numpy as np
import scipy                         # kept for future use
import matplotlib.pyplot as plt      # kept for future use

# --- ROS 2 ---
import rclpy
from rclpy.node import Node

# --- local import paths ---
HERE = os.path.dirname(__file__)
sys.path.extend([
    os.path.join(HERE, 'ControllerObject'),   # ← corrected folder name
    os.path.join(HERE, 'Utilities')
])

# ---  custom messages  ---
from barc.msg import ECU, PosInfo, VelEst, SimulatorStates, MyIMU
# If Marvelmind messages are available in ROS 2 install:
# from marvelmind_nav.msg import HedgeImuFusion, HedgePos

np.set_printoptions(formatter={'float': lambda x: f"{x:0.3f}"})


# ===================================================================
#                       MAIN  CONTAINER  NODE
# ===================================================================
class VehicleSimulator(Node):
    """Runs the full dynamics + sensor simulators at the chosen rate."""

    def __init__(self):
        super().__init__('simulator')

        # ---------------- parameters (identical names, dots not slashes) ----
        self.declare_parameter('simulator.gps_freq_update',   5.0)   # Hz
        self.declare_parameter('simulator.dt',                0.01)  # s
        self.declare_parameter('simulator.lowLevelDyn',       False)
        self.declare_parameter('simulator.delay_a',           0.00)
        self.declare_parameter('simulator.delay_df',          0.00)

        # vehicle & tyre parameters (kept global for minimal change)
        for p, d in [('lf',0.125), ('lr',0.125), ('m',1.98), ('Iz',0.03),
                     ('simulator.c_f',60.0), ('simulator.B',1.0),
                     ('simulator.C',1.0), ('simulator.mu',0.05),
                     ('simulator.init_vx',0.2),
                     ('simulator.ax_std',0.0), ('simulator.ay_std',0.0),
                     ('simulator.psiDot_std',0.0), ('simulator.psi_std',0.0),
                     ('simulator.n_bound',3.0),
                     ('simulator.x_std',0.0), ('simulator.y_std',0.0),
                     ('simulator.v_std',0.0)]:
            self.declare_parameter(p, d)

        # ---------------- helpers & sub-modules ----------------------------
        self.gps_freq_update = self.get_parameter('simulator.gps_freq_update').value
        self.dt              = self.get_parameter('simulator.dt').value
        self.low_level_dyn   = self.get_parameter('simulator.lowLevelDyn').value

        self.get_logger().info(f'[SIMULATOR] Low-level dynamics: {self.low_level_dyn}')

        self.sim = Simulator(self)              # dynamics model
        self.imu = ImuClass(self)
        self.gps = GpsClass(self, self.gps_freq_update, self.dt)
        self.enc = EncClass(self)
        self.ecu = EcuClass(self)               # subscriber

        # history buffers for actuator delay
        delay_a  = self.get_parameter('simulator.delay_a').value
        delay_df = self.get_parameter('simulator.delay_df').value
        self.a_his  = [0.0]*int(delay_a / self.dt)
        self.df_his = [0.0]*int(delay_df/ self.dt)
        self.servo_state = 0.0                  # for 1st-order servo

        # publisher
        self.sim_pub = self.create_publisher(SimulatorStates, 'simulatorStates', 1)
        self.sim_msg = SimulatorStates()

        # timer – runs at 1/dt
        self.create_timer(self.dt, self.main_loop)
        self.get_logger().info('Vehicle simulator running …')

    # ------------------------------------------------------------------
    def main_loop(self):
        """Core loop; identical algebra, ROS 2 I/O only changed."""
        # copy latest ECU command into delay buffers
        self.a_his.append(self.ecu.u[0])
        self.df_his.append(self.ecu.u[1])

        # apply delays + optional first-order servo dynamics
        if self.low_level_dyn:
            Tf = 0.07
            self.servo_state = (1 - self.dt/Tf)*self.servo_state + (self.dt/Tf)*self.df_his.pop(0)
            u_cmd = [self.a_his.pop(0), self.servo_state]
        else:
            u_cmd = [self.a_his.pop(0), self.df_his.pop(0)]

        # propagate vehicle model
        self.sim.f(u_cmd)

        # publish ground-truth simulator state
        self.sim_msg.x       = self.sim.x
        self.sim_msg.y       = self.sim.y
        self.sim_msg.vx      = self.sim.vx
        self.sim_msg.vy      = self.sim.vy
        self.sim_msg.psi     = self.sim.yaw
        self.sim_msg.psi_dot = self.sim.psiDot
        self.sim_pub.publish(self.sim_msg)

        # update and publish sensor emulators
        self.imu.update(self.sim);  self.imu.publish()
        self.gps.update(self.sim);  self.gps.publish()
        self.enc.update(self.sim);  self.enc.publish()

        # keep history (unchanged)
        self.sim.saveHistory()


# ===================================================================
#                      SUB-MODULE   CLASSES
# ===================================================================
class Simulator:
    """Bicycle model + simple tyre forces (unchanged maths)."""
    def __init__(self, node: Node):
        gp = lambda p: node.get_parameter(p).value
        self.L_f = gp('lf');  self.L_r = gp('lr')
        self.m   = gp('m');   self.I_z = gp('Iz')
        self.c_f = gp('simulator.c_f')
        self.B   = gp('simulator.B');   self.C = gp('simulator.C')
        self.mu  = gp('simulator.mu');  self.g = 9.81
        self.vx  = gp('simulator.init_vx')
        self.dt  = gp('simulator.dt')

        # initial conditions
        self.x=self.y=0.0; self.vy=self.ax=self.ay=self.yaw=self.psiDot=0.0

        # history for optional offline analysis
        self.x_his=[]; self.y_his=[]; self.vx_his=[]; self.vy_his=[]
        self.ax_his=[]; self.ay_his=[]; self.psiDot_his=[]; self.time_his=[]

    # --------------------------------------------------------------
    def f(self, u):
        a_F=a_R=0.0
        if abs(self.vx) > 0.2:
            a_F = u[1] - arctan((self.vy + self.L_f*self.psiDot)/abs(self.vx))
            a_R = arctan((-self.vy + self.L_r*self.psiDot)/abs(self.vx))
        FyF, FyR = 60*a_F, 60*a_R
        if abs(a_F) > 30*pi/180 or abs(a_R) > 30*pi/180:
            print('[SIM] WARNING: large slip angles')

        # state update (identical to original)
        self.x      += self.dt*(cos(self.yaw)*self.vx - sin(self.yaw)*self.vy)
        self.y      += self.dt*(sin(self.yaw)*self.vx + cos(self.yaw)*self.vy)
        self.vx     += self.dt*(self.ax + self.psiDot*self.vy)
        self.vy     += self.dt*(self.ay - self.psiDot*self.vx)
        self.ax      = u[0] - self.mu*self.vx - FyF/self.m*sin(u[1])
        self.ay      = (FyF*cos(u[1])+FyR)/self.m
        self.yaw    += self.dt*self.psiDot
        self.psiDot += self.dt*((self.L_f*FyF*cos(u[1]) - self.L_r*FyR)/self.I_z)
        self.vx      = abs(self.vx)

    def saveHistory(self):
        self.x_his.append(self.x);  self.y_his.append(self.y)
        self.vx_his.append(self.vx); self.vy_his.append(self.vy)
        self.ax_his.append(self.ax); self.ay_his.append(self.ay)
        self.psiDot_his.append(self.psiDot)

# --------------------------------------------------  IMU
class ImuClass:
    def __init__(self, node: Node):
        self.node=node
        self.pub  = node.create_publisher(MyIMU, 'imu/data', 1)
        gp = lambda p: node.get_parameter(p).value
        self.ax_std=gp('simulator.ax_std'); self.ay_std=gp('simulator.ay_std')
        self.psiDot_std=gp('simulator.psiDot_std'); self.psi_std=gp('simulator.psi_std')
        self.n_bound=gp('simulator.n_bound')
        self.msg=MyIMU()

    def update(self, sim: Simulator):
        nb=self.n_bound
        self.msg.ax     = sim.ax     + np.clip(self.ax_std    *randn(),-self.ax_std*nb,    self.ax_std*nb)
        self.msg.ay     = sim.ay     + np.clip(self.ay_std    *randn(),-self.ay_std*nb,    self.ay_std*nb)
        self.msg.psi_dot= sim.psiDot + np.clip(self.psiDot_std*randn(),-self.psiDot_std*nb,self.psiDot_std*nb)
        self.msg.yaw    = sim.yaw    + np.clip(self.psi_std   *randn(),-self.psi_std*nb,   self.psi_std*nb)
        self.msg.roll = self.msg.pitch = 0.0

    def publish(self):  self.pub.publish(self.msg)

# --------------------------------------------------  GPS
class GpsClass:
    def __init__(self, node: Node, freq_update: float, dt: float):
        self.node=node
        # HedgePos message kept; replace with your GPS msg if different
        from marvelmind_nav.msg import HedgePos          # imported lazily
        self.msg_type = HedgePos
        self.pub  = node.create_publisher(HedgePos, 'hedge_pos', 1)
        gp=lambda p: node.get_parameter(p).value
        self.x_std=gp('simulator.x_std'); self.y_std=gp('simulator.y_std')
        self.n_bound=gp('simulator.n_bound')
        self.thUpdate = int((1.0/freq_update)/dt)
        self.counter=0
        self.msg=HedgePos()

    def update(self, sim: Simulator):
        nb=self.n_bound
        self.x = sim.x + np.clip(self.x_std*randn(),-self.x_std*nb,self.x_std*nb)
        self.y = sim.y + np.clip(self.y_std*randn(),-self.y_std*nb,self.y_std*nb)

    def publish(self):
        if self.counter >= self.thUpdate:
            self.counter=0
            self.msg.x_m=self.x; self.msg.y_m=self.y
            self.pub.publish(self.msg)
        else:
            self.counter+=1

# --------------------------------------------------  Encoder
class EncClass:
    def __init__(self, node: Node):
        self.node=node
        self.pub  = node.create_publisher(VelEst, 'vel_est', 1)
        gp=lambda p: node.get_parameter(p).value
        self.v_std=gp('simulator.v_std'); self.n_bound=gp('simulator.n_bound')
        self.msg=VelEst()

    def update(self, sim: Simulator):
        nb=self.n_bound
        true_v = (sim.vx**2 + sim.vy**2)**0.5
        self.v = true_v + np.clip(self.v_std*randn(), -self.v_std*nb, self.v_std*nb)

    def publish(self):
        self.msg.vel_fl=self.msg.vel_fr=self.msg.vel_bl=self.msg.vel_br=self.msg.vel_est=self.v
        self.pub.publish(self.msg)

# --------------------------------------------------  ECU subscriber
class EcuClass:
    def __init__(self, node: Node):
        self.u=[0.0,0.0]
        node.create_subscription(ECU, 'ecu', self.cb, 1)
    def cb(self,msg: ECU):  self.u=[msg.motor, msg.servo]

# ===================================================================
#                               main()
# ===================================================================
def main(args=None):
    rclpy.init(args=args)
    node = VehicleSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
