#!/usr/bin/env python3
"""
    File name: Learning-LPV-MPC.py (ROS 2 Compatible)
    Author: Eugenio Alcala
    Email: eugenio.alcala@upc.edu.edu
    Date: 09/30/2018
    Python Version: 3.5+ (Migrated for ROS 2)
"""

import os
import sys
import datetime
import numpy as np
import scipy.io as sio
import pickle
import matplotlib.pyplot as plt
import time

# ROS 2 imports
import rclpy
from rclpy.node import Node

# Local imports (ensure these paths match your package structure)
sys.path.append(os.path.join(sys.path[0], 'ControllerObject'))
sys.path.append(os.path.join(sys.path[0], 'Utilities'))

from barc.Utilities.trackInitialization import Map, wrap
from barc.msg import ECU, Prediction, RacingInfo, MyPlanning
from barc.Utilities.utilities import Regression, Curvature
from barc.Utilities.dataStructures import LMPCprediction, EstimatorData, PlanningData, ClosedLoopDataObj
from barc.ControllerObject.PathFollowingLPVMPC import PathFollowingLPV_MPC, ABC_computation_5SV

np.set_printoptions(formatter={'float': lambda x: "{0:0.3f}".format(x)})

class LPVMPCNode(Node):
    def __init__(self):
        super().__init__('lpv_mpc')
        
        # Declare parameters that were previously fetched via rospy.get_param
        self.declare_parameter('N', 20)
        self.declare_parameter('lf', 0.125)
        self.declare_parameter('lr', 0.125)
        self.declare_parameter('m', 1.98)
        self.declare_parameter('Iz', 0.03)
        self.declare_parameter('Cf', 60.0)
        self.declare_parameter('Cr', 60.0)
        self.declare_parameter('mu', 0.05)
        self.declare_parameter('halfWidth', 0.8)
        self.declare_parameter('control.mode', 'simulation')
        self.declare_parameter('TrajectoryPlanner.max_vel', 3.0)
        self.declare_parameter('control.mode', 'default')
        self.declare_parameter('control.N', 20)
        self.declare_parameter('halfWidth', 0.5)
        self.declare_parameter('trackShape', 'oval')
        
        # ROS 2 Publishers (equivalent to rospy.Publisher)
        self.input_commands = self.create_publisher(ECU, 'ecu', 1)
        self.pred_treajecto = self.create_publisher(Prediction, 'OL_predictions', 1)
        self.racing_info_pub = self.create_publisher(RacingInfo, 'Racing_Info', 1)
        
        # Get parameters using ROS 2 API
        self.mode = self.get_parameter('control.mode').get_parameter_value().string_value
        self.N = self.get_parameter('control.N').get_parameter_value().integer_value
        
        self.loop_rate = 30.0
        self.dt = 1.0/self.loop_rate
        
        # Initialize the main control logic
        self.main()
        
    def main(self):
        # Controller parameters (unchanged from original)
        Steering_Delay = 0
        Velocity_Delay = 0
        NN_LPV_MPC = False
        
        # OFFLINE planning from LPV-MPP racing (unchanged path logic)
        planning_path = '/home/vd/ros2_ws/src/barc/barc/data/Planner_Refs'
        
        # Load MATLAB data files (unchanged)
        CURV_Planner = sio.loadmat(planning_path+'/LPV_MPC_PLANNING_1_.mat')['pCURV']
        VEL_Planner = sio.loadmat(planning_path+'/LPV_MPC_PLANNING_1_.mat')['pnew_Vx']
        X_Planner = sio.loadmat(planning_path+'/LPV_MPC_PLANNING_1_.mat')['pxp']
        Y_Planner = sio.loadmat(planning_path+'/LPV_MPC_PLANNING_1_.mat')['pyp']
        PSI_Planner = sio.loadmat(planning_path+'/LPV_MPC_PLANNING_1_.mat')['pyaw']
        
        # Objects initialization (passing 'self' as parent node for ROS 2)
        OL_predictions = Prediction()
        cmd = ECU()
        rac_info = RacingInfo()
        cmd.servo = 0.0
        cmd.motor = 0.0
        ClosedLoopData = ClosedLoopDataObj(self.dt, 6000, 0)
        estimatorData = EstimatorData(self)  # Pass self as parent node
        map_obj = Map(self)  # Pass self as parent node
        planning_data = PlanningData(self)  # Pass self as parent node
        
        first_it = 1
        NumberOfLaps = 10
        
        # Initialize variables for main loop (unchanged)
        GlobalState = np.zeros(6)
        LocalState = np.zeros(6)
        HalfTrack = 0
        LapNumber = 0
        RunController = 1
        Counter = 0
        CounterRacing = 0
        uApplied = np.array([0.0, 0.0])
        oldU = np.array([0.0, 0.0])
        
        # Data logging arrays (unchanged)
        RMSE_ve = np.zeros(NumberOfLaps)
        RMSE_ye = np.zeros(NumberOfLaps)
        RMSE_thetae = np.zeros(NumberOfLaps)
        RMSE_acc_y = np.zeros(NumberOfLaps)
        RMSE_matrix = np.zeros(NumberOfLaps)
        Norm_matrix = np.zeros((NumberOfLaps,3))
        
        ALL_LOCAL_DATA = np.zeros((2000,8))
        GLOBAL_DATA = np.zeros((2000,3))
        PREDICTED_DATA = np.zeros((2000,120))
        TLAPTIME = np.zeros((30,1))
        ELAPSD_TIME = np.zeros((2000,1))
        IDENT_DATA = np.zeros((2000,5))
        Data_for_RMSE = np.zeros((2000,4))
        
        References = np.array([0.0, 0.0, 0.0, 1.0])
        
        # Loop variables (unchanged)
        TimeCounter = 0
        PlannerCounter = 0
        count = True
        index = 0
        start_LapTimer = datetime.datetime.now()
        insideTrack = 1
        
        # Wait for initialization (equivalent to rospy.sleep)
        time.sleep(1)
        
        vel_ref = 1
        Cf_new = 60
        SS = 0
        
        # PATH TRACKING TUNING (unchanged parameters)
        Q = np.diag([100.0, 1.0, 1.0, 20.0, 0.0, 900.0])
        R = 0.5*0.5 * np.diag([1.0, 1.0])
        dR = 1.5*25 * np.array([1.3, 1.0])
        Controller = PathFollowingLPV_MPC(self, Q, R, dR, self.N, vel_ref, self.dt, map_obj, "OSQP", Steering_Delay, Velocity_Delay)
        
        # RACING TRAJECTORY TRACKING TUNING (unchanged parameters)
        Q = np.diag([400.0, 1.0, 1.0, 20.0, 0.0, 1100.0])
        R = 0.0 * np.diag([1.0, 1.0])
        dR = np.array([100.0, 45.0])
        Controller_TT = PathFollowingLPV_MPC(self, Q, R, dR, self.N, vel_ref, self.dt, map_obj, "OSQP", Steering_Delay, Velocity_Delay)
        
        L_LPV_States_Prediction = np.zeros((self.N,6))
        LPV_States_Prediction = np.zeros((self.N,6))
        
        # Main control loop (logic unchanged, only ROS 2 compatibility)
        while rclpy.ok() and RunController == 1:
            # Process ROS callbacks
            rclpy.spin_once(self, timeout_sec=0.0)
            
            # Read Measurements (unchanged logic)
            GlobalState[:] = estimatorData.CurrentState
            LocalState[:] = estimatorData.CurrentState
            
            if LocalState[0] < 0.01:
                LocalState[0] = 0.01
            
            if LapNumber == 0:  # Path tracking (unchanged logic)
                LocalState[4], LocalState[3], LocalState[5], insideTrack = map_obj.getLocalPosition(GlobalState[3], GlobalState[4], GlobalState[5])
                
                if LocalState[4] >= 3*map_obj.TrackLength/4:
                    HalfTrack = 1
                
                new_Ref = np.array([0.0, 0.0, 0.0, 1.0])
                References = np.vstack((References, new_Ref))
            
            else:  # Trajectory tracking (unchanged logic)
                GlobalState[5] = GlobalState[5]-2*np.pi*LapNumber
                GlobalState[5] = wrap(GlobalState[5])
                PSI_Planner[0,PlannerCounter] = wrap(PSI_Planner[0,PlannerCounter])
                
                # Online planning data (unchanged logic)
                new_Ref = np.array([planning_data.x_d[0], planning_data.y_d[0], planning_data.psi_d[0], planning_data.vx_d[0]])
                References = np.vstack((References, np.transpose(new_Ref)))
                
                max_window = 0
                if index <= max_window:
                    if index == 0:
                        X_REF_vector = planning_data.x_d[0:self.N+max_window]
                        Y_REF_vector = planning_data.y_d[0:self.N+max_window]
                        YAW_REF_vector = planning_data.psi_d[0:self.N+max_window]
                        VEL_REF_vector = planning_data.vx_d[0:self.N+max_window]
                        CURV_REF_vector = planning_data.curv_d[0:self.N+max_window]
                    
                    x_ref = X_REF_vector[index:index+self.N]
                    y_ref = Y_REF_vector[index:index+self.N]
                    yaw_ref = YAW_REF_vector[index:index+self.N]
                    vel_ref = VEL_REF_vector[index:index+self.N]
                    curv_ref = CURV_REF_vector[index:index+self.N]
                    index += 1
                else:
                    index = 0
                
                LocalState[4], Xerror, LocalState[5], LocalState[3] = Body_Frame_Errors(GlobalState[3], GlobalState[4], GlobalState[5], x_ref[0], y_ref[0], yaw_ref[0], SS, LocalState[0], LocalState[1], curv_ref[0], self.dt)
                SS = LocalState[4]
            
            # END OF THE LAP logic (unchanged)
            if (HalfTrack == 1 and (LocalState[4] <= map_obj.TrackLength/4)):
                HalfTrack = 0
                LapNumber += 1
                SS = 0
                PlannerCounter = 0
                TimeCounter = 0
                
                TotalLapTime = datetime.datetime.now() - start_LapTimer
                print('Lap completed in', TotalLapTime, 'seconds. Starting lap:', LapNumber, '\n')  # Python 3 print
                TLAPTIME[LapNumber-1] = TotalLapTime.total_seconds()
                start_LapTimer = datetime.datetime.now()
            
            elif ((LapNumber >= 1) and (np.abs(GlobalState[3])<0.1) and (LocalState[4] >= (map_obj.TrackLength - map_obj.TrackLength/10))):
                LapNumber += 1
                SS = 0
                
                TotalLapTime = datetime.datetime.now() - start_LapTimer
                print('Lap completed in', TotalLapTime, 'seconds. Starting lap:', LapNumber, '. PlannerCounter =', PlannerCounter, '\n')  # Python 3 print
                TLAPTIME[LapNumber-1] = TotalLapTime.total_seconds()
                start_LapTimer = datetime.datetime.now()
                
                if LapNumber > NumberOfLaps:
                    print('RunController = 0')
                    RunController = 0
            
            startTimer = datetime.datetime.now()
            oldU = uApplied
            uApplied = np.array([cmd.servo, cmd.motor])
            
            # Controller logic (unchanged)
            if LapNumber == 0:
                Controller.OldSteering.append(cmd.servo)
                Controller.OldAccelera.append(cmd.motor)
                Controller.OldSteering.pop(0)
                Controller.OldAccelera.pop(0)
            else:
                Controller_TT.OldSteering.append(cmd.servo)
                Controller_TT.OldAccelera.append(cmd.motor)
                Controller_TT.OldSteering.pop(0)
                Controller_TT.OldAccelera.pop(0)
            
            # Publish input (ROS 2 compatible)
            self.input_commands.publish(cmd)
            
            # MPC solving logic (unchanged)
            if first_it < 10:
                vel_ref = np.ones(self.N)
                xx, uu = predicted_vectors_generation(self.N, LocalState, uApplied, self.dt)
                Controller.solve(LocalState[0:6], xx, uu, NN_LPV_MPC, vel_ref, 0, 0, 0, first_it)
                first_it = first_it + 1
                
                Controller.OldPredicted = np.hstack((Controller.OldSteering[0:len(Controller.OldSteering)-1], Controller.uPred[Controller.steeringDelay:Controller.N,0]))
                Controller.OldPredicted = np.concatenate((np.matrix(Controller.OldPredicted).T, np.matrix(Controller.uPred[:,1]).T), axis=1)
            else:
                NN_LPV_MPC = False
                if LapNumber == 0:
                    vel_ref = np.ones(self.N+1)
                    curv_ref = np.zeros(self.N)
                    
                    LPV_States_Prediction, A_L, B_L, C_L = Controller.LPVPrediction(LocalState[0:6], Controller.uPred, vel_ref, curv_ref, Cf_new, LapNumber)
                    Controller.solve(LPV_States_Prediction[0,:], LPV_States_Prediction, Controller.uPred, NN_LPV_MPC, vel_ref, A_L, B_L, C_L, first_it)
                    Controller_TT.uPred = Controller.uPred
                else:
                    LPV_States_Prediction, A_L, B_L, C_L = Controller_TT.LPVPrediction(LocalState[0:6], Controller_TT.uPred, vel_ref, curv_ref, Cf_new, LapNumber)
                    Controller_TT.solve(LocalState[0:6], 0.0, Controller_TT.uPred, NN_LPV_MPC, vel_ref, A_L, B_L, C_L, first_it)
            
            # Data logging (unchanged logic)
            if first_it > 19:
                new_LPV_States_Prediction = LPV_States_Prediction[0, :]
                for i in range(1,self.N):
                    new_LPV_States_Prediction = np.hstack((new_LPV_States_Prediction, LPV_States_Prediction[i,:]))
                PREDICTED_DATA[Counter,:] = new_LPV_States_Prediction
            
            # Apply control commands (unchanged logic)
            if LapNumber == 0:
                cmd.servo = Controller.uPred[0 + Controller.steeringDelay, 0]
                cmd.motor = Controller.uPred[0 + Controller.velocityDelay, 1]
            else:
                cmd.servo = Controller_TT.uPred[0 + Controller.steeringDelay, 0]
                cmd.motor = Controller_TT.uPred[0 + Controller.velocityDelay, 1]
            
            endTimer = datetime.datetime.now()
            deltaTimer = endTimer - startTimer
            
            # Record Prediction (unchanged logic)
            if LapNumber < 1:
                OL_predictions.s = Controller.xPred[:, 4].tolist()
                OL_predictions.ex = []
                OL_predictions.ey = Controller.xPred[:, 5].tolist()
                OL_predictions.epsi = Controller.xPred[:, 3].tolist()
            else:
                OL_predictions.s = Controller_TT.xPred[:, 4].tolist()
                OL_predictions.ex = []
                OL_predictions.ey = Controller_TT.xPred[:, 5].tolist()
                OL_predictions.epsi = Controller_TT.xPred[:, 3].tolist()
                ALL_LOCAL_DATA[CounterRacing,:] = np.hstack((LocalState, uApplied))
                GLOBAL_DATA[CounterRacing,:] = [GlobalState[3], GlobalState[4], GlobalState[5]]
                CounterRacing += 1
            
            # Publish predictions and racing info (ROS 2 compatible)
            self.pred_treajecto.publish(OL_predictions)
            ELAPSD_TIME[Counter,:] = deltaTimer.total_seconds()
            
            rac_info.lap_number = LapNumber  # Adjust field names as per your ROS 2 message definition
            self.racing_info_pub.publish(rac_info)
            
            # Loop management (unchanged logic)
            TimeCounter += 1
            PlannerCounter += 1
            
            if PlannerCounter > 999:
                cmd.servo = 0
                cmd.motor = 0
                self.input_commands.publish(cmd)
                
                # Data saving (unchanged logic)
                day = '31_7_19'
                num_test = 'Test_1'
                newpath = '/home/euge/GitHub/barc/results_simu_test/'+day+'/'+num_test+'/'
                if not os.path.exists(newpath):
                    os.makedirs(newpath)
                np.savetxt(newpath+'/ALL_LOCAL_DATA.dat', ALL_LOCAL_DATA, fmt='%.5e')
                np.savetxt(newpath+'/PREDICTED_DATA.dat', PREDICTED_DATA, fmt='%.5e')
                np.savetxt(newpath+'/GLOBAL_DATA.dat', GLOBAL_DATA, fmt='%.5e')
                np.savetxt(newpath+'/References.dat', References, fmt='%.5e')
                np.savetxt(newpath+'/TLAPTIME.dat', TLAPTIME, fmt='%.5e')
                np.savetxt(newpath+'/ELAPSD_TIME.dat', ELAPSD_TIME, fmt='%.5e')
                return  # Exit gracefully instead of quit()
            
            Counter += 1
            # Sleep equivalent for ROS 2
            time.sleep(self.dt)

# Supporting functions (unchanged logic, Python 3 compatible)
def Body_Frame_Errors(x, y, psi, xd, yd, psid, s0, vx, vy, curv, dt):
    ex = (x-xd)*np.cos(psid) + (y-yd)*np.sin(psid)
    ey = -(x-xd)*np.sin(psid) + (y-yd)*np.cos(psid)
    epsi = wrap(psi - psid)
    s = s0 + ((vx*np.cos(epsi) - vy*np.sin(epsi)) / (1-ey*curv)) * dt
    return s, ex, ey, epsi

def predicted_vectors_generation(Hp, LocalState, uu_Old, Ts):
    # Unchanged from original
    xx = np.array([[LocalState[0]+0.05, LocalState[1], LocalState[2], 0.0001, LocalState[4], 0.0001],
                   [LocalState[0]+0.2, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.01, 0.0001],
                   [LocalState[0]+0.4, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.02, 0.0001],
                   [LocalState[0]+0.6, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.04, 0.0001],
                   [LocalState[0]+0.7, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.07, 0.0001],
                   [LocalState[0]+0.8, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.1, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.14, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.18, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.23, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.55, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.66, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.77, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+0.89, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.00, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.19, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.39, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.59, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.79, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.89, 0.0001],
                   [LocalState[0]+0.9, LocalState[1], LocalState[2], 0.0001, LocalState[4]+1.999, 0.0001]])
    uu = np.array([[0., 0.0], [0., 0.3], [0., 0.5], [0., 0.7], [0., 0.8], [0., 0.9], [0., 0.9], [0., 0.9], [0., 0.8], [0., 0.7],
                   [0., 0.6], [0., 0.5], [0., 0.4], [0., 0.30], [0., 0.22], [0., 0.18], [0., 0.14], [0., 0.1], [0., 0.1], [0., 0.1]])
    return xx, uu

def plotTrajectory(map_obj, ClosedLoop, Complete_Vel_Vect):
    # Unchanged plotting logic
    x = ClosedLoop.x
    x_glob = ClosedLoop.x_glob
    u = ClosedLoop.u
    time = ClosedLoop.SimTime
    it = ClosedLoop.iterations
    elapsedTime = ClosedLoop.elapsedTime
    
    plt.figure(2)
    plt.subplot(711)
    plt.plot(time[0:it], x[0:it, 0], color='b', label='Response')
    plt.plot(time[0:it], Complete_Vel_Vect[0:it], color='r', label='Reference')
    plt.ylabel('vx')
    ax = plt.gca()
    ax.legend()
    ax.grid(True)
    plt.subplot(712)
    plt.plot(time[0:it], x[0:it, 1])
    plt.ylabel('vy')
    ax = plt.gca()
    ax.grid(True)
    plt.subplot(713)
    plt.plot(time[0:it], x[0:it, 2])
    plt.ylabel('wz')
    ax = plt.gca()
    ax.grid(True)
    plt.subplot(714)
    plt.plot(time[0:it], x[0:it, 3],'k')
    plt.ylabel('epsi')
    ax = plt.gca()
    ax.grid(True)
    plt.subplot(715)
    plt.plot(time[0:it], x[0:it, 5],'k')
    plt.ylabel('ey')
    ax = plt.gca()
    ax.grid(True)
    plt.subplot(716)
    plt.plot(time[0:it], u[0:it, 0], 'r')
    plt.ylabel('steering')
    ax = plt.gca()
    ax.grid(True)
    plt.subplot(717)
    plt.plot(time[0:it], u[0:it, 1], 'r')
    plt.ylabel('acc')
    ax = plt.gca()
    ax.grid(True)
    plt.show()

def main(args=None):
    rclpy.init(args=args)
    node = LPVMPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
