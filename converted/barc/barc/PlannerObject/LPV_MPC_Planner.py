#!/usr/bin/env python3

from scipy import linalg, sparse
import numpy as np
from cvxopt.solvers import qp
from cvxopt import spmatrix, matrix, solvers
from barc.Utilities.utilities import Curvature
import datetime
from numpy import linalg as la
from numpy import hstack, inf, ones, sin, cos, tan, arctan, pi
from scipy.sparse import vstack
from osqp import OSQP
import rclpy
from rclpy.node import Node

# solvers.options['show_progress'] = False

np.set_printoptions(formatter={'float': lambda x: "{0:0.3f}".format(x)})

class LPV_MPC_Planner:
    """
    Create the Path Following LMPC Planner with LTV model.
    This class is intended to be instantiated by a ROS 2 node.
    """
    def __init__(self, parent_node: Node, Q, R, dR, L_cf, N, dt, map, Solver):
        self.node = parent_node
        self.A    = []
        self.B    = []
        self.C    = []
        self.N    = N
        self.nx   = Q.shape[0]
        self.nu   = R.shape[0]
        self.Q    = Q
        self.QN   = Q
        self.R    = R
        self.dR   = dR
        self.L_cf = L_cf

        self.LinPoints = np.zeros((self.N+2,self.nx))
        self.dt = dt                # Sample time 100 ms
        self.map = map              # Used for getting the road curvature
        self.halfWidth = map.halfWidth
        self.first_it = 1
        self.Solver = Solver

        self.Aeq = []
        self.E = []
        self.L = []
        self.Eu =[]

        self.steeringDelay = 0
        self.OldSteering = [0.0]*int(1)
        self.OldAccelera = [0.0]*int(1)

        # Vehicle parameters fetched from the parent ROS 2 node
        self.lf = self.node.get_parameter("lf").get_parameter_value().double_value
        self.lr = self.node.get_parameter("lr").get_parameter_value().double_value
        self.m  = self.node.get_parameter("m").get_parameter_value().double_value
        self.I  = self.node.get_parameter("Iz").get_parameter_value().double_value
        self.Cf = self.node.get_parameter("Cf").get_parameter_value().double_value
        self.Cr = self.node.get_parameter("Cr").get_parameter_value().double_value
        self.mu = self.node.get_parameter("mu").get_parameter_value().double_value

        self.g      = 9.81
        self.epss   = 1e-8

        self.max_vel = self.node.get_parameter("max_vel").get_parameter_value().double_value
        self.min_vel = self.node.get_parameter("min_vel").get_parameter_value().double_value

    def solve(self, x0, Last_xPredicted, uPred, A_LPV, B_LPV, C_LPV, first_it, max_ey):
        """Computes control action based on the provided state and predictions."""

        startTimer = datetime.datetime.now()

        if (first_it < 2):
            self.A, self.B, self.C  = _EstimateABC(self, Last_xPredicted, uPred)
        else:
            self.A = A_LPV
            self.B = B_LPV
            self.C = C_LPV

        self.Aeq, self.E, self.L, self.Eu = _buildMatEqConst(self)
        uOld  = [self.OldSteering[0], self.OldAccelera[0]]
        beq   = np.dot(self.E, x0) + self.L[:,0] + np.dot(self.Eu, uOld)

        Q, QN, R, L_cf = self.Q, self.QN, self.R, self.L_cf
        Aeq, N, nx, nu, dR = self.Aeq, self.N, self.nx, self.nu, self.dR

        b = [Q] * (N)
        Mx = linalg.block_diag(*b)
        c = [R + 2 * np.diag(dR)] * (N)
        Mu = linalg.block_diag(*c)

        Mu[Mu.shape[0] - 1, Mu.shape[1] - 1] -= dR[1]
        Mu[Mu.shape[0] - 2, Mu.shape[1] - 2] -= dR[0]

        OffDiaf = -np.tile(dR, N-1)
        np.fill_diagonal(Mu[2:], OffDiaf)
        np.fill_diagonal(Mu[:, 2:], OffDiaf)

        M0 = linalg.block_diag(Mx, Q, Mu)
        q = np.hstack([np.kron(np.ones(N), L_cf), L_cf, np.zeros(N*nu)])
        q[nx*(N+1):nx*(N+1)+2] = -2 * np.dot(uOld, np.diag(dR))
        P = sparse.csr_matrix(2 * M0)

        umin = np.array([-0.249, -0.7])
        umax = np.array([0.249, 2.0])
        xmin = np.array([self.min_vel, -1, -2, -max_ey, -0.8])
        xmax = np.array([self.max_vel, 1, 2, max_ey, 0.8])

        Aineq = sparse.eye((N+1)*nx + N*nu)
        lineq = np.hstack([np.kron(np.ones(N+1), xmin), np.kron(np.ones(N), umin)])
        uineq = np.hstack([np.kron(np.ones(N+1), xmax), np.kron(np.ones(N), umax)])

        A_qp = sparse.vstack([Aeq, Aineq]).tocsc()
        l_qp = np.hstack([beq, lineq])
        u_qp = np.hstack([beq, uineq])

        osqp = OSQP()
        osqp.setup(P, q, A_qp, l_qp, u_qp, warm_start=True, verbose=False, polish=True)
        res = osqp.solve()

        feasible = res.info.status_val in [osqp.constant('OSQP_SOLVED'), osqp.constant('OSQP_SOLVED_INACCURATE'), osqp.constant('OSQP_MAX_ITER_REACHED')]

        if not feasible:
            self.node.get_logger().warn(f"OSQP solver failed with status: {res.info.status}")

        Solution = res.x
        endTimer = datetime.datetime.now()
        self.solverTime = endTimer - startTimer

        self.xPred = np.reshape(Solution[:nx * (N + 1)], (N + 1, nx)).T
        self.uPred = np.reshape(Solution[nx * (N + 1):], (N, nu)).T

        self.LinPoints = np.concatenate((self.xPred[:, 1:], np.array([self.xPred[:, -1]]).T), axis=1).T

    def LPVPrediction(self, x, SS, u):
        lf, lr, m, I, Cf, Cr, mu, g, epss = self.lf, self.lr, self.m, self.I, self.Cf, self.Cr, self.mu, self.g, self.epss
        STATES_vec = np.zeros((self.N, self.nx))
        Atv, Btv, Ctv = [], [], []

        states = np.reshape(x, (self.nx, 1))
        for i in range(self.N):
            vx, vy, ey, epsi = float(states[0]), float(states[1]), float(states[3]), float(states[4])
            cur = Curvature(SS[i], self.map.PointAndTangent)
            delta = float(u[i, 0])

            A5 = (sin(delta)*Cf) / (m*vx + epss)
            A6 = (sin(delta)*Cf*lf) / (m*vx + epss) + vy
            A7 = -(Cr + Cf*cos(delta)) / (m*vx + epss)
            A8 = -(lf*Cf*cos(delta) - lr*Cr) / (m*vx + epss) - vx
            A9 = -(lf*Cf*cos(delta) - lr*Cr) / (I*vx + epss)
            A10 = -(lf**2 * Cf*cos(delta) + lr**2 * Cr) / (I*vx + epss)
            A1 = 1 / (1 - ey*cur + epss)
            A2 = sin(epsi)
            A4 = vx
            B11 = -(sin(delta)*Cf)/m
            B21 = (cos(delta)*Cf)/m
            B31 = (lf*Cf*cos(delta))/I

            Ai = np.array([[-mu, A5, A6, 0., 0.],
                           [0., A7, A8, 0., 0.],
                           [0., A9, A10, 0., 0.],
                           [0., 1., 0., 0., A4],
                           [-A1*cur, A1*A2*cur, 1., 0., 0.]])
            Bi = np.array([[B11, 1], [B21, 0], [B31, 0], [0, 0], [0, 0]])
            Ci = np.zeros((5, 1))

            Ai_d = np.eye(len(Ai)) + self.dt * Ai
            Bi_d = self.dt * Bi
            Ci_d = self.dt * Ci

            states = Ai_d @ states + Bi_d @ u[i, :].reshape(self.nu, 1) + Ci_d
            STATES_vec[i, :] = states.flatten()
            Atv.append(Ai_d)
            Btv.append(Bi_d)
            Ctv.append(Ci_d)
        return STATES_vec, Atv, Btv, Ctv

def _buildMatEqConst(Planner):
    A, B, C = Planner.A, Planner.B, Planner.C
    N, n, d = Planner.N, Planner.nx, Planner.nu
    steeringDelay = Planner.steeringDelay

    Gx = np.eye(n * (N + 1))
    Gu = np.zeros((n * (N + 1), d * N))
    E = np.zeros((n * (N + 1) + steeringDelay, n))
    E[:n, :n] = np.eye(n)
    Eu = np.zeros((n * (N + 1) + steeringDelay, d))
    L = np.zeros((n * (N + 1) + steeringDelay, 1))

    for i in range(N):
        ind1 = slice(n * (i + 1), n * (i + 2))
        ind2x = slice(n * i, n * (i + 1))
        ind2u = slice(d * i, d * (i + 1))
        Gx[ind1, ind2x] = -A[i]
        Gu[ind1, ind2u] = -B[i]
        L[ind1, :] = C[i]

    G = np.hstack((Gx, Gu))
    return G, E, L, Eu

def _EstimateABC(Planner, Last_xPredicted, uPredicted):
    N, dt, lf, lr, m, I, Cf, Cr, mu, g, epss = Planner.N, Planner.dt, Planner.lf, Planner.lr, Planner.m, Planner.I, Planner.Cf, Planner.Cr, Planner.mu, Planner.g, Planner.epss
    Atv, Btv, Ctv = [], [], []

    for i in range(N):
        vx, vy = Last_xPredicted[i, 0], Last_xPredicted[i, 1]
        ey, epsi, s = Last_xPredicted[i, 3], Last_xPredicted[i, 4], Last_xPredicted[i, 5]
        cur = Curvature(s, Planner.map.PointAndTangent)
        delta = uPredicted[i]

        A5 = (sin(delta)*Cf) / (m*vx + epss)
        A6 = (sin(delta)*Cf*lf) / (m*vx + epss) + vy
        A7 = -(Cr + Cf*cos(delta)) / (m*vx + epss)
        A8 = -(lf*Cf*cos(delta) - lr*Cr) / (m*vx + epss) - vx
        A9 = -(lf*Cf*cos(delta) - lr*Cr) / (I*vx + epss)
        A10 = -(lf**2 * Cf*cos(delta) + lr**2 * Cr) / (I*vx + epss)
        A1 = 1 / (1 - ey*cur + epss)
        A2 = sin(epsi)
        A4 = vx
        B11 = -(sin(delta)*Cf)/m
        B21 = (cos(delta)*Cf)/m
        B31 = (lf*Cf*cos(delta))/I

        Ai = np.array([[-mu, A5, A6, 0., 0.],
                       [0., A7, A8, 0., 0.],
                       [0., A9, A10, 0., 0.],
                       [0., 1., 0., 0., A4],
                       [-A1*cur, A1*A2*cur, 1., 0., 0.]])
        Bi = np.array([[B11, 1], [B21, 0], [B31, 0], [0, 0], [0, 0]])
        Ci = np.zeros((5, 1))

        Ai_d = np.eye(len(Ai)) + dt * Ai
        Bi_d = dt * Bi
        Ci_d = dt * Ci

        Atv.append(Ai_d)
        Btv.append(Bi_d)
        Ctv.append(Ci_d)
    return Atv, Btv, Ctv
