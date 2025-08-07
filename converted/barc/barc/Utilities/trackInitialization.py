#!/usr/bin/env python3

import numpy as np
import numpy.linalg as la

class Map():
    """map object
    Attributes:
        getGlobalPosition: convert position from (s, ey) to (X,Y)
    """
    # The parent_node must be a rclpy.node.Node (e.g. your main ROS 2 node)
    def __init__(self, parent_node, flagTrackShape=0):
        """Initialization (use the ROS 2 node to get parameters)"""
        # Replace rospy.get_param calls with ROS 2 parameter API
        HW = parent_node.get_parameter("halfWidth").get_parameter_value().double_value + 0.1

        if flagTrackShape == 0:
            selectedTrack = parent_node.get_parameter("trackShape").get_parameter_value().string_value
        else:
            selectedTrack = "oval"

        if selectedTrack == "3110":
            self.halfWidth = 0.6
            self.slack     = 0.15
            spec = np.array([[60 * 0.03, 0],
                             [80 * 0.03, +80 * 0.03 * 2 / np.pi],
                             [20 * 0.03, 0],
                             [80 * 0.03, +80 * 0.03 * 2 / np.pi],
                             [40 * 0.03, -40 * 0.03 * 10 / np.pi],
                             [60 * 0.03, +60 * 0.03 * 5 / np.pi],
                             [40 * 0.03, -40 * 0.03 * 10 / np.pi],
                             [80 * 0.03, +80 * 0.03 * 2 / np.pi],
                             [20 * 0.03, 0],                             
                             [80 * 0.03, +80 * 0.03 * 2 / np.pi],
                             [80 * 0.03, 0]])
        elif selectedTrack == "oval":
            self.halfWidth  = HW
            self.slack      = 0.15
            spec = np.array([[1.0, 0],
                             [4.5, 4.5 / np.pi],
                             [2.0, 0],
                             [4.5, 4.5 / np.pi],
                             [1.0, 0]])
        elif selectedTrack == "L_shape":
            self.halfWidth  = HW
            self.slack      = 0.45
            lengthCurve     = 4.5
            spec = np.array([[1.0, 0],
                             [lengthCurve, lengthCurve / np.pi],
                             [lengthCurve/2,-lengthCurve / np.pi ],
                             [lengthCurve, lengthCurve / np.pi],
                             [lengthCurve / np.pi *2, 0],
                             [lengthCurve/2, lengthCurve / np.pi]])    
        elif selectedTrack == "Euge_Track":
            self.halfWidth  = 0.4
            self.slack      = 0.15
            spec = np.array([[30 * 0.03, +30 * 0.03 * 2 / np.pi],
                             [20 * 0.03, -0],
                             [30 * 0.03, -30 * 0.03 * 2 / np.pi],
                             [30 * 0.03, +30 * 0.03 * 2 / np.pi],
                             [30 * 0.03, +30 * 0.03 * 2 / np.pi],
                             [130 * 0.03, 0 ],
                             [30 * 0.03, +30 * 0.03 * 2 / np.pi],
                             [10 * 0.03, -0],
                             [30 * 0.03, +30 * 0.03 * 2 / np.pi],
                             [55 * 0.03, -0],
                             [30 * 0.03, -30 * 0.03 * 2 / np.pi],
                             [10 * 0.03, -0],
                             [30 * 0.03, +30 * 0.03 * 2 / np.pi]])
        else:
            raise ValueError(f"Track '{selectedTrack}' is not defined.")

        PointAndTangent = np.zeros((spec.shape[0] + 1, 6))
        for i in range(0, spec.shape[0]):
            if spec[i, 1] == 0.0:
                l = spec[i, 0]
                if i == 0:
                    ang = 0
                    x = 0 + l * np.cos(ang)
                    y = 0 + l * np.sin(ang)
                else:
                    ang = PointAndTangent[i - 1, 2]
                    x = PointAndTangent[i-1, 0] + l * np.cos(ang)
                    y = PointAndTangent[i-1, 1] + l * np.sin(ang)
                psi = ang
                if i == 0:
                    NewLine = np.array([x, y, psi, PointAndTangent[i, 3], l, 0])
                else:
                    NewLine = np.array([x, y, psi, PointAndTangent[i-1, 3] + PointAndTangent[i-1, 4], l, 0])
                PointAndTangent[i, :] = NewLine
            else:
                l = spec[i, 0]
                r = spec[i, 1]
                direction = 1 if r >= 0 else -1
                if i == 0:
                    ang = 0
                    CenterX = 0 + np.abs(r) * np.cos(ang + direction * np.pi / 2)
                    CenterY = 0 + np.abs(r) * np.sin(ang + direction * np.pi / 2)
                else:
                    ang = PointAndTangent[i - 1, 2]
                    CenterX = PointAndTangent[i-1, 0] + np.abs(r) * np.cos(ang + direction * np.pi / 2)
                    CenterY = PointAndTangent[i-1, 1] + np.abs(r) * np.sin(ang + direction * np.pi / 2)
                spanAng = l / np.abs(r)
                psi = wrap(ang + spanAng * np.sign(r))
                angleNormal = wrap((direction * np.pi / 2 + ang))
                angle = -(np.pi - np.abs(angleNormal)) * (sign(angleNormal))
                x = CenterX + np.abs(r) * np.cos(angle + direction * spanAng)
                y = CenterY + np.abs(r) * np.sin(angle + direction * spanAng)
                if i == 0:
                    NewLine = np.array([x, y, psi, PointAndTangent[i, 3], l, 1 / r])
                else:
                    NewLine = np.array([x, y, psi, PointAndTangent[i-1, 3] + PointAndTangent[i-1, 4], l, 1 / r])
                PointAndTangent[i, :] = NewLine

        xs = PointAndTangent[-2, 0]
        ys = PointAndTangent[-2, 1]
        xf = 0
        yf = 0
        psif = 0
        l = np.sqrt((xf - xs) ** 2 + (yf - ys) ** 2)
        NewLine = np.array([xf, yf, psif, PointAndTangent[-2, 3] + PointAndTangent[-2, 4], l, 0])
        PointAndTangent[-1, :] = NewLine

        self.PointAndTangent = PointAndTangent
        self.TrackLength = PointAndTangent[-1, 3] + PointAndTangent[-1, 4]

    def getGlobalPosition(self, s, ey):
        while (s > self.TrackLength):
            s = s - self.TrackLength

        PointAndTangent = self.PointAndTangent
        index = np.all([[s >= PointAndTangent[:, 3]], [s < PointAndTangent[:, 3] + PointAndTangent[:, 4]]], axis=0)
        i = np.where(np.squeeze(index))[0]

        if PointAndTangent[i, 5] == 0.0:
            xf = PointAndTangent[i, 0]
            yf = PointAndTangent[i, 1]
            xs = PointAndTangent[i - 1, 0]
            ys = PointAndTangent[i - 1, 1]
            psi = PointAndTangent[i, 2]
            deltaL = PointAndTangent[i, 4]
            reltaL = s - PointAndTangent[i, 3]
            x = (1 - reltaL / deltaL) * xs + reltaL / deltaL * xf + ey * np.cos(psi + np.pi / 2)
            y = (1 - reltaL / deltaL) * ys + reltaL / deltaL * yf + ey * np.sin(psi + np.pi / 2)
            theta = psi
        else:
            r = 1 / PointAndTangent[i, 5]
            ang = PointAndTangent[i - 1, 2]
            direction = 1 if r >= 0 else -1
            CenterX = PointAndTangent[i-1, 0] + np.abs(r) * np.cos(ang + direction * np.pi / 2)
            CenterY = PointAndTangent[i-1, 1] + np.abs(r) * np.sin(ang + direction * np.pi / 2)
            spanAng = (s - PointAndTangent[i, 3]) / (np.pi * np.abs(r)) * np.pi
            angleNormal = wrap((direction * np.pi / 2 + ang))
            angle = -(np.pi - np.abs(angleNormal)) * (sign(angleNormal))
            x = CenterX + (np.abs(r) - direction * ey) * np.cos(angle + direction * spanAng)
            y = CenterY + (np.abs(r) - direction * ey) * np.sin(angle + direction * spanAng)
            theta = ang + direction * spanAng
        return x, y, theta

    def getGlobalPosition_Racing(self, ex, ey, xd, yd, psid):
        x = xd
        y = (ey - xd*np.sin(psid) + yd*np.cos(psid) + x*np.sin(psid)) / np.cos(psid)
        return x, y

    def getLocalPosition(self, x, y, psi):
        PointAndTangent = self.PointAndTangent
        CompletedFlag = 0
        for i in range(0, PointAndTangent.shape[0]):
            if CompletedFlag == 1:
                break
            if PointAndTangent[i, 5] == 0.0:
                xf = PointAndTangent[i, 0]
                yf = PointAndTangent[i, 1]
                xs = PointAndTangent[i - 1, 0]
                ys = PointAndTangent[i - 1, 1]
                psi_unwrap = np.unwrap([PointAndTangent[i - 1, 2], psi])[1]
                epsi = psi_unwrap - PointAndTangent[i - 1, 2]
                if (la.norm(np.array([xs, ys]) - np.array([x, y]))) == 0:
                    s  = PointAndTangent[i, 3]
                    ey = 0
                    CompletedFlag = 1
                elif (la.norm(np.array([xf, yf]) - np.array([x, y]))) == 0:
                    s = PointAndTangent[i, 3] + PointAndTangent[i, 4]
                    ey = 0
                    CompletedFlag = 1
                else:
                    if np.abs(computeAngle([x, y], [xs, ys], [xf, yf])) <= np.pi / 2 and np.abs(computeAngle([x, y],[xf, yf], [xs, ys])) <= np.pi / 2:
                        v1 = np.array([x, y]) - np.array([xs, ys])
                        angle = computeAngle([xf, yf], [xs, ys], [x, y])
                        s_local = la.norm(v1) * np.cos(angle)
                        s = s_local + PointAndTangent[i, 3]
                        ey = la.norm(v1) * np.sin(angle)
                        if np.abs(ey) <= self.halfWidth + self.slack:
                            CompletedFlag = 1
            else:
                xf = PointAndTangent[i, 0]
                yf = PointAndTangent[i, 1]
                xs = PointAndTangent[i - 1, 0]
                ys = PointAndTangent[i - 1, 1]
                r = 1 / PointAndTangent[i, 5]
                direction = 1 if r >= 0 else -1
                ang = PointAndTangent[i - 1, 2]
                CenterX = xs + np.abs(r) * np.cos(ang + direction * np.pi / 2)
                CenterY = ys + np.abs(r) * np.sin(ang + direction * np.pi / 2)
                if (la.norm(np.array([xs, ys]) - np.array([x, y]))) == 0:
                    ey = 0
                    psi_unwrap = np.unwrap([ang, psi])[1]
                    epsi = psi_unwrap - ang
                    s = PointAndTangent[i, 3]
                    CompletedFlag = 1
                elif (la.norm(np.array([xf, yf]) - np.array([x, y]))) == 0:
                    s = PointAndTangent[i, 3] + PointAndTangent[i, 4]
                    ey = 0
                    psi_unwrap = np.unwrap([PointAndTangent[i, 2], psi])[1]
                    epsi = psi_unwrap - PointAndTangent[i, 2]
                    CompletedFlag = 1
                else:
                    arc1 = PointAndTangent[i, 4] * PointAndTangent[i, 5]
                    arc2 = computeAngle([xs, ys], [CenterX, CenterY], [x, y])
                    if np.sign(arc1) == np.sign(arc2) and np.abs(arc1) >= np.abs(arc2):
                        v = np.array([x, y]) - np.array([CenterX, CenterY])
                        s_local = np.abs(arc2) * np.abs(r)
                        s = s_local + PointAndTangent[i, 3]
                        ey = -np.sign(direction) * (la.norm(v) - np.abs(r))
                        psi_unwrap = np.unwrap([ang + arc2, psi])[1]
                        epsi = psi_unwrap - (ang + arc2)
                        if np.abs(ey) <= self.halfWidth + self.slack:
                            CompletedFlag = 1
        if CompletedFlag == 0:
            s = 10000
            ey = 10000
            epsi = 10000
        return s, ey, epsi, CompletedFlag

def computeAngle(point1, origin, point2):
    v1 = np.array(point1) - np.array(origin)
    v2 = np.array(point2) - np.array(origin)
    dot = v1[0] * v2[0] + v1[1] * v2[1]
    det = v1[0] * v2[1] - v1[1] * v2[0]
    angle = np.arctan2(det, dot)
    return angle

def wrap(angle):
    if angle < -np.pi:
        w_angle = 2 * np.pi + angle
    elif angle > np.pi:
        w_angle = angle - 2 * np.pi
    else:
        w_angle = angle
    return w_angle

def sign(a):
    return 1 if a >= 0 else -1

def unityTestChangeOfCoordinates(map_obj, ClosedLoopData):
    TestResult = 1
    for i in range(0, ClosedLoopData.x.shape[0]):
        xdat = ClosedLoopData.x
        xglobdat = ClosedLoopData.x_glob
        s, ey, _, _ = map_obj.getLocalPosition(xglobdat[i, 4], xglobdat[i, 5], xglobdat[i, 3])
        v1 = np.array([s, ey])
        v2 = np.array(xdat[i, 4:6])
        v3 = np.array(map_obj.getGlobalPosition(v1[0], v1[1]))
        v4 = np.array([xglobdat[i, 4], xglobdat[i, 5]])
        if np.dot(v3 - v4, v3 - v4) > 0.00000001:
            TestResult = 0
            print("ERROR", v1, v2, v3, v4)
            # This pdb line can be enabled during debugging
            # import pdb; pdb.set_trace()
    if TestResult == 1:
        print("Change of coordinates test passed!")
