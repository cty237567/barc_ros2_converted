#!/usr/bin/env python3
"""
    File name: utilities.py (Migrated to ROS 2)
    Author: Original authors (adapted for ROS 2)
    Date: August 2, 2025
    Python Version: 3.x
"""
import numpy as np
from typing import Tuple, List

def Regression(x: np.ndarray, u: np.ndarray, lamb: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Estimates linear system dynamics using regularized least squares.

    Args:
        x (np.ndarray): State data matrix.
        u (np.ndarray): Input data matrix.
        lamb (float): Regularization coefficient.

    Returns:
        Tuple[np.ndarray, np.ndarray, np.ndarray]: Estimated A, B matrices, and the regression error.
    """
    # We want to solve W^* = argmin sum_i ||W^T z_i - y_i ||_2^2 + lamb ||W||_F,
    # with z_i = [x_i u_i] and W in R^(n+d) x n.
    # The solution is W = (X^T X + lamb*I)^-1 * X^T Y
    
    Y = x[1:, :]
    X = np.hstack((x[:-1, :], u[:-1, :]))

    # Check for consistent dimensions
    if X.shape[0] != Y.shape[0]:
        raise ValueError("Input data matrices X and Y must have the same number of rows.")

    # Calculate the regression matrix W
    try:
        Q = np.linalg.inv(X.T @ X + lamb * np.eye(X.shape[1]))
        b = X.T @ Y
        W = Q @ b
    except np.linalg.LinAlgError:
        # Handle cases where the matrix is singular
        raise ValueError("Matrix inversion failed. The problem may be ill-conditioned or data may be collinear.")

    # Extract system matrices A and B from W
    # Assuming x has 6 states and u has 2 inputs, from the original code slicing
    num_states = 6
    A = W.T[:, 0:num_states]
    B = W.T[:, num_states:num_states+2]

    # Calculate and summarize the regression error
    ErrorMatrix = X @ W - Y
    ErrorMax = np.max(ErrorMatrix, axis=0)
    ErrorMin = np.min(ErrorMatrix, axis=0)
    Error = np.vstack((ErrorMax, ErrorMin))

    return A, B, Error

def Curvature(s: float, PointAndTangent: np.ndarray) -> float:
    """Computes the curvature of the track at a given curvilinear abscissa 's'.

    Args:
        s (float): Curvilinear abscissa at which the curvature has to be evaluated.
        PointAndTangent (np.ndarray): A matrix defining the track map with points, tangents, and curvature.
                                     Format: [x, y, psi, s_start, length, curvature]

    Returns:
        float: The curvature value at the given point 's'.
    """
    TrackLength = PointAndTangent[-1, 3] + PointAndTangent[-1, 4]

    # Normalize s to be within one lap length
    if s > TrackLength and TrackLength > 0:
        s = s % TrackLength
    
    # Find the segment of the track corresponding to 's'
    # The condition finds where s is between the start of a segment and its end
    indices = np.where((s >= PointAndTangent[:, 3]) & (s < PointAndTangent[:, 3] + PointAndTangent[:, 4]))[0]

    if indices.size == 0:
        # Handle edge case where s might be exactly at the end of the track
        if np.isclose(s, TrackLength):
            return float(PointAndTangent[-1, 5])
        else:
            raise ValueError(f"Curvilinear abscissa s={s} is out of the track bounds [0, {TrackLength}]")

    # Extract the curvature from the identified segment
    # The curvature is in the 6th column (index 5)
    curvature = float(PointAndTangent[indices[0], 5])

    return curvature

def GBELLMF(x: float, a: float, b: float, c: float) -> float:
    """Computes the value of a generalized bell-shaped membership function.

    This function is commonly used in fuzzy logic systems.

    Args:
        x (float): The input value.
        a (float): Controls the width of the bell shape.
        b (float): Controls the slope of the curve.
        c (float): The center of the bell shape.

    Returns:
        float: The membership value, between 0 and 1.
    """
    if a == 0:
        return 1.0 if x == c else 0.0

    # Calculate the exponent term safely
    exponent_base = (x - c) / a
    
    # Handle the special case where the base is zero to avoid 0^0 issues
    if exponent_base == 0:
        if b == 0:
            return 0.5  # By convention or definition
        elif b < 0:
            return 0.0
        else:
            return 1.0
            
    try:
        tmp = np.power(np.abs(exponent_base), 2 * b)
    except OverflowError:
        tmp = float('inf')

    # Calculate the final membership value
    if np.isinf(tmp):
        return 0.0
    
    y = 1.0 / (1.0 + tmp)
    
    return y
