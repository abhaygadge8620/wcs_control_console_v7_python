import cv2
import numpy as np


def create_center_kalman_filter(initial_center):
    kalman = cv2.KalmanFilter(4, 2)
    kalman.measurementMatrix = np.array(
        [[1, 0, 0, 0], [0, 1, 0, 0]],
        dtype=np.float32,
    )
    kalman.transitionMatrix = np.array(
        [[1, 0, 1, 0], [0, 1, 0, 1], [0, 0, 1, 0], [0, 0, 0, 1]],
        dtype=np.float32,
    )
    kalman.processNoiseCov = np.eye(4, dtype=np.float32) * 0.03
    kalman.measurementNoiseCov = np.eye(2, dtype=np.float32) * 0.5
    kalman.errorCovPost = np.eye(4, dtype=np.float32)
    kalman.statePost = np.array(
        [[np.float32(initial_center[0])], [np.float32(initial_center[1])], [0], [0]],
        dtype=np.float32,
    )
    return kalman


def smooth_center(kalman, measured_center):
    kalman.predict()
    measurement = np.array(
        [[np.float32(measured_center[0])], [np.float32(measured_center[1])]],
        dtype=np.float32,
    )
    estimate = kalman.correct(measurement)
    return float(estimate[0][0]), float(estimate[1][0])
