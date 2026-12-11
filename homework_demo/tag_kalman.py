"""Kalman filter for the AprilTag's position on the ground.

The standard linear Kalman filter for a point moving at (nearly) constant velocity in 2D,
measured by position only.

  state        x = [east, north, v_east, v_north]      (m, m/s)
  motion       x_k = F x_k-1 + w                       F = [[1 0 dt 0], [0 1 0 dt], [0 0 1 0], [0 0 0 1]]
  noise        w comes from a random acceleration with std Q_STD:  Q = Q_STD^2 * G G^T,  G = [dt^2/2, dt]
  measurement  z = H x + v                             H = [[1 0 0 0], [0 1 0 0]],  R = MEAS_STD^2 * I

  predict:  x = F x                 P = F P F^T + Q
  update:   K = P H^T (H P H^T + R)^-1
            x = x + K (z - H x)     P = (I - K H) P

While the tag is out of view there are no updates, so the filter only predicts: the estimate
keeps moving at the last estimated velocity (at most MAX_TAG_SPEED, for at most MAX_PREDICT_S).
"""
import numpy as np

# ---- Tuning ---------------------------------------------------------------------------------
MEAS_STD = 0.3        # m       noise of one tag position fix. Bigger = smoother but slower estimate.
                      #         Includes the error from the drone swaying (0.05 for a still camera)
Q_STD = 0.5           # m/s^2   how quickly the tag can change velocity. Bigger = follows turns
                      #         faster but the velocity estimate is noisier.
                      #         Mostly the ratio Q_STD / MEAS_STD matters, not the two values
INIT_VEL_STD = 0.5    # m/s     uncertainty of the starting velocity (the filter starts at zero)
MAX_PREDICT_S = 10.0  # s       stop moving the estimate forward after this long without a fix
MAX_TAG_SPEED = 0.5   # m/s     the tag is never faster than this (the course tag peaks near 0.4),
                      #         so predictions use at most this speed
# ---------------------------------------------------------------------------------------------

H = np.array([[1.0, 0.0, 0.0, 0.0],
              [0.0, 1.0, 0.0, 0.0]])


def F_matrix(dt):
    return np.array([[1.0, 0.0, dt, 0.0],
                     [0.0, 1.0, 0.0, dt],
                     [0.0, 0.0, 1.0, 0.0],
                     [0.0, 0.0, 0.0, 1.0]])


def Q_matrix(dt):
    G = np.array([[dt ** 2 / 2, 0.0],
                  [0.0, dt ** 2 / 2],
                  [dt, 0.0],
                  [0.0, dt]])
    return Q_STD ** 2 * G @ G.T


class TagKalmanFilter:
    def __init__(self):
        self.x = None        # state [east, north, v_east, v_north]
        self.P = None        # state covariance
        self.t = None        # time of the last fix (s)

    def started(self):
        return self.x is not None

    def predict(self, dt):
        F = F_matrix(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q_matrix(dt)

    def update(self, z):
        R = MEAS_STD ** 2 * np.eye(2)
        K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + R)
        self.x = self.x + K @ (z - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P

    def add_fix(self, t, east, north):
        """Tag seen at (east, north) at time t."""
        z = np.array([east, north])
        if self.x is None:                       # first fix: start at the fix, velocity 0
            self.x = np.array([east, north, 0.0, 0.0])
            self.P = np.diag([MEAS_STD ** 2, MEAS_STD ** 2, INIT_VEL_STD ** 2, INIT_VEL_STD ** 2])
            self.t = t
            return
        if t <= self.t:                          # old or repeated fix
            return
        self.predict(t - self.t)
        self.update(z)
        self.t = t

    def estimate(self, t):
        """Predicted tag position and velocity at time t (does not change the filter).
        Same as predict(): position + dt * velocity, with the speed capped at MAX_TAG_SPEED."""
        dt = min(max(t - self.t, 0.0), MAX_PREDICT_S)
        vel = self.x[2:]
        speed = np.linalg.norm(vel)
        if speed > MAX_TAG_SPEED:
            vel = vel * MAX_TAG_SPEED / speed
        return self.x[:2] + dt * vel, vel
