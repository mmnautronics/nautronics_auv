import numpy as np


def wrap_angle(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class StaticGateKF:

    def __init__(self, q_pos=1e-4, q_yaw=1e-4, gate_chi2=13.28, max_rejects=10):
        self.Q_rate = np.diag([q_pos, q_pos, q_pos, q_yaw])
        self.gate_chi2 = gate_chi2
        self.max_rejects = max_rejects
        self.reset()

    def reset(self):
        self.x = None
        self.P = None
        self.stamp = None
        self.rejects = 0
        self.updates = 0
        self.last_d2 = None
        self.candidate = None

    @property
    def initialized(self):
        return self.x is not None

    def predict(self, stamp):
        if self.x is None:
            return
        if self.stamp is not None and stamp > self.stamp:
            self.P = self.P + self.Q_rate * (stamp - self.stamp)
            self.stamp = stamp

    def _track_candidate(self, z, R):
        if self.candidate is not None:
            x, P, count = self.candidate
            y = np.asarray(z, dtype=np.float64) - x
            y[3] = wrap_angle(y[3])
            S = P + R
            if float(y @ np.linalg.solve(S, y)) <= self.gate_chi2:
                K = P @ np.linalg.inv(S)
                x = x + K @ y
                x[3] = wrap_angle(x[3])
                IK = np.eye(4) - K
                self.candidate = (x, IK @ P @ IK.T + K @ R @ K.T, count + 1)
                return
        x = np.array(z, dtype=np.float64)
        x[3] = wrap_angle(x[3])
        self.candidate = (x, np.array(R, dtype=np.float64), 1)

    def _init(self, z, R, stamp):
        self.x = np.array(z, dtype=np.float64)
        self.x[3] = wrap_angle(self.x[3])
        self.P = np.array(R, dtype=np.float64)
        self.stamp = stamp
        self.rejects = 0
        self.updates = 1
        self.last_d2 = 0.0
        self.candidate = None

    def update(self, z, R, stamp):
        if self.x is None:
            self._init(z, R, stamp)
            return True
        self.predict(stamp)
        y = np.asarray(z, dtype=np.float64) - self.x
        y[3] = wrap_angle(y[3])
        S = self.P + R
        self.last_d2 = float(y @ np.linalg.solve(S, y))
        if self.last_d2 > self.gate_chi2:
            self.rejects += 1
            self._track_candidate(z, R)
            if self.candidate[2] >= self.max_rejects:
                x, P, _ = self.candidate
                self._init(x, P, stamp)
                return True
            return False
        K = self.P @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[3] = wrap_angle(self.x[3])
        IK = np.eye(4) - K
        self.P = IK @ self.P @ IK.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.rejects = 0
        self.candidate = None
        self.updates += 1
        return True
