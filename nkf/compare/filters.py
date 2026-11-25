"""The four filters of the comparison, all behind the same interface (docs/common_interface.md).

  KF-CV   linear KF, state [p, v], constant-velocity model, position measurements only
  KF-IMU  linear KF, state [p, v, b_a]; the accelerometer is a known input and the orientation is
          GIVEN (taken from the truth), which keeps the model linear
  EKF     full-state EKF, state [p, v, q, b_g, b_a] (16), quaternion inside the state
  ESKF    error-state EKF, 15 error states, attitude error on the right

Notation follows docs/notation.md: P covariance, F transition, Q process noise, H measurement
matrix, R_meas measurement covariance, innov innovation, S innovation covariance, K gain.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from nkf.compare import kinematics as kin
from nkf.filters import conventions as c

NAN3 = np.full(3, np.nan)
NAN33 = np.full((3, 3), np.nan)


@dataclass
class NoiseSpec:
    gyro_density: float
    accel_density: float
    gyro_bias_rw: float
    accel_bias_rw: float
    sigma_cv: float = 1.0  # KF-CV only (tuning value)


@dataclass
class Init:
    p: np.ndarray
    v: np.ndarray
    q: np.ndarray  # [w, x, y, z]
    b_g: np.ndarray
    b_a: np.ndarray
    std_p: float
    std_v: float
    std_att: float
    std_bg: float
    std_ba: float


@dataclass
class UpdateInfo:
    innov: np.ndarray
    S: np.ndarray
    nis: float


def _joseph(P, H, R_meas, innov):
    S = H @ P @ H.T + R_meas
    K = np.linalg.solve(S, H @ P).T  # P H^T S^-1 (P and S symmetric)
    ikh = np.eye(P.shape[0]) - K @ H
    P_new = ikh @ P @ ikh.T + K @ R_meas @ K.T
    return K @ innov, 0.5 * (P_new + P_new.T), S


def _info(innov, S):
    return UpdateInfo(innov, S, float(innov @ np.linalg.solve(S, innov)))


E_X = np.array([[1.0, 0.0, 0.0]])
LAT_VERT = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])


class KFCV:
    """Linear KF with a constant-velocity model; ignores the IMU."""

    name, uses_imu = "KF-CV", False

    def __init__(self, init: Init, noise: NoiseSpec, **_):
        self.x = np.r_[init.p, init.v].astype(float)
        self.P = np.diag(np.r_[np.full(3, init.std_p**2), np.full(3, init.std_v**2)])
        self.q = noise.sigma_cv**2

    def predict(self, gyro, accel, dt):
        F = np.eye(6)
        F[0:3, 3:6] = dt * np.eye(3)
        I3 = np.eye(3)
        Q = self.q * np.block([[dt**3 / 3 * I3, dt**2 / 2 * I3], [dt**2 / 2 * I3, dt * I3]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update_position(self, z, R_meas):
        H = np.zeros((3, 6))
        H[:, 0:3] = np.eye(3)
        innov = z - self.x[0:3]
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self.x = self.x + dx
        return _info(innov, S)

    def update_body_velocity(self, rows, z, R_meas):
        return None  # no orientation in the state: body-frame aiding is not possible

    def update_yaw_rate(self, z, var, gyro_z):
        return None

    def state(self):
        return self.x[0:3], self.x[3:6], np.full(4, np.nan), NAN3, NAN3

    def cov_blocks(self):
        return self.P[0:3, 0:3], self.P[3:6, 3:6], NAN33, NAN33, NAN33


class KFIMU:
    """Linear KF with the accelerometer as input; the orientation comes from outside (truth)."""

    name, uses_imu = "KF-IMU", True

    def __init__(self, init: Init, noise: NoiseSpec, attitude=None, **_):
        if attitude is None:
            raise ValueError("KF-IMU needs the given orientation (attitude=[N,3,3] or [N,4])")
        att = np.asarray(attitude, dtype=float)
        self.R_given = kin.quat_to_rot_b(att) if att.shape[-1] == 4 else att
        self.k = 0
        self.x = np.r_[init.p, init.v, init.b_a].astype(float)
        self.P = np.diag(np.r_[np.full(3, init.std_p**2), np.full(3, init.std_v**2),
                               np.full(3, init.std_ba**2)])  # fmt: skip
        self.n = noise

    def predict(self, gyro, accel, dt):
        R = self.R_given[self.k]
        p, v, ba = self.x[0:3], self.x[3:6], self.x[6:9]
        a = R @ (accel - ba) + kin.G_W  # acceleration in w, linear in b_a for a given R
        self.x = np.r_[p + v * dt + 0.5 * a * dt * dt, v + a * dt, ba]
        F = np.eye(9)
        F[0:3, 3:6] = dt * np.eye(3)
        F[0:3, 6:9] = -0.5 * dt * dt * R
        F[3:6, 6:9] = -dt * R
        Q = np.zeros((9, 9))
        Q[3:6, 3:6] = self.n.accel_density**2 * dt * np.eye(3)
        Q[6:9, 6:9] = self.n.accel_bias_rw**2 * dt * np.eye(3)
        self.P = F @ self.P @ F.T + Q
        self.k += 1

    def update_position(self, z, R_meas):
        H = np.zeros((3, 9))
        H[:, 0:3] = np.eye(3)
        innov = z - self.x[0:3]
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self.x = self.x + dx
        return _info(innov, S)

    def update_body_velocity(self, rows, z, R_meas):
        """rows of R^T v (body velocity), linear in v because R is given."""
        R = self.R_given[min(self.k, len(self.R_given) - 1)]
        H = np.zeros((len(rows), 9))
        H[:, 3:6] = rows @ R.T
        innov = z - rows @ (R.T @ self.x[3:6])
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self.x = self.x + dx
        return _info(innov, S)

    def update_yaw_rate(self, z, var, gyro_z):
        return None  # KF-IMU does not use the gyroscope

    def state(self):
        return self.x[0:3], self.x[3:6], np.full(4, np.nan), NAN3, self.x[6:9]

    def cov_blocks(self):
        return self.P[0:3, 0:3], self.P[3:6, 3:6], NAN33, NAN33, self.P[6:9, 6:9]


def _p0_15(init: Init):
    return np.diag(np.r_[np.full(3, init.std_p), np.full(3, init.std_v), np.full(3, init.std_att),
                         np.full(3, init.std_bg), np.full(3, init.std_ba)] ** 2)  # fmt: skip


class ESKF:
    """Error-state EKF (same equations as the repository ESKF)."""

    name, uses_imu = "ESKF", True

    def __init__(self, init: Init, noise: NoiseSpec, **_):
        self.p, self.v = init.p.astype(float).copy(), init.v.astype(float).copy()
        self.R = c.quat_to_rot(init.q)
        self.b_g, self.b_a = init.b_g.astype(float).copy(), init.b_a.astype(float).copy()
        self.P = _p0_15(init)
        dens = [
            max(float(d), 1e-12)
            for d in (
                noise.gyro_density,
                noise.accel_density,
                noise.gyro_bias_rw,
                noise.accel_bias_rw,
            )
        ]
        self.Q_c = c.continuous_noise_cov(*dens)

    def predict(self, gyro, accel, dt):
        A, G = c.error_jacobians(self.R, accel - self.b_a, gyro - self.b_g)
        F, Q = c.discretise(A, G, self.Q_c, dt)
        self.p, self.v, self.R, _, _ = kin.prop_R(self.p, self.v, self.R, self.b_g, self.b_a,
                                                  gyro, accel, dt)  # fmt: skip
        self.P = c.propagate_cov(self.P, F, Q)

    def update_position(self, z, R_meas):
        H = np.zeros((3, 15))
        H[:, 0:3] = np.eye(3)
        innov = z - self.p
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self._inject(dx)
        return _info(innov, S)

    def _inject(self, dx):
        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        self.R = self.R @ kin.exp_b(dx[6:9])
        self.b_g = self.b_g + dx[9:12]
        self.b_a = self.b_a + dx[12:15]
        self.P = c.reset_cov(self.P, dx[6:9])

    def update_body_velocity(self, rows, z, R_meas):
        """rows of the body velocity R^T v (NHC: lateral, vertical = 0; odometer: forward)."""
        vb = self.R.T @ self.v
        H = np.zeros((len(rows), 15))
        H[:, 3:6] = rows @ self.R.T
        H[:, 6:9] = rows @ kin.skew_b(vb)
        innov = z - rows @ vb
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self._inject(dx)
        return _info(innov, S)

    def update_yaw_rate(self, z, var, gyro_z):
        """Yaw rate from the steering model: omega_z = gyro_z - b_gz (+ noise)."""
        H = np.zeros((1, 15))
        H[0, 11] = -1.0
        innov = np.array([z - (gyro_z - self.b_g[2])])
        dx, self.P, S = _joseph(self.P, H, np.array([[var]]), innov)
        self._inject(dx)
        return _info(innov, S)

    def state(self):
        q = c.quat_from_rotvec(c.so3_log(self.R))
        return self.p, self.v, q, self.b_g, self.b_a

    def cov_blocks(self):
        P = self.P
        return P[0:3, 0:3], P[3:6, 3:6], P[6:9, 6:9], P[9:12, 9:12], P[12:15, 12:15]


class EKF:
    """Full-state EKF; Jacobians by central finite differences of the discrete model."""

    name, uses_imu = "EKF", True

    def __init__(self, init: Init, noise: NoiseSpec, **_):
        q = init.q / np.linalg.norm(init.q)
        self.x = np.r_[init.p, init.v, q, init.b_g, init.b_a].astype(float)
        J = self._J_att_to_q(q)
        T = np.zeros((16, 15))
        T[0:6, 0:6] = np.eye(6)
        T[6:10, 6:9] = J
        T[10:16, 9:15] = np.eye(6)
        self.P = T @ _p0_15(init) @ T.T + 1e-14 * np.eye(16)
        self.n = noise
        self.h = 1e-6

    @staticmethod
    def _J_att_to_q(q):
        """d q / d dtheta for q = q_hat (x) Exp(dtheta) at dtheta = 0 (4 x 3)."""
        J = np.zeros((4, 3))
        for i in range(3):
            e = np.zeros(4)
            e[1 + i] = 0.5
            J[:, i] = kin.quat_mul_b(q, e)
        return J

    @staticmethod
    def _J_q_to_att(q):
        """d dtheta / d q (3 x 4): pseudo-inverse of the map above on the unit sphere."""
        return np.linalg.pinv(EKF._J_att_to_q(q))

    def predict(self, gyro, accel, dt):
        n, h = 16, self.h
        X = np.vstack([self.x + h * np.eye(n), self.x - h * np.eye(n), self.x])
        U = np.vstack([h * np.eye(6), -h * np.eye(6)])
        Xall = np.vstack([X, np.repeat(self.x[None], 12, 0)])
        g = np.vstack([np.repeat(gyro[None], 2 * n + 1, 0), gyro + U[:, 0:3]])
        a = np.vstack([np.repeat(accel[None], 2 * n + 1, 0), accel + U[:, 3:6]])
        Y = kin.f_full(Xall, g, a, dt)
        F = (Y[0:n] - Y[n : 2 * n]).T / (2 * h)
        G = (Y[2 * n + 1 : 2 * n + 7] - Y[2 * n + 7 : 2 * n + 13]).T / (2 * h)
        nz = self.n
        Qu = np.diag(
            np.r_[np.full(3, nz.gyro_density**2 / dt), np.full(3, nz.accel_density**2 / dt)]
        )
        Q = G @ Qu @ G.T
        Q[10:13, 10:13] += np.eye(3) * nz.gyro_bias_rw**2 * dt
        Q[13:16, 13:16] += np.eye(3) * nz.accel_bias_rw**2 * dt
        self.x = Y[2 * n]
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    def update_position(self, z, R_meas):
        H = np.zeros((3, 16))
        H[:, 0:3] = np.eye(3)
        innov = z - self.x[0:3]
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self.x = self.x + dx
        self.x[6:10] /= np.linalg.norm(self.x[6:10])
        return _info(innov, S)

    def _update(self, H, R_meas, innov):
        dx, self.P, S = _joseph(self.P, H, R_meas, innov)
        self.x = self.x + dx
        self.x[6:10] /= np.linalg.norm(self.x[6:10])
        return _info(innov, S)

    def update_body_velocity(self, rows, z, R_meas):
        h = self.h

        def hb(X):
            R = kin.quat_to_rot_b(X[..., 6:10])
            return (rows @ (np.swapaxes(R, -1, -2) @ X[..., 3:6, None]))[..., 0]

        X = np.vstack([self.x + h * np.eye(16), self.x - h * np.eye(16), self.x])
        Z = hb(X)
        H = (Z[:16] - Z[16:32]).T / (2 * h)
        return self._update(H, R_meas, z - Z[32])

    def update_yaw_rate(self, z, var, gyro_z):
        H = np.zeros((1, 16))
        H[0, 12] = -1.0
        return self._update(H, np.array([[var]]), np.array([z - (gyro_z - self.x[12])]))

    def state(self):
        x = self.x
        return x[0:3], x[3:6], x[6:10], x[10:13], x[13:16]

    def cov_blocks(self):
        J = self._J_q_to_att(self.x[6:10])
        P = self.P
        return (P[0:3, 0:3], P[3:6, 3:6], J @ P[6:10, 6:10] @ J.T, P[10:13, 10:13],
                P[13:16, 13:16])  # fmt: skip


FILTERS = {"KF-CV": KFCV, "KF-IMU": KFIMU, "EKF": EKF, "ESKF": ESKF}
