"""Independent closed loop of the motivating example: numpy + quadprog only.

Kinematics, derivatives, condensing and a Gauss-Newton SQP are written from the
paper's equations; nothing is imported from the authors' package, CasADi or
fatrop. Horizon convention as in the paper's OCP: controls u_0..u_{N-1}, error
cost at nodes 1..N-1 (node 0 does not depend on u), no terminal cost.
"""
import numpy as np
import quadprog

TS = 0.01
Q0 = np.array([0.0, np.pi / 2, -np.pi / 4])
Q_LO = np.array([-1, -np.pi - 0.01, -np.pi - 0.01])
Q_UP = -Q_LO
DQ_LIM, DDQ_LIM = 0.5, 1.5


def kinematics(q, dq, t):
    """Error, its rate, Jacobian and d(edot)/dq for arrays of nodes."""
    a, b = q[:, 1], q[:, 1] + q[:, 2]
    w, v = dq[:, 1], dq[:, 1] + dq[:, 2]
    sa, ca, sb, cb = np.sin(a), np.cos(a), np.sin(b), np.cos(b)
    zero, one = np.zeros_like(a), np.ones_like(a)
    e = np.stack([q[:, 0] + ca + cb - np.cos(t), sa + sb - 1.5], 1)
    jac = np.stack([np.stack([one, -sa - sb, -sb], 1),
                    np.stack([zero, ca + cb, cb], 1)], 1)
    de = np.einsum("kij,kj->ki", jac, dq)
    de[:, 0] += np.sin(t)
    djac = np.stack([np.stack([zero, -ca * w - cb * v, -cb * v], 1),
                     np.stack([zero, -sa * w - sb * v, -sb * v], 1)], 1)
    return e, de, jac, djac


class Mpc:
    """min sum [e;de]' Q [e;de] + mu |u|^2, Q = weight (x) I2 (2x2 weight)."""

    def __init__(self, n, mu, weight, gain=None):
        self.n, self.mu, self.gain = n, mu, gain
        self.weight = np.kron(np.asarray(weight, float), np.eye(2))
        k = np.arange(1, n + 1)[:, None]
        j = np.arange(n)[None, :]
        self.sv = TS * (j < k)
        self.sq = TS**2 * np.maximum(k - 1 - j, 0)
        self.u = np.zeros((n, 3))
        self.max_grad = 0.0
        self.not_converged = 0
        self.infeasible = 0

    def rollout(self, u, q0, dq0):
        k = np.arange(1, self.n + 1)[:, None]
        return q0 + k * TS * dq0 + self.sq @ u, dq0 + self.sv @ u

    def linearise(self, u, q0, dq0, t0):
        q, dq = self.rollout(u, q0, dq0)
        m = self.n - 1
        t = t0 + TS * np.arange(1, m + 1)
        e, de, jac, djac = kinematics(q[:m], dq[:m], t)
        r = np.hstack([e, de])
        cost = np.einsum("ki,ij,kj->", r, self.weight, r) + self.mu * (u**2).sum()
        top = np.einsum("kij,kl->kilj", jac, self.sq[:m])
        bottom = (np.einsum("kij,kl->kilj", djac, self.sq[:m])
                  + np.einsum("kij,kl->kilj", jac, self.sv[:m]))
        full = np.concatenate([top, bottom], 1).reshape(m, 4, 3 * self.n)
        wj = np.einsum("ij,kjl->kil", self.weight, full)
        flat = full.reshape(-1, 3 * self.n)
        hess = flat.T @ wj.reshape(-1, 3 * self.n) + self.mu * np.eye(3 * self.n)
        grad = wj.reshape(-1, 3 * self.n).T @ r.ravel() + self.mu * u.ravel()
        return cost, grad, hess

    def cost(self, u, q0, dq0, t0):
        q, dq = self.rollout(u, q0, dq0)
        m = self.n - 1
        e, de, _, _ = kinematics(q[:m], dq[:m], t0 + TS * np.arange(1, m + 1))
        r = np.hstack([e, de])
        return np.einsum("ki,ij,kj->", r, self.weight, r) + self.mu * (u**2).sum()

    def bounds(self, q0, dq0):
        """A u >= b for the paper's barrier-type limits (all linear in u)."""
        n, eye = self.n, np.eye(3)
        free_q, free_dq = self.rollout(np.zeros((n, 3)), q0, dq0)
        pos = np.kron(self.sv / self.gain + self.sq, eye)
        pos0 = (free_dq / self.gain + free_q).ravel()
        before = np.vstack([np.zeros((1, n)), self.sv[:-1]])
        vel = np.kron(np.eye(n) / self.gain + before, eye)
        vel0 = np.vstack([dq0, free_dq[:-1]]).ravel()
        a = np.vstack([pos, -pos, vel, -vel, np.eye(3 * n), -np.eye(3 * n)])
        b = np.concatenate([np.tile(Q_LO, n) - pos0, pos0 - np.tile(Q_UP, n),
                            -DQ_LIM - vel0, vel0 - DQ_LIM,
                            np.full(6 * n, -DDQ_LIM)])
        return a, b

    def solve(self, q0, dq0, t0, max_iter=60, tol=1e-9):
        u = self.u
        limits = self.bounds(q0, dq0) if self.gain else None
        for it in range(max_iter):
            cost, grad, hess = self.linearise(u, q0, dq0, t0)
            if limits:
                a, b = limits
                try:
                    step = quadprog.solve_qp(hess, -grad, a.T, b - a @ u.ravel())[0]
                except ValueError:
                    self.infeasible += 1
                    break
            else:
                step = -np.linalg.solve(hess, grad)
            step = step.reshape(-1, 3)
            alpha = 1.0
            if not limits or it > 0:
                while (self.cost(u + alpha * step, q0, dq0, t0)
                       > cost + 1e-13 * (1 + cost) and alpha > 1e-6):
                    alpha /= 2
            u = u + alpha * step
            if np.abs(step).max() < tol * (1 + np.abs(u).max()):
                break
        else:
            self.not_converged += 1
        self.u = u
        return u[0]


def weights(objective, lam=0.1, gain=2.0):
    if objective == "A":
        return [[1, 0], [0, 0]]
    if objective == "B":
        return [[1, 0], [0, lam]]
    return [[gain**2, gain], [gain, 1]]


def closed_loop(ctrl, lag, duration=5.0):
    """Same plant as the paper: Euler, dt = 0.01 s, optional first-order lag."""
    q, dq, ddq = Q0.copy(), np.zeros(3), np.zeros(3)
    errors, inputs = [], []
    for k in range(int(round(duration / TS)) + 1):
        t = k * TS
        cmd = ctrl.solve(q, dq, t)
        errors.append(kinematics(q[None], dq[None], np.array([t]))[0][0])
        inputs.append(cmd)
        ddq = ddq - TS * 15.0 * (ddq - cmd) if lag else cmd
        q, dq = q + TS * dq, dq + TS * ddq
    return np.array(errors), np.array(inputs)
