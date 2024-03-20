import numpy as np
import cvxpy as cp
from typing import Tuple
from fub_reachability_based_planner.srv import LateralPlanRequest, LateralPlanResponse


class LateralPlanner:
    def __init__(self):
        self.w_d = 1
        self.w_theta = 1
        self.w_kappa = 1
        self.w_d_kappa = 1

    def plan(self, req: 'LateralPlanRequest') -> 'LateralPlanResponse':
        dt = req.dt
        v = req.v
        theta_initial = req.theta_initial
        theta_gamma = req.theta_gamma
        d_0, *d = req.d
        kappa_initial = req.kappa_initial
        kappa = req.kappa
        d_kappa = req.d_kappa
        kappa_gamma = req.kappa_gamma

        N = len(d)  # number of time steps
        n = 4  # length of state vector
        m = 1  # length of input vector

        # Optimization problem variables
        x = cp.Variable(shape=(n, N+1))  # optimization vector x contains n states per time step
        u = cp.Variable(shape=(N, m))  # optimization vector u contains 1 state

        # Linear system matrices
        # See self.A(v), self.z(v)
        # TODO: As d_kappa is derivative of kappa, I added the (dt**2)/2 part from intergration.
        #       Ensure this is correct and nothing needs to be added for other state variables.
        B = np.array([0, 0, (dt**2)/2, dt])

        # Quadratic cost matrix
        Q = np.diag([self.w_d, self.w_theta, self.w_kappa, self.w_d_kappa])

        theta_gamma, theta_initial = self.get_continuous_orientations(theta_gamma, theta_initial)

        # Model formulation - constraints and costs
        x_0 = np.array([d_0.min, theta_initial, kappa_initial, 0])
        constraints = [x[:, 0] == x_0]
        cost = 0
        for k in range(N):
            # system constraint of linear time-invariant system
            z_t = theta_gamma[k+1]
            constraints.append(x[:, k+1] == self.A(v[k], dt) @ x[:, k] + B * u[k] + self.z(v[k], dt) * z_t)

            # corridor constraints
            # TODO: should be d1, d2, d3
            constraints.append(x[0, k+1] >= d[k].min)
            constraints.append(x[0, k+1] <= d[k].max)

            # curvature constraints
            constraints.append(x[2, k+1] >= kappa[k].min)
            constraints.append(x[2, k+1] <= kappa[k].max)

            # curvature rate constraints
            constraints.append(x[3, k+1] >= d_kappa.min)
            constraints.append(x[3, k+1] <= d_kappa.max)

            # quadratic cost
            cost += cp.quad_form(x[:, k+1] - np.array([0, theta_gamma[k+1], kappa_gamma[k+1], 0],), Q)

        # Construct and solve LQO problem
        problem = cp.Problem(cp.Minimize(cost), constraints)
        problem.solve(solver='ECOS', verbose=True)

        if not problem.status.startswith('optimal'):
            return LateralPlanResponse(
                success=False,
            )

        orientations = self.normalize_orientations(x.value[1])

        return LateralPlanResponse(
            success=True,
            positions=x.value[0],
            orientations=orientations,
            curvatures=x.value[2],
        )

    @classmethod
    def get_continuous_orientations(
            cls,
            theta_gamma: np.ndarray,
            theta_initial: float,
    ) -> Tuple[np.ndarray, float]:
        """
        Ensure reference path orientation is continuous
        Instead of going from pi to -pi+delta, goes to pi+delta
        Instead of going from 2pi to delta, goes to 2pi+delta

        Returns
        -------
            continuous reference path orientation and
            corresponding initial orientation
        """
        theta_gamma = np.array(theta_gamma)
        theta_gamma[theta_gamma < 0] += 2*np.pi
        for i in range(1, len(theta_gamma)):
            diff = theta_gamma[i] - theta_gamma[i-1]
            abs_diff = abs(diff)

            if abs_diff > np.pi:
                k = np.ceil((abs_diff-np.pi) / (2*np.pi))

                theta_gamma[i] += 2*np.pi*k * -np.sign(diff)

        # Apply same transformation to initial ego vehicle orientation
        gamma_diff = abs(theta_gamma[0] - theta_initial)
        if gamma_diff > np.pi:
            theta_initial += 2*np.pi

        return theta_gamma, theta_initial

    @classmethod
    def normalize_orientations(cls, orientations):
        """
        Ensure orientations are in the form expected by odometry,
        i.e. in (-PI, PI), and not as normalized by get_continuous_curvatures
        """
        # Reverse transformation in the form expected by odometry
        orientations = np.array(orientations)
        orientations %= 2*np.pi
        orientations[orientations > np.pi] -= 2*np.pi
        return orientations

    @classmethod
    def A(cls, v, dt):
        return np.array([
            [1, v*dt, 0, 0],
            [0, 1, v*dt, 0],
            [0, 0, 1, dt],
            [0, 0, 0, 1],
        ])

    @classmethod
    def z(cls, v, dt):
        return np.array([-v*dt, 0, 0, 0])
