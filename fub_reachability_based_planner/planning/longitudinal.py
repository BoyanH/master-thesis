import cvxpy as cp
import numpy as np
from fub_reachability_based_planner.srv import LongitudinalPlanRequest, LongitudinalPlanResponse


class LongitudinalPlanner:
    def __init__(self):
        # Weights for velocity, acceleration and jerk
        self._w_s = 0
        self.w_v = 1
        self.w_a = 1
        self.w_j = 1
        self.w_u = 1

    def plan(self, req: 'LongitudinalPlanRequest') -> 'LongitudinalPlanResponse':
        dt = req.dt  # discrete time step size
        v_initial = req.v_initial  # initial velocity

        s_0, *s = req.s  # positional constraints
        v = req.v  # velocity constraint
        a = req.a  # acceleration constraints
        j = req.j  # jerk constraint

        v_ref = req.v_ref  # reference velocity

        N = len(s)  # number of time steps
        n = 4  # length of state vector
        m = 1  # length of input vector

        # Optimization problem variables
        x = cp.Variable(shape=(n, N+1))  # optimization vector x contains n states per time step
        u = cp.Variable(shape=(N, m))  # optimization vector u contains 1 state

        # Linear system matrices
        A = np.array([
            [1, dt, (dt**2)/2, (dt**3)/6],
            [0, 1, dt, (dt**2)/2],
            [0, 0, 1, dt],
            [0, 0, 0, 1]],
        )
        B = np.array([
            (dt**4)/24,
            (dt**3)/6,
            (dt**2)/2,
            dt,
        ])

        # Quadratic cost matrices
        Q = np.diag([self._w_s, self.w_v, self.w_a, self.w_j])
        R = self.w_u

        # Model formulation - constraints and costs
        x_0 = np.array([s_0.min, v_initial, 0, 0])
        constraints = [x[:, 0] == x_0]
        cost = 0
        for k in range(N):
            # system constraint of linear time-invariant system
            constraints.append(x[:, k+1] == A @ x[:, k] + B * u[k])

            # corridor constraints
            constraints.append(x[0, k+1] >= s[k].min)
            constraints.append(x[0, k+1] <= s[k].max)

            # velocity constraints
            constraints.append(x[1, k+1] >= v.min)
            constraints.append(x[1, k+1] <= v.max)

            # acceleration constraints
            constraints.append(x[2, k+1] >= a.min)
            constraints.append(x[2, k+1] <= a.max)

            # jerk constraints
            constraints.append(x[3, k+1] >= -j)
            constraints.append(x[3, k+1] <= j)

            # quadratic cost
            cost += cp.quad_form(x[:, k+1] - np.array([0, v_ref, 0, 0],), Q)
            cost += R * u[k]**2

        # Construct and solve LQO problem
        problem = cp.Problem(cp.Minimize(cost), constraints)
        problem.solve(solver='ECOS', verbose=True)

        if not problem.status.startswith('optimal'):
            return LongitudinalPlanResponse(
                success=False,
            )

        return LongitudinalPlanResponse(
            success=True,
            positions=x.value[0],
            velocities=x.value[1],
            accelerations=x.value[2],
            jerks=x.value[3],
            jounces=u.value,
        )
