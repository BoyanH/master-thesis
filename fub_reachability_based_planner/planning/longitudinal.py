"""
Implements the longitudinal planner via constrained convex optimization.
For further details, see lateral.py, as it was written first in this format
and better showcases the structure used for the implementation.
"""

import cvxpy as cp
import numpy as np
import scipy as sp
from dataclasses import dataclass
from typing import Optional, List
from fub_reachability_based_planner.srv import LongitudinalPlanRequest, LongitudinalPlanResponse


@dataclass(frozen=True)
class LongitudinalPlannerCosts:
    """
    Quadratic cost weights (i.e. diagonals of cost matrices).
    """
    # State cost weights
    w_s: float = 0
    w_v: float = 1
    w_a: float = 1
    w_j: float = 1

    # Input cost weights
    w_u: float = 1


class LongitudinalPlanner:
    def __init__(
            self,
            dt: float,
            T: int,
            costs: Optional[LongitudinalPlannerCosts] = None
    ):
        self.dt = dt
        self.T = T

        self._vars = _OptimizationProblemVariables(T)
        self._params = _OptimizationProblemParameters(T)
        self._dynamics = _SystemDynamics(dt)
        self._problem = self._build_problem(T, self._vars, self._params, self._dynamics)

        self._costs = costs or LongitudinalPlannerCosts()
        self._set_cost_parameters(self._costs)

    @property
    def costs(self):
        return self._costs

    @costs.setter
    def costs(self, costs: LongitudinalPlannerCosts):
        if costs == self._costs:
            return

        self._costs = costs
        self._set_cost_parameters(costs)

    def plan(self, req: 'LongitudinalPlanRequest') -> 'LongitudinalPlanResponse':
        """
        Notes
        -----
        Sets all parameters of the optimization problem already build
        in the _build_problem method and solves it.
        """
        v_initial = req.v_initial  # initial velocity
        v_ref = req.v_ref  # reference velocity
        v = req.v  # velocity constraint
        a = req.a  # acceleration constraints
        j = req.j  # jerk constraint
        s_0, *s = req.s  # positional constraints

        # Set parameters
        p = self._params
        # Initial state
        p.x_0.value = np.array([s_0.min, v_initial, 0, 0])
        # Kinematic constraints
        p.v_min.value = v.min
        p.v_max.value = v.max
        p.a_min.value = a.min
        p.a_max.value = a.max
        p.j.value = j
        # Corridor constraints
        p.s_min.value = np.array([s_t.min for s_t in s])
        p.s_max.value = np.array([s_t.max for s_t in s])

        # Target states and costs
        # Cost for deviating from reference velocity on every step
        # Alternatively, could be added as just a final state cost
        x_target = np.repeat(
            np.array([[0, v_ref, 0, 0]]),
            self.T,
            axis=0
        ).T
        p.Q_sqrt_dot_x_target.value = p.Q_sqrt.value @ x_target

        # Solve problem and pack response
        self._problem.solve(
            solver='ECOS',
            enforce_dpp=True,
            verbose=True,
        )

        if not self._problem.status.startswith('optimal'):
            return LongitudinalPlanResponse(
                success=False,
            )

        v = self._vars
        return LongitudinalPlanResponse(
            success=True,
            positions=v.x.value[0],
            velocities=v.x.value[1],
            accelerations=v.x.value[2],
            jerks=v.x.value[3],
            jounces=v.u.value[0],
        )

    @classmethod
    def _build_problem(
            cls,
            T: int,
            v: '_OptimizationProblemVariables',
            p: '_OptimizationProblemParameters',
            d: '_SystemDynamics',
    ) -> cp.Problem:
        """
        Builds the optimization problem for the specified time horizon
        T (number of discrete steps) with the provided variables, parameters
        and linear time-invariant system dynamics.
        """
        constraints = [v.x[:, 0] == p.x_0]
        cost = 0

        for t in range(T):
            # system constraint of linear time-invariant system
            constraints.append(v.x[:, t+1] == d.A @ v.x[:, t] + d.B @ v.u[:, t])

            # corridor constraints
            constraints.append(v.x[0, t+1] >= p.s_min[t])
            constraints.append(v.x[0, t+1] <= p.s_max[t])

            # velocity constraints
            constraints.append(v.x[1, t+1] >= p.v_min)
            constraints.append(v.x[1, t+1] <= p.v_max)

            # acceleration constraints
            constraints.append(v.x[2, t+1] >= p.a_min)
            constraints.append(v.x[2, t+1] <= p.a_max)

            # jerk constraints
            constraints.append(v.x[3, t+1] >= -p.j)
            constraints.append(v.x[3, t+1] <= p.j)

            # quadratic cost
            cost += cp.sum_squares(p.Q_sqrt @ v.x[:, t+1] - p.Q_sqrt_dot_x_target[:, t])
            cost += cp.sum_squares(p.R_sqrt @ v.u[:, t])

        return cp.Problem(cp.Minimize(cost), constraints)

    def _set_cost_parameters(self, costs: Optional[LongitudinalPlannerCosts]):
        self._params.Q_sqrt.value = self._get_cost_matrix_root([
            costs.w_s,
            costs.w_v,
            costs.w_a,
            costs.w_j,
        ])
        self._params.R_sqrt.value = self._get_cost_matrix_root([costs.w_u])

    @classmethod
    def _get_cost_matrix_root(cls, costs: List[float]) -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            the matrix square root of the
            diagonal matrix constructed from given cost weights.
        """
        cost_matrix = np.diag(costs)
        return sp.linalg.sqrtm(cost_matrix)


class _OptimizationProblemVariables:
    def __init__(self, T, n=4, m=1):
        # State
        self.x = cp.Variable(shape=(n, T+1))
        # Input
        self.u = cp.Variable(shape=(m, T))


class _OptimizationProblemParameters:
    def __init__(self, T, n=4, m=1):
        # Initial state
        self.x_0 = cp.Parameter(n)

        # Kinematic constraints (velocity, acceleration, jerk)
        self.v_min = cp.Parameter()
        self.v_max = cp.Parameter()
        self.a_min = cp.Parameter()
        self.a_max = cp.Parameter()
        # min/max jerk
        self.j = cp.Parameter()

        # Corridor constraints (min/max position)
        self.s_min = cp.Parameter(T)
        self.s_max = cp.Parameter(T)

        # Cost matrices
        # See lateral.py for further details
        self.Q_sqrt = cp.Parameter((n, n))
        self.Q_sqrt_dot_x_target = cp.Parameter((n, T))
        self.R_sqrt = cp.Parameter((m, m))


class _SystemDynamics:
    """
    Defines the matrices for the linear time-invariant system.
    """
    def __init__(self, dt):
        self.A = np.array([
            [1, dt, (dt**2)/2, (dt**3)/6],
            [0, 1, dt, (dt**2)/2],
            [0, 0, 1, dt],
            [0, 0, 0, 1]],
        )
        self.B = np.array([[
            (dt**4)/24,
            (dt**3)/6,
            (dt**2)/2,
            dt,
        ]]).T
