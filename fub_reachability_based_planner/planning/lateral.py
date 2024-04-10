"""
Implements the lateral planner via constrained convex optimization.
More specifically, we are in the affine constrained linear quadratic regulator (LQR)
setting. We are using CVXPY to formulate the problem and the solver ECOS.
To avoid recompiling the problem on each iteration, we are using
disciplined parameterized programming (DPP).

For the theoretical background, see:
* PhD of Benjamin Gutjahr - https://publikationen.bibliothek.kit.edu/1000093098/36215719
    * That's the best resource, but of course a bit lengthy.
    * The linear time-varying matrices can be found in the appendix.
    * Chapter 5 discusses the lateral planning.
* Computationally Efficient Fail-safe Trajectory Planning for
  Self-driving Vehicles Using Convex Optimization
  - https://mediatum.ub.tum.de/doc/1454226/546305656605.pdf
    * A good overview of the system

For CVXPY, see:
* Example on control (constrained LQR)
  - https://colab.research.google.com/github/cvxgrp/cvx_short_course/blob/master/book/docs/intro/notebooks/control.ipynb
* Documentation on DPP
  - https://www.cvxpy.org/tutorial/advanced/index.html#disciplined-parametrized-programming
"""

import numpy as np
import cvxpy as cp
from typing import Tuple, List, Optional
from fub_reachability_based_planner.srv import LateralPlanRequest, LateralPlanResponse
from dataclasses import dataclass

# TODO:
#   * Implement reference path orientation interpolation as in paper
#   * Clean up request parameters and variable handling (T vs T+1 values).


@dataclass(frozen=True)
class LateralPlannerCosts:
    # State cost weights
    w_d: float = 1
    w_theta: float = 1
    w_kappa: float = 1
    w_d_kappa: float = 1

    # Final state cost weights
    fw_d: float = 1
    fw_theta: float = 1
    fw_kappa: float = 1
    fw_d_kappa: float = 1

    # Input cost weights
    w_u: float = 1

    # Cost of being closer to reachability border
    w_margin: float = 1

    # Slack variables cost
    w_slack: float = 1000


class LateralPlanner:
    def __init__(
            self,
            dt: float,
            T: int,
            Ts: int,
            target_margin: int = 0,
            costs: Optional[LateralPlannerCosts] = None,
    ):
        """
        Parameters
        ----------
        dt
            discrete time step size in seconds
        T
            length of planning horizon, i.e. number of discrete time steps
        Ts
            length of planning horizon to apply slack variables as constraints for
        costs
            weights for the quadratic cost terms
        """
        self.dt = dt
        self.T = T

        self._vars = _OptimizationProblemVariables(T)
        self._params = _OptimizationProblemParameters(T)
        self._dynamics_calculator = _SystemDynamicsCalculator(dt, T)
        self._problem = self._build_problem(T, Ts, self._vars, self._params)

        self._costs = costs or LateralPlannerCosts()
        self._target_margin = target_margin
        self._set_cost_parameters(self._costs)

    @property
    def costs(self):
        return self._costs

    @costs.setter
    def costs(self, costs: LateralPlannerCosts):
        if costs == self._costs:
            return

        self._costs = costs
        self._set_cost_parameters(costs)

    @property
    def target_margin(self) -> int:
        return self._target_margin

    @target_margin.setter
    def target_margin(self, margin: int):
        self._target_margin = margin

    def plan(self, req: 'LateralPlanRequest') -> 'LateralPlanResponse':
        theta_initial = req.theta_initial
        # TODO: same as below...
        _, *theta_gamma = req.theta_gamma
        d_0, *d = req.d
        kappa_initial = req.kappa_initial
        # TODO: pass kapa_initial as first value of kappa, as we do for d?
        _, *kappa = req.kappa
        d_kappa = req.d_kappa
        kappa_gamma = req.kappa_gamma

        # Set constraint parameters
        theta_gamma, theta_initial = self._get_continuous_orientations(theta_gamma, theta_initial)
        p = self._params
        p.x_0.value = np.array([d_0.min, theta_initial, kappa_initial, 0])
        p.d_min.value = np.array([d_t.min for d_t in d])
        p.d_max.value = np.array([d_t.max for d_t in d])
        p.kappa_min.value = np.array([k.min for k in kappa])
        p.kappa_max.value = np.array([k.max for k in kappa])
        p.d_kappa_min.value = d_kappa.min
        p.d_kappa_max.value = d_kappa.max

        # Set cost parameter
        x_target = np.array([
            [0, theta, 0, 0]
            for theta in theta_gamma
        ]).T
        p.Q_sqrt_dot_x_target.value = p.Q_sqrt.value @ x_target
        p.F_sqrt_dot_x_target.value = p.F_sqrt.value @ x_target[:, -1]
        p.M_sqrt_dot_m_target.value = p.M_sqrt.value @ np.array([self._target_margin])

        # Set system state matrix parameters
        dynamics = self._dynamics_calculator.compute(
            # We don't care about the final longitudinal state,
            # as we don't need the system dynamics at that point
            req.velocities[:-1],
            req.accelerations[:-1],
            req.jerks[:-1],
            # jounces are controls, so only T of them
            req.jounces,
        )
        for t in range(self.T):
            p.A_t[t].value = dynamics.A[t]
            p.B_t[t].value = dynamics.B[t]

            # TODO: Use linear interpolation as in paper; quick hack to get up and running
            z_t = np.array([theta_gamma[t], theta_gamma[t]])
            p.z[t].value = dynamics.D[t].dot(z_t)

        # Solve problem and pack response
        self._problem.solve(
            solver='ECOS',
            enforce_dpp=True,
            verbose=True,
        )

        if not self._problem.status.startswith('optimal'):
            return LateralPlanResponse(
                success=False,
            )

        print(f'margin: {self._vars.margin.value}')

        v = self._vars
        orientations = self._normalize_orientations(v.x.value[1])
        return LateralPlanResponse(
            success=True,
            positions=v.x.value[0],
            orientations=orientations,
            curvatures=v.x.value[2],
        )

    @classmethod
    def _build_problem(
            cls,
            T: int,
            Ts: int,
            v: '_OptimizationProblemVariables',
            p: '_OptimizationProblemParameters',
    ) -> cp.Problem:
        """
        Returns
        -------
        any
            The affine time-varying constrained LQR planning problem constructed
            from given variables and parameters.
        """
        constraints = [v.x[:, 0] == p.x_0]
        cost = 0

        for t in range(T):
            # linear time-invariant system constraint
            constraints.append(
                v.x[:, t+1] == p.A_t[t] @ v.x[:, t] + p.B_t[t] @ v.u[:, t] + p.z[t]
            )

            # slack for "soft" constraints
            slack = v.s if t < Ts else 0

            # corridor constraints
            # TODO: should be d1, d2, d3
            constraints.append(v.x[0, t+1] >= p.d_min[t] - slack + v.margin[:, t])
            constraints.append(v.x[0, t+1] <= p.d_max[t] + slack - v.margin[:, t])

            # curvature constraints
            constraints.append(v.x[2, t+1] >= p.kappa_min[t] - slack)
            constraints.append(v.x[2, t+1] <= p.kappa_max[t] + slack)

            # curvature rate constraints
            constraints.append(v.x[3, t+1] >= p.d_kappa_min - slack)
            constraints.append(v.x[3, t+1] <= p.d_kappa_max + slack)

            # quadratic costs
            # See comments in parameter definition. This is just a quadratic form, reformulated to be DPP-compliant.
            cost += cp.sum_squares(p.Q_sqrt @ v.x[:, t+1] - p.Q_sqrt_dot_x_target[:, t])
            cost += cp.sum_squares(p.R_sqrt @ v.u[:, t])

            # cost for lesser margin to reachability border
            cost += cp.sum_squares(p.M_sqrt @ v.margin[:, t] * 5 - p.M_sqrt_dot_m_target)

        # costs for slack variables
        cost += cp.sum_squares(p.S_sqrt @ v.s)

        # final costs
        cost += cp.sum_squares(p.F_sqrt @ v.x[:, T] - p.F_sqrt_dot_x_target)

        return cp.Problem(cp.Minimize(cost), constraints)

    def _set_cost_parameters(self, costs: Optional[LateralPlannerCosts]):
        self._params.Q_sqrt.value = self._get_cost_matrix_root([
            costs.w_d,
            costs.w_theta,
            costs.w_kappa,
            costs.w_d_kappa,
        ])
        self._params.F_sqrt.value = self._get_cost_matrix_root([
            costs.fw_d,
            costs.fw_theta,
            costs.fw_kappa,
            costs.fw_d_kappa,
        ])
        self._params.R_sqrt.value = self._get_cost_matrix_root([costs.w_u])
        self._params.M_sqrt.value = self._get_cost_matrix_root([costs.w_margin])
        self._params.S_sqrt.value = self._get_cost_matrix_root([costs.w_slack])

    @classmethod
    def _get_continuous_orientations(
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
        any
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
    def _normalize_orientations(cls, orientations: np.ndarray) -> np.ndarray:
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
    def _get_cost_matrix_root(cls, costs: List[float]) -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            the matrix square root of the
            diagonal matrix constructed from given cost weights.
        """
        return np.diag(np.sqrt(costs))


class _OptimizationProblemParameters:
    def __init__(self, T, n=4, m=1, s=1):
        """
        Parameters
        ----------
        T
            number of discrete time steps
        n
            size of state vector
        m
            size of input vector
        s
            number of slack variables
        """
        # disturbance/noise
        self.z = [cp.Parameter(n) for _ in range(T)]

        # Matrices for linear time-variant dynamics
        self.A_t = [cp.Parameter((n, n)) for _ in range(T)]
        self.B_t = [cp.Parameter((n, m)) for _ in range(T)]

        # Constraint parameters
        # Initial state
        self.x_0 = cp.Parameter(n)
        # Min/max deviation from reference path
        self.d_min = cp.Parameter(T)
        self.d_max = cp.Parameter(T)
        # Min/max ego vehicle curvature
        self.kappa_min = cp.Parameter(T)
        self.kappa_max = cp.Parameter(T)
        # Min/max ego vehicle curvature rate
        self.d_kappa_min = cp.Parameter()
        self.d_kappa_max = cp.Parameter()

        # Quadratic forms for cost functions
        # using matrix square root to formulate a DPP-conform problem
        # See https://www.cvxpy.org/tutorial/advanced/index.html#the-dpp-ruleset
        # TODO: these could be time-variant, as in paper
        self.Q_sqrt = cp.Parameter((n, n))  # state costs
        self.F_sqrt = cp.Parameter((n, n))  # final state costs
        self.R_sqrt = cp.Parameter((m, m))  # input costs
        # Parameter multiplications is not affine and thus not DPP-conform
        # But we can use a parameter for the result of the product
        # Q(x-x_t) = Qx - Qx_t
        self.Q_sqrt_dot_x_target = cp.Parameter((n, T))
        self.F_sqrt_dot_x_target = cp.Parameter(n)

        # Cost for being closer to reachability border
        self.M_sqrt = cp.Parameter((1, 1))
        self.M_sqrt_dot_m_target = cp.Parameter(1)
        # Slack costs
        self.S_sqrt = cp.Parameter((s, s))


class _OptimizationProblemVariables:
    def __init__(self, T, n=4, m=1, s=1):
        """
        Parameters
        ----------
        T
            number of discrete time steps
        n
            size of state vector
        m
            size of input vector
        s
            number of slack variables
        """
        # state
        self.x = cp.Variable((n, T+1))
        # input
        self.u = cp.Variable((m, T))
        # slack
        self.s = cp.Variable(s, nonneg=True)
        # margin
        self.margin = cp.Variable((1, T), nonneg=True)


@dataclass
class _SystemDynamics:
    """
    Contains the system dynamics of a linear time-varying system.
    Matrices can be indexed with a given time step t,
    to yield the system matrix for that step, e.g. dynamics.A[t].
    """
    A: '_TimeVariantMatrix'
    B: '_TimeVariantMatrix'
    D: '_TimeVariantMatrix'


class _SystemDynamicsCalculator:
    """
    Responsible for building linear time-varying
    system matrices.
    See Appendix 4 in the PhD of Benjamin Gutjahr
    https://publikationen.bibliothek.kit.edu/1000093098/36215719
    """
    def __init__(self, dt: float, T: int):
        """
        Constructs the static matrices from the appendix.
        """
        self._A_k = self._duplicated_in_3d(
            np.array([
                [1, 1 / 24, 1 / 1152, dt ** 3 / 2],
                [0, 1, 1 / 24, dt ** 2 / 120],
                [0, 0, 1, dt],
                [0, 0, 0, 1],
            ]),
            T,
        )
        self._a_tilde_k = np.array([dt ** 4, 4 * dt ** 3, 12 * dt ** 2, 24 * dt]).T
        self._a_hat_k = np.array([4 * dt ** 3, 15 * dt ** 2, 40 * dt, 60]).T
        self._a_check_k = np.array([
            [1/810*dt**6, 3/320*dt**5, 2/315*dt**4, 7/180*dt**3],
            [0, 1/56*dt**4, 7/72*dt**3, 3/20*dt**2],
            [0, 0, 2/15*dt**2, 5/12*dt],
            [0, 0, 0, 1/3],
        ])
        self._B_k = self._duplicated_in_3d(
            np.array([[dt**4/2, dt**3/360, dt**2/2, dt]]).T,
            T,
        )
        self._b_tilde_k = np.array([
            [1/2160*dt**6, 11/3240*dt**5, 5/576*dt**4, 1/84*dt**3],
            [0, 1/160*dt**4, 9/280*dt**3, 2/45*dt**2],
            [0, 0, 1/24*dt**2, 7/60*dt],
            [0, 0, 0, 1/12],
        ])
        self._b_hat_k = np.array([5 * dt ** 5, 18 * dt ** 2, 45 * dt, 60]).T
        self._D_k = self._duplicated_in_3d(
            np.array([
                [-dt/120, 0, 0, 0],
                [-dt/120, 0, 0, 0]
            ]).T,
            T,
        )
        self._d_tilde_k = np.array([dt ** 3, 5 * dt ** 2, 20 * dt, 60]).T
        self._d_hat_k = np.array([4 * dt ** 3, 15 * dt ** 2, 40 * dt, 60]).T

    def compute(
            self,
            velocities: List[float],
            accelerations: List[float],
            jerks: List[float],
            jounces: List[float],
    ) -> '_SystemDynamics':
        """
        Notes
        -----
        Computes the system dynamics using the static matrices precomputed
        in the constructor and the state matrix phi constructed from
        the given longitudinal plan.
        The implementation is vectorized, so we compute vectors
        a_tilde instead of scalars as in the paper. We use these vectors
        to then set certain matrix entries for all time steps at once
        by using 3d matrices.
        """
        phi = np.array([
            jounces,
            jerks,
            accelerations,
            velocities,
        ])

        # A
        # Note these are all vectors
        a_tilde = self._a_tilde_k.dot(phi)
        a_hat = self._a_hat_k.dot(phi)
        a_check = self._quad_form(phi, self._a_check_k)
        A = self._A_k.copy()
        # And we're setting them down the 3. dimension
        A[0, 1] *= a_tilde
        A[0, 2] *= a_tilde**2
        A[0, 3] *= a_check
        A[1, 2] *= a_tilde
        A[1, 3] *= a_hat

        # B
        b_tilde = self._quad_form(phi, self._b_tilde_k)
        b_hat = self._b_hat_k.dot(phi)
        B = self._B_k.copy()
        B[0, 0] *= b_tilde
        B[1, 0] *= b_hat

        # D
        d_tilde = self._d_tilde_k.dot(phi)
        d_hat = self._d_hat_k.dot(phi)
        D = self._D_k.copy()
        D[0, 0] *= d_tilde
        D[0, 1] *= d_hat

        # In the returned system dynamics,
        # dynamics.A[t] is equivalent to A[..., t]
        # This hides the fact we are internally working with 3d matrices
        return _SystemDynamics(*(
            _TimeVariantMatrix(matrix)
            for matrix in (A, B, D)
        ))

    @classmethod
    def _duplicated_in_3d(cls, A: np.ndarray, n: int):
        """
        Returns
        -------
            the matrix A duplicated n times in the 3. dimension
        """
        return np.repeat(A[:, :, np.newaxis], n, axis=2)

    @classmethod
    def _quad_form(cls, X: np.ndarray, A: np.ndarray) -> np.ndarray:
        """
        Computes the quadratic form of an array of x vectors X
        with the matrix A.
        Parameters
        ----------
        X
            an array of x vectors
        A
            matrix to compute x.T @ A @ x for
        Returns
        -------
            vector of quadratic form results
        """
        return (X.T.dot(A) * X.T).sum(axis=1)


class _TimeVariantMatrix:
    """
    Indexing this matrix at time step t (matrix[t])
    yields the corresponding system matrix at time step t.
    """

    # This class hides the fact that _DynamicsCalculator
    # is working with 3d matrices.

    def __init__(self, element):
        self._element = element

    def __getitem__(self, item):
        return self._element[..., item]
