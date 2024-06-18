uint64 stamp

# Planning horizon (amount of discrete time steps)
int64 T
# Discrete time step size in seconds
float64 dt

# Last plan
float64[] d_prev

# Longitudinal plan
float64[] velocities
float64[] accelerations
float64[] jerks
float64[] jounces


# Initial vehicle orientation
float64 theta_initial
# Reference path orientation at each discrete time step
float64[] theta_gamma

# Min/max lateral distance from the reference path at each discrete time step
# TODO: should later be d1, d2, d3. Deal with this after #18.
RangeConstraint[] d

# Initial vehicle curvature (steering angle / wheelbase length)
float64 kappa_initial
# Min/Max curvature / steering angle of ego vehicle
RangeConstraint[] kappa
# Min/Max rate of change of kappa
RangeConstraint d_kappa
