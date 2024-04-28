uint64 stamp

# Planning horizon (amount of discrete time steps)
int64 T
# Discrete time step size in seconds
float64 dt

# Initial velocity
float64 v_initial
# Initial acceleration
float64 a_initial

# Min/max positions along the reference path at each discrete time step
RangeConstraint[] s
# Min/max velocity
RangeConstraint v
# Min/max acceleration
RangeConstraint a
# Max jerk
float64 j

# Reference velocity
float64 v_ref
