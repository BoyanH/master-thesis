"""
Adaptor classes for the creation of a simulation scenario.

Notes
-----
As the main goal of this module is to adapt a CommonRoad scenario
to the corresponding classes of the simulator of FU Berlin,
there are naturally a bunch of adaptors involved.

The root of the dependency graph is the `commonroad` module.
It can be interpreted as both defining the interface of our
internal interpretation of CommonRoad and adapting the
commonroad-io package to this interface.
Mostly, it consists of boilerplate classes, solely delegating
functionality to the commonroad-io package.
On one hand, it makes the implementation agnostic to changes
in the interface of CommonRoad, and equally important on the other,
it allows us to make minor but well-chosen tweaks to the interface
for a more elegant implementation of the conversion. An overview
of the changes made can be seen in the documentation of the
`commonroad` module.

The modules `atlas`, `autonomos_obstacle`, `autonomos_traffic_light`
and `fub` contain adaptor classes for the corresponding ROS message classes
in the most classical sense. They inherit the interface from the ROS
message classes and receive mostly CommonRoad objects in their constructors,
which should be mapped to the target interface. Mostly, as there are
naturally also some primitive types and helper adaptors involved.
These modules all depend on the `commonroad` module, as well as on
the corresponding classes they adapt, of course.

The module `_atlas_annotations`, the only private module in this
package, is a bit more special, as it does not implement any interface and
is itself not an adaptor. Its purpose is to build the XML annotations
for an Atlas map. Therefore, the module `atlas` depends on this module
to create the annotations based on the already converted map and the remaining
annotation-related information from a CommonRoad scenario.
"""
