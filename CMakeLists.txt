# Tested with cmake 3.27.6
# See #13, commonroad-reach#3, #16
cmake_minimum_required(VERSION 3.25)
project(fub_reachability_based_planner)
set(CMAKE_CXX_STANDARD 17)

# Using the planner as plugin in fub_navigation
# requires us to build shared libraries
option(BUILD_SHARED_LIBS "Build using shared libraries" ON)

######################################
## Add external libraries           ##
######################################
include(external/commonroad_reach.cmake)

set(BOOST_MIN_VERSION "1.66.0")
find_package(Boost ${BOOST_MIN_VERSION} COMPONENTS context coroutine date_time thread system program_options regex REQUIRED)

######################################
## Find catkin macros and libraries ##
######################################

find_package(catkin REQUIRED COMPONENTS
#     ${PROJECT_NAME}_msgs
    message_generation
    dynamic_reconfigure
    nodelet
    roscpp
    tf2
    catkin_virtualenv
    jsk_recognition_msgs
    autonomos_atlas_ros
    autonomos_common_types
    autonomos_obstacle_msgs
    fub_trajectory_planner
    fub_obstacle_tools
    fub_atlas_tools
)

################################
## include common CMake setup ##
################################

find_package(fub_cmake REQUIRED)
include(FUB)

# Python package for scenario conversion between CommonRoad and Atlas
# Must be called before generate_dynamic_reconfigure_options
# See https://docs.ros.org/en/jade/api/catkin/html/user_guide/setup_dot_py.html
catkin_python_setup()

#######################################
## dynamic_reconfigure configuration ##
#######################################

# Note that these scripts can't use the virtual environment,
# so the dependencies in requirements.txt are not available.
generate_dynamic_reconfigure_options(
    cfg/ReachabilityBasedPlannerNode.cfg
    cfg/ReachabilityBasedPlanner.cfg
    cfg/ReachabilityVisualizer.cfg
    cfg/Scenario.cfg
    cfg/LQOptimization.cfg
)

################################################
## Declare ROS messages, services and actions ##
################################################
add_message_files(
    FILES
        RangeConstraint.msg
        LongitudinalPlanRequestPayload.msg
        LongitudinalPlanResponsePayload.msg
        LateralPlanRequestPayload.msg
        LateralPlanResponsePayload.msg
        PlanningStep.msg
)
add_service_files(
    FILES
        LongitudinalPlan.srv
        LateralPlan.srv
)

## Generate added messages and services with any dependencies listed here
generate_messages(
    DEPENDENCIES
        std_msgs
        nav_msgs
        fub_trajectory_msgs
)

###################################
## catkin specific configuration ##
###################################

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}_lib
    CATKIN_DEPENDS
#    ${PROJECT_NAME}_msgs
        dynamic_reconfigure
        nodelet
        jsk_recognition_msgs
        autonomos_atlas_ros
        autonomos_common_types
        autonomos_obstacle_msgs
        fub_trajectory_planner
        fub_obstacle_tools
        fub_atlas_tools
#    DEPENDS ... (e.g. eigen opencv)
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations

include_directories(SYSTEM
    ${catkin_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
    include
)


#####################################################
## Build library, node and nodelet of this package ##
#####################################################

##################
## Build lib ##
##################

## Declare a cpp library
add_library(${PROJECT_NAME}_lib
    src/ReachabilityBasedPlanner.cpp
    src/reachability/ReachabilityAnalysis.cpp
    src/reachability/ReachabilityAnalyser.cpp
    src/reachability/NullReachabilityVisualiser.h
    src/geometry_utils/geometry_utils.cpp
    src/driving_corridor/CCGraphNode.cpp
    src/driving_corridor/LonCCGraphNode.cpp
    src/driving_corridor/LatCCGraphNode.cpp
    src/driving_corridor/DrivingCorridorExtractor.cpp
    src/planning/LQOptimizationPlanner.cpp
)

## Add cmake target dependencies of the executable/library
## as an example, message headers may need to be generated before nodes
add_dependencies(${PROJECT_NAME}_lib
#    ${PROJECT_NAME}_generate_messages_cpp
    ${PROJECT_NAME}_gencfg
)

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_lib
    ${catkin_LIBRARIES}
    ${Boost_LIBRARIES}
    crreach
)

## Fail build on warnings
target_compile_options(${PROJECT_NAME}_lib PRIVATE
        # Default set of warn-about-everything flags
        -Werror -Wall -Wextra -pedantic-errors -Wconversion -Wsign-conversion
        # Some flags disabled from fub_cmake, which I do want for now
        -Wunused-variable
        -Wunused-function
        -Wunused-parameter
        -Wunused-local-typedefs
        -Wsign-compare
        -Wlong-long
        -Wmissing-field-initializers
        -Wdeprecated-declarations
)
set_property(TARGET ${PROJECT_NAME}_lib PROPERTY COMPILE_WARNING_AS_ERROR ON)

##################
## Build plugin ##
##################

add_library(${PROJECT_NAME}_plugin
    src/ReachabilityBasedPlannerPlugin.cpp
)

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_plugin
    ${PROJECT_NAME}_lib
)

###################
## Build nodelet ##
###################

## determines target name as lib[name].so, here: libfub_reachability_based_planner_nodelet.so
## the library path in nodelet_plugins.xml refers to this file
add_library(${PROJECT_NAME}_nodelet
    src/ReachabilityBasedPlannerNodelet.cpp
    src/reachability/ROSReachabilityVisualiser.cpp
)

add_dependencies(${PROJECT_NAME}_nodelet
#    ${PROJECT_NAME}_generate_messages_cpp
    ${PROJECT_NAME}_gencfg
    # http://docs.ros.org/groovy/api/catkin/html/howto/format1/cpp_msg_dependencies.html
    ${catkin_EXPORTED_TARGETS}
    ${PROJECT_NAME}_lib
)

target_link_libraries(${PROJECT_NAME}_nodelet
    ${catkin_LIBRARIES}
    ${PROJECT_NAME}_lib
)

################
## Build node ##
################

## Declare a cpp executable
add_executable(${PROJECT_NAME}_node
    src/ReachabilityBasedPlannerNode.cpp
)

add_dependencies(${PROJECT_NAME}_node
    ${PROJECT_NAME}_nodelet
)

target_link_libraries(${PROJECT_NAME}_node
    ${catkin_LIBRARIES}
)

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

# Python nodes
# See https://github.com/locusrobotics/catkin_virtualenv#bundling-virtualenv
install(FILES requirements.txt
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
catkin_generate_virtualenv(
        INPUT_REQUIREMENTS requirements.in
        # CommonRoad currently only supports python<3.10
        # Ubuntu 20 comes with python3.8, so it's convenient to use it
        PYTHON_INTERPRETER python3.8
)
catkin_install_python(
    PROGRAMS
        scripts/scenario_simulator.py
        scripts/path_planner.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark executables and/or libraries for installation
install(
    TARGETS
        ${PROJECT_NAME}_lib
        ${PROJECT_NAME}_node
        ${PROJECT_NAME}_nodelet
        ${PROJECT_NAME}_plugin
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
    FILES_MATCHING PATTERN "*.h"
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(
    DIRECTORY launch params rviz scenarios
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(
    FILES nodelet_plugins.xml reachability_based_planner_plugin.xml
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############

if(CATKIN_ENABLE_TESTING)
    include_directories(src)

    catkin_add_gtest(${PROJECT_NAME}-test
        # Tests
        test/exploratory/testGTest.cpp
        test/exploratory/testBoostCoroutines.cpp
        test/coroutine/testGenerator.cpp
        test/geometry/testGeometry.cpp
        test/driving_corridor/testCCGraph.cpp
        test/driving_corridor/testLonCCGraph.cpp
        test/driving_corridor/testDCExtraction.cpp

        # Mocking utilities
        test/coroutine/mocks.cpp
        test/driving_corridor/mocks.cpp
    )

    target_link_libraries(${PROJECT_NAME}-test
        ${PROJECT_NAME}_lib
        ${catkin_LIBRARIES}
        ${GTEST_BOTH_LIBRARIES}
    )
endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
