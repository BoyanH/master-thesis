cmake_minimum_required(VERSION 3.0.2)
project(fub_reachability_based_planner)

######################################
## Add external libraries           ##
######################################
include(external/commonroad_reach.cmake)
include(external/my_generate_dynamic_reconfigure_options.cmake)

######################################
## Find catkin macros and libraries ##
######################################

find_package(catkin REQUIRED COMPONENTS
#     ${PROJECT_NAME}_msgs
    dynamic_reconfigure
    nodelet
    roscpp
    catkin_virtualenv
    autonomos_atlas_ros
    autonomos_common_types
    autonomos_obstacle_msgs
    fub_trajectory_planner
    fub_obstacle_tools
)

################################
## include common CMake setup ##
################################

find_package(fub_cmake REQUIRED)
include(FUB)

# TODO: cleanup, but this needs to be before generate_dynamic_reconfigure_options
#       so that we can use ${PROJECT_NAME}_VENV_DEVEL_DIR
catkin_generate_virtualenv(
        INPUT_REQUIREMENTS requirements.in
        # CommonRoad currently only supports python<3.10
        # Ubuntu 20 comes with python3.8, so it's convenient to use it
        PYTHON_INTERPRETER python3.8
)

#######################################
## dynamic_reconfigure configuration ##
#######################################

catkin_python_setup()

set(SYS_PY_EXECUTABLE "${PYTHON_EXECUTABLE}")
set(PYTHON_EXECUTABLE "${${PROJECT_NAME}_VENV_DEVEL_DIR}/bin/python")
my_generate_dynamic_reconfigure_options(
    # TODO: This interface will only be available if the pull request below is approved
    #       https://github.com/ros/dynamic_reconfigure/pull/198
    #       Using a patched version from external/ until this is done.
    SOURCES
        cfg/ReachabilityBasedPlanner.cfg
        cfg/Scenario.cfg
    DEPENDENCIES
        ${${PROJECT_NAME}_VENV_DEVEL_DIR}
)
# TODO: needed?
# TODO: Now almost certain the answer is yes at this point, but don't know why.
#       The venv should be a proper environment with a perfectly fine interpreter
#       and all ROS-related stuff installed...
set(PYTHON_EXECUTABLE ${SYS_PY_EXECUTABLE})

################################################
## Declare ROS messages, services and actions ##
################################################
#add_service_files(
#    FILES
#    ReachabilityBasedPlanner.srv
#)

## Generate added messages and services with any dependencies listed here
#generate_messages(
#    DEPENDENCIES
#    fub_other_package_msgs
#)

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
        autonomos_atlas_ros
        autonomos_common_types
        autonomos_obstacle_msgs
        fub_trajectory_planner
        fub_obstacle_tools
#    DEPENDS ... (e.g. eigen opencv)
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations

include_directories(SYSTEM
    ${catkin_INCLUDE_DIRS}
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
)
set_property(TARGET ${PROJECT_NAME}_lib PROPERTY POSITION_INDEPENDENT_CODE ON)

## Add cmake target dependencies of the executable/library
## as an example, message headers may need to be generated before nodes
add_dependencies(${PROJECT_NAME}_lib
#    ${PROJECT_NAME}_generate_messages_cpp
    ${PROJECT_NAME}_gencfg
)

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_lib
    ${catkin_LIBRARIES}
    crreach  # TODO: add wherever necessary; used here just for testing
)

##################
## Build plugin ##
##################

add_library(${PROJECT_NAME}_plugin SHARED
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
catkin_install_python(
    PROGRAMS
        scripts/scenario_simulator.py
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
    DIRECTORY launch
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(
    FILES nodelet_plugins.xml reachability_based_planner_plugin.xml
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_example.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
