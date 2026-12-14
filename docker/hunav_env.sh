#!/bin/bash
# Environment of the HuNavSim image (sourced by entrypoint.sh and run_demo.sh).
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /hunav_ws/install/setup.bash
# hunav_agent_manager loads the per-agent behavior trees from
# <ws>/src/<wrapper package>/behavior_trees, the wrapper package being found
# through the ament index (simulator "Gazebo Classic" -> hunav_gazebo_wrapper).
# The image registers a marker-only prefix for that name whose
# behavior_trees directory points to docker/demo/behavior_trees.
export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH}:/hunav_ws/install/hunav_gazebo_wrapper"
# ROS logs go to $ROS_HOME (default ~/.ros); with "docker run --user <uid>" the
# home directory may not be writable, so fall back to a temporary directory.
if [ -z "${ROS_HOME:-}" ] && [ ! -w "${HOME:-/}" ]; then
  ROS_HOME="$(mktemp -d -t ros_home_XXXXXX)"
  export ROS_HOME
fi
