# HuNavSim (RAL 2023) - ROS 2 Humble image with the simulator-agnostic core
# (hunav_msgs, hunav_agent_manager, hunav_evaluator, hunav_rviz2_panel, hunav_sim)
# and a headless demo that needs no Gazebo / Webots / Isaac Sim and no GPU.
#
# Build:
#   docker build -t hunav_sim .
#
# Run the headless demo (6 human agents, one per robot-reaction behavior of the
# paper, driven by hunav_agent_manager through /compute_agents; a kinematic robot
# crosses the room; hunav_evaluator computes the social-navigation metrics).
# It takes about 1 min and ends with "[demo] RESULT: PASS|FAIL":
#   docker run --rm -e ROS_DOMAIN_ID=42 hunav_sim
#
# Keep the metrics CSV files on the host:
#   mkdir -p results && docker run --rm -v "$PWD/results:/results" \
#       -e HUNAV_RESULTS_DIR=/results --user "$(id -u):$(id -g)" hunav_sim
#
# Try another scenario (hunav_loader YAML; per-agent BTs must exist as
# docker/demo/behavior_trees/<yaml_base_name>__agent_<id>_bt.xml):
#   docker run --rm -v /path/to/my.yaml:/scenario.yaml -e HUNAV_SCENARIO=/scenario.yaml hunav_sim
#
# Shell / other entry points:
#   docker run --rm -it hunav_sim bash
#   docker run --rm hunav_sim ros2 pkg list | grep hunav
#
# The full simulator wrappers (hunav_gazebo_wrapper, hunav_webots_wrapper, ...) and
# the LLM-based hunav_behavior_tree_generator (needs hunav_gazebo_wrapper and an
# OpenAI API key) are not part of this image.

FROM ros:humble-ros-base

ARG LIGHTSFM_COMMIT=b30327cca189af2fb90443a5d0040cceb46d7195
ARG PEOPLE_COMMIT=0ae47f6e0208cedd84d19d066743fdc1d05fcafa
ARG BUILD_JOBS=3

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j${BUILD_JOBS}

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        git build-essential python3-colcon-common-extensions \
        ros-humble-behaviortree-cpp \
        ros-humble-nav2-behavior-tree ros-humble-nav2-util ros-humble-nav2-msgs \
        ros-humble-tf2-geometry-msgs ros-humble-tf-transformations \
        ros-humble-visualization-msgs ros-humble-nav-msgs ros-humble-std-srvs \
        ros-humble-angles \
        ros-humble-rviz-common ros-humble-rviz-default-plugins \
        ros-humble-rviz-rendering ros-humble-rviz-ogre-vendor \
        ros-humble-pluginlib ros-humble-resource-retriever \
        qtbase5-dev \
        python3-numpy python3-pandas python3-matplotlib python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# lightsfm: header-only Social Force Model library (installed to /usr/local/include/lightsfm)
RUN git clone https://github.com/robotics-upo/lightsfm.git /tmp/lightsfm \
    && git -C /tmp/lightsfm checkout ${LIGHTSFM_COMMIT} \
    && make -C /tmp/lightsfm install \
    && rm -rf /tmp/lightsfm

# people_msgs is not released for Humble: take it from the wg-perception/people ros2 branch
RUN git clone https://github.com/wg-perception/people.git /tmp/people \
    && git -C /tmp/people checkout ${PEOPLE_COMMIT} \
    && mkdir -p /hunav_ws/src \
    && cp -r /tmp/people/people_msgs /hunav_ws/src/people_msgs \
    && rm -rf /tmp/people

COPY . /hunav_ws/src/hunav_sim

WORKDIR /hunav_ws
RUN source /opt/ros/humble/setup.bash \
    && colcon build --parallel-workers ${BUILD_JOBS} \
         --packages-skip hunav_behavior_tree_generator \
         --cmake-args -DCMAKE_BUILD_TYPE=Release \
         --event-handlers console_cohesion+ \
    && rm -rf build log

# Marker-only ament prefix so that hunav_agent_manager finds the demo behavior
# trees (see docker/hunav_env.sh)
RUN mkdir -p /hunav_ws/install/hunav_gazebo_wrapper/share/ament_index/resource_index/packages \
             /hunav_ws/install/hunav_gazebo_wrapper/share/hunav_gazebo_wrapper \
             /hunav_ws/src/hunav_gazebo_wrapper \
    && touch /hunav_ws/install/hunav_gazebo_wrapper/share/ament_index/resource_index/packages/hunav_gazebo_wrapper \
    && ln -s /hunav_ws/src/hunav_sim/docker/demo/behavior_trees /hunav_ws/src/hunav_gazebo_wrapper/behavior_trees \
    && chmod +x /hunav_ws/src/hunav_sim/docker/*.sh /hunav_ws/src/hunav_sim/docker/demo/headless_sim.py

RUN useradd --create-home --shell /bin/bash hunav
USER hunav
WORKDIR /home/hunav

ENTRYPOINT ["/hunav_ws/src/hunav_sim/docker/entrypoint.sh"]
CMD ["/hunav_ws/src/hunav_sim/docker/run_demo.sh"]
