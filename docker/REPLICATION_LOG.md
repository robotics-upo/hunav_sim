---
venue: RAL
year: 2023
repo: robotics-upo__hunav_sim
url: https://github.com/robotics-upo/hunav_sim
commit: 35c2d81
paper: "HuNavSim: A ROS 2 Human Navigation Simulator for Benchmarking Human-Aware Robot Navigation"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: none (README points to the separate robotics-upo/hunavsim_containers repo with Gazebo/Webots/Isaac images; not used)
replication_files: Dockerfile, .dockerignore, docker/entrypoint.sh, docker/hunav_env.sh, docker/run_demo.sh, docker/demo/demo.launch.py, docker/demo/headless_sim.py, docker/demo/scenario.yaml, docker/demo/behavior_trees/*.xml
base_image: ros:humble-ros-base
gpu_required: "no"
data: synthetic (6-agent scenario YAML and behavior trees written for the demo)
demo: hunav_loader + hunav_agent_manager (BTs + Social Force Model via /compute_agents) + hunav_evaluator driven by a headless 2-D stand-in for a simulator wrapper; a kinematic robot crosses a room with one agent per paper behavior; evaluator writes the metrics CSVs
run_command: docker build -t osrr/robotics-upo__hunav_sim:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=68 osrr/robotics-upo__hunav_sim:demo
result: partial
result_detail: "6 BTs loaded, all agents walk (12.9-33.7 m in 29.5 s sim), surprised/curious/threatening agents report active reactions (80/60/30 steps), scared AvoidRobot runs, robot reaches goal; hunav_evaluator writes 31 numeric metrics + 6 per-behavior CSVs; RESULT: PASS"
fixes: people_msgs from wg-perception/people ros2 branch (not released for Humble); lightsfm headers installed from source at pinned commit; libqt5xml5-dev not in Jammy (Qt5Xml is in qtbase5-dev); BT generator package skipped (needs hunav_gazebo_wrapper + OpenAI key); BT directory is resolved via a wrapper package -> marker-only ament prefix hunav_gazebo_wrapper with behavior_trees symlinked to docker/demo; ScaredNav simple action unusable (safe_distance port not registered) -> AvoidRobot node; evaluator result_path overridden (default is a path inside a Gazebo container); ROS_HOME fallback for docker run --user
image_size: 1.94 GB
build_minutes: 4
work_minutes: 75
date: "2026-12-14"
---

## Summary

HuNavSim's simulator-agnostic core (v2.0 branch, the only branch of the OSRR mirror) builds in a
ROS 2 Humble image: `hunav_msgs`, `hunav_agent_manager`, `hunav_evaluator`, `hunav_rviz2_panel`,
`hunav_sim` and the third-party `people_msgs` (6 packages, colcon, 66 s with 3 workers). The core
needs a simulator wrapper (Gazebo / Webots / Isaac Sim, separate repositories) to drive it, so the
demo adds `docker/demo/headless_sim.py`, a GUI-less stand-in that does exactly what the wrappers do
(fills `Agents`/`Agent` messages with positions, velocities and closest obstacles, calls
`/compute_agents` each step and applies the returned states) in a 12 x 16 m walled room, with a toy
kinematic robot crossing it. Six agents, one per behavior of the paper (regular, surprised, scared,
curious, threatening, impassive), are driven by per-agent behavior trees and the Social Force Model;
the evaluator records `/human_states` and `/robot_states` and computes its metric set. The demo is
headless, CPU-only, ~35 s wall time, and ends with `[demo] RESULT: PASS`.

## Repository

- `hunav_msgs`: Agent/Agents/AgentBehavior messages and the services used by wrappers.
- `hunav_agent_manager` (C++): `hunav_loader` (scenario YAML -> parameters, `/get_parameters`)
  and `hunav_agent_manager` (`BTnode`: BehaviorTree.CPP v4 trees per agent + `AgentManager` with
  lightsfm Social Force Model and the robot reactions; services `/compute_agents`, `/move_agent`, ...).
- `hunav_evaluator` (Python): social-navigation metrics (paper's metric set plus SEAN 2.0,
  SocNavBench, SFM-based, danger/surprise costs), CSV output, per-behavior split.
- `hunav_rviz2_panel` (C++/Qt RViz2 panel, GUI), `hunav_behavior_tree_generator` (LLM/OpenAI-based
  BT generator), `hunav_sim` (metapackage).
- No Dockerfile, no tests beyond ament linters, no bundled scenario: the scenarios and the
  per-agent BT XML files live in the wrapper repositories.

## Steps

1. Read README, CMake/package files, `bt_node.cpp`, `hunav_loader.cpp`, `agent_manager.cpp`,
   `hunav_evaluator_node.py`, and (for the protocol) `robotics-upo/hunav_gazebo_wrapper` v2.0
   (`HuNavPlugin.cpp`, `WorldGenerator.cpp`, `scenarios/agents_cafe.yaml`, `behavior_trees/`) and
   `robotics-upo/hunavsim_containers` v2.0 (dependency list). The README's YAML example is from v1
   (goal names, integer behavior type); v2.0 uses `global_goals.<id>` and behavior names.
2. Dockerfile on `ros:humble-ros-base`: apt `ros-humble-behaviortree-cpp` (v4),
   `nav2-behavior-tree`, rviz packages, Qt5, pandas/matplotlib; lightsfm `make install` at commit
   b30327c; `people_msgs` copied from wg-perception/people ros2 @ 0ae47f6; colcon with
   `--parallel-workers 3`, `MAKEFLAGS=-j3`, skipping `hunav_behavior_tree_generator`.
   First build failed: `E: Unable to locate package libqt5xml5-dev` (not a Jammy package;
   Qt5Xml ships in qtbase5-dev) -> removed. Second build: 6 packages finished, only compiler
   warnings in hunav_agent_manager.
3. `hunav_agent_manager` loads the BTs from `<ws>/src/<wrapper pkg>/behavior_trees/
   <yaml_base_name>__agent_<id>_bt.xml`, the wrapper package being looked up in the ament index
   from the `simulator` parameter. Solution: a marker-only ament prefix
   `/hunav_ws/install/hunav_gazebo_wrapper` (added to `AMENT_PREFIX_PATH` in
   `docker/hunav_env.sh`) and `/hunav_ws/src/hunav_gazebo_wrapper/behavior_trees` ->
   `docker/demo/behavior_trees` (no upstream code changed).
4. Wrote the scenario (6 agents, 10 global goals), the BTs (structure of the v2.0 templates and of
   the gazebo-wrapper agent BTs: `SetGoal` sequence + reaction sequence + `RegularNavTree`
   subtree), `headless_sim.py` and `demo.launch.py`.
5. Run 1: everything worked (BTs loaded, evaluator CSVs written) but only the surprised agent
   reacted: the robot never came within the visibility distance / field of view of the others.
   Re-placed scared/curious/threatening agents head-on to the robot path.
6. Runs 2-3: surprised, curious and threatening report `behavior.state = 1`; the threatening agent
   blocks the robot. The scared agent does run away (manager prints
   `Agent 3: Reached safe distance for first time`, agent moves back north) but its state stays 0:
   `AgentManager::avoidRobot` sets `state = 1` and then calls `computeForces(id)`, which resets
   `state = 0` for that agent. The simple BT action `ScaredNav` cannot be used either: it reads a
   `safe_distance` port that is not in its registered port list (throws). So the PASS criterion
   counts surprised/curious/threatening from `behavior.state`, and `run_demo.sh` reports the
   scared reaction from the manager log. (A kinematic "running away" heuristic was tried and
   dropped: not discriminative.)
7. `docker run --user $(id -u):$(id -g)` failed with `PermissionError: '/.ros'` (no writable HOME)
   -> `hunav_env.sh` sets `ROS_HOME` to a temp dir when HOME is not writable. Default run is as
   the image's non-root user `hunav`.
8. Final image rebuilt (1.94 GB), default run PASS; run with host-mounted results dir also PASS.
   All runs used `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=68`; builds used 3
   colcon workers / `MAKEFLAGS=-j3`.

## Result

```
[demo] agent1  Regular     start=(-5.00,-2.00) end=( 0.56,-1.98) walked=33.70 m min_dist_to_robot=1.63 m reaction_active_steps=0
[demo] agent2  Surprised   start=(-4.00, 2.50) end=(-0.43, 2.98) walked=19.38 m min_dist_to_robot=1.28 m reaction_active_steps=80
[demo] agent3  Scared      start=(-0.50, 4.00) end=( 0.16,-3.94) walked=12.94 m min_dist_to_robot=0.86 m reaction_active_steps=0
[demo] agent4  Curious     start=( 3.50, 6.50) end=(-1.20,-4.66) walked=12.94 m min_dist_to_robot=0.96 m reaction_active_steps=60
[demo] agent5  Threatening start=( 1.00, 6.50) end=( 0.47, 0.93) walked=26.75 m min_dist_to_robot=0.09 m reaction_active_steps=30
[demo] agent6  Impassive   start=( 5.00, 0.50) end=(-3.11, 2.55) walked=25.52 m min_dist_to_robot=2.14 m reaction_active_steps=0
[demo] robot reached goal: True (sim time 29.5 s)
[demo] agents that reacted to the robot: 3/3 ['agent2', 'agent4', 'agent5']
[demo]   time_to_reach_goal                 29.2
[demo]   path_length                        16.989087296101548
[demo]   avg_distance_to_closest_person     1.7136168763376862
[demo]   intimate_space_intrusions          19.795221843003414
[demo]   personal_space_intrusions          30.034129692832767
[demo]   social_space_intrusions            33.78839590443686
[demo]   completed                          True
[demo]   robot_on_person_collision          16
[demo]   social_work                        206.58753484696697
[demo]   danger_fear_cost                   367.203697261855
[demo] per-behavior metric files: ['metrics_beh_1.csv', ..., 'metrics_beh_6.csv', ...]
[demo] 31 numeric metrics in 33 columns
[demo] RESULT: PASS
[demo] scared agent reaction (AvoidRobot BT node executed): yes
```

The run is deterministic (behavior configuration "default"): repeated runs gave identical numbers.
The collisions and intimate-space intrusions come from the threatening agent standing in front of
the toy robot, which has no real local planner.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robotics-upo__hunav_sim.git
cd robotics-upo__hunav_sim
docker build -t hunav_sim .
docker run --rm -e ROS_DOMAIN_ID=42 hunav_sim
# keep the CSV files:
mkdir -p results && docker run --rm -v "$PWD/results:/results" -e HUNAV_RESULTS_DIR=/results \
    --user "$(id -u):$(id -g)" hunav_sim
```

## Limitations / notes

- The paper's experiments run HuNavSim inside Gazebo with a real navigation stack; here the
  wrapper is a headless 2-D stand-in (`docker/demo/headless_sim.py`) and the robot a toy
  potential-field controller, so no paper numbers are reproduced; the demo checks that the core
  (loader, BT/SFM agent manager, all reactions, evaluator) works end to end. The Gazebo/Webots/Isaac
  wrappers live in other repositories and were not built.
- Upstream quirks found: scared reaction never reported in `behavior.state` (reset by
  `computeForces` inside `avoidRobot`), so its per-behavior metrics do not see it as active;
  `ScaredNav` BT action throws (unregistered `safe_distance` port); the `{GOAL_SEQUENCE}` templates
  wrap `IsRobotVisible` in `RunOnce`, which after the first tick returns SKIPPED and lets the reaction
  start without the robot being visible (the demo BTs avoid this); evaluator default `result_path`
  points into a Gazebo container; stateful BT nodes time reactions with the wall clock, so the
  wrapper must run in real time.
- `surprise_*` metrics are dropped by the evaluator itself because no `/map_server/map` is running.
- `hunav_rviz2_panel` is built but not exercised (GUI); `hunav_behavior_tree_generator` is not built
  (needs `hunav_gazebo_wrapper` and an OpenAI API key).
- CPU only; no GPU path exists or is needed.

## Reviewer note (main session, 2026-12-14)

Downgraded from success to partial. The demo checks that the core works end to end: the scenario loader, the behaviour-tree and Social Force agent manager, the reactions and the evaluator. But it uses a self-written 2-D stand-in for the simulator wrappers (Gazebo, Webots, Isaac Sim), and none of the paper's experiments or numbers were compared. The scared reaction never shows as active in the agent state, because of the upstream `avoidRobot` reset described above, so it is confirmed only from the manager log.
