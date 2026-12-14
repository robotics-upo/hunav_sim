#!/usr/bin/env python3
"""Headless stand-in for a HuNavSim simulator wrapper (replication add-on).

HuNavSim itself is simulator-agnostic: a wrapper (Gazebo, Webots, Isaac Sim)
sends the current state of the human agents and the robot to the
``/compute_agents`` service of ``hunav_agent_manager`` at every step and moves
the agents to the returned state.  This node plays that role without any
physics engine or GUI:

* it reads the agents of a ``hunav_loader`` scenario YAML,
* keeps a 2-D world (a walled room), fills ``closest_obs`` for every agent,
* drives a simple kinematic robot from a start pose to a goal,
* steps the simulation at a fixed rate, publishing ``/clock``,
* starts and stops the recording of ``hunav_evaluator`` and checks the
  metrics CSV it writes.

It ends with ``[demo] RESULT: PASS`` or ``[demo] RESULT: FAIL``.
"""

import csv
import math
import os
import sys
import time

import rclpy
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped
from hunav_msgs.msg import Agent, AgentBehavior, Agents
from hunav_msgs.srv import ComputeAgents, StartEvaluation
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Empty

BEHAVIORS = {
    "Regular": AgentBehavior.BEH_REGULAR,
    "Impassive": AgentBehavior.BEH_IMPASSIVE,
    "Surprised": AgentBehavior.BEH_SURPRISED,
    "Scared": AgentBehavior.BEH_SCARED,
    "Curious": AgentBehavior.BEH_CURIOUS,
    "Threatening": AgentBehavior.BEH_THREATENING,
}
BEH_NAMES = {v: k for k, v in BEHAVIORS.items()}


def yaw_to_quat(pose, yaw):
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def closest_point_on_segment(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return ax + t * dx, ay + t * dy


class HeadlessSim(Node):
    def __init__(self):
        super().__init__("hunav_headless_sim")
        self.scenario = self.declare_parameter("scenario", "").value
        self.result_dir = self.declare_parameter("result_dir", "").value
        self.result_file = self.declare_parameter("result_file", "metrics").value
        self.dt = float(self.declare_parameter("time_step", 0.1).value)
        self.duration = float(self.declare_parameter("max_duration", 70.0).value)
        self.robot_speed = float(self.declare_parameter("robot_speed", 0.6).value)
        start = self.declare_parameter("robot_start", [0.0, -7.0, 1.5708]).value
        goal = self.declare_parameter("robot_goal", [0.0, 7.0]).value
        half = self.declare_parameter("room_half_size", [6.0, 8.0]).value
        self.robot_goal = (goal[0], goal[1])

        hx, hy = half
        corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        # walls of the room plus two small "tables" (square obstacles)
        self.segments = [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
        for cx, cy in ((-2.5, -4.5), (3.0, 4.5)):
            s = 0.4
            sq = [(cx - s, cy - s), (cx + s, cy - s), (cx + s, cy + s), (cx - s, cy + s)]
            self.segments += [(sq[i], sq[(i + 1) % 4]) for i in range(4)]

        self.agents = self.load_agents(self.scenario)
        self.robot = self.make_robot(start)

        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.compute_cli = self.create_client(ComputeAgents, "compute_agents")
        self.start_cli = self.create_client(StartEvaluation, "hunav_start_recording")
        self.stop_cli = self.create_client(Empty, "hunav_stop_recording")

    # ------------------------------------------------------------------ setup
    def load_agents(self, path):
        with open(path, encoding="utf-8") as f:
            params = yaml.safe_load(f)["hunav_loader"]["ros__parameters"]
        agents = []
        for name in params["agents"]:
            p = params[name]
            a = Agent()
            a.id = int(p["id"])
            a.type = Agent.PERSON
            a.skin = int(p.get("skin", 0))
            a.name = name
            a.group_id = int(p.get("group_id", -1))
            a.position.position.x = float(p["init_pose"]["x"])
            a.position.position.y = float(p["init_pose"]["y"])
            a.yaw = float(p["init_pose"]["h"])
            yaw_to_quat(a.position, a.yaw)
            a.desired_velocity = float(p.get("max_vel", 1.0))
            a.radius = float(p.get("radius", 0.4))
            b = p.get("behavior", {})
            a.behavior.type = BEHAVIORS.get(b.get("type", "Regular"), AgentBehavior.BEH_REGULAR)
            a.behavior.state = AgentBehavior.BEH_NO_ACTIVE
            a.behavior.configuration = int(b.get("configuration", 0))
            a.behavior.duration = float(b.get("duration", 40.0))
            a.behavior.once = bool(b.get("once", True))
            a.behavior.vel = float(b.get("vel", 1.0))
            a.behavior.dist = float(b.get("dist", 0.0))
            a.behavior.goal_force_factor = float(b.get("goal_force_factor", 2.0))
            a.behavior.obstacle_force_factor = float(b.get("obstacle_force_factor", 10.0))
            a.behavior.social_force_factor = float(b.get("social_force_factor", 5.0))
            a.behavior.other_force_factor = float(b.get("other_force_factor", 20.0))
            a.cyclic_goals = bool(p.get("cyclic_goals", True))
            a.goal_radius = float(p.get("goal_radius", 0.3))
            # goals are handed to the agents by the SetGoal nodes of their
            # behavior trees (global goal ids), as in the v2.0 wrappers
            agents.append(a)
        self.get_logger().info(f"Loaded {len(agents)} agents from {path}")
        return agents

    def make_robot(self, start):
        r = Agent()
        r.id = 100
        r.type = Agent.ROBOT
        r.name = "robot"
        r.group_id = -1
        r.radius = 0.35
        r.desired_velocity = self.robot_speed
        r.behavior.type = AgentBehavior.BEH_REGULAR
        r.behavior.state = AgentBehavior.BEH_NO_ACTIVE
        r.position.position.x = float(start[0])
        r.position.position.y = float(start[1])
        r.yaw = float(start[2])
        yaw_to_quat(r.position, r.yaw)
        return r

    # ------------------------------------------------------------- world step
    def fill_obstacles(self, a, max_dist=5.0):
        px, py = a.position.position.x, a.position.position.y
        a.closest_obs = []
        for (ax, ay), (bx, by) in self.segments:
            cx, cy = closest_point_on_segment(px, py, ax, ay, bx, by)
            d = math.hypot(cx - px, cy - py)
            if 0.0 < d < max_dist:
                pt = Point(x=cx, y=cy)
                a.closest_obs.append(pt)

    def step_robot(self):
        """Goal attraction plus short-range repulsion from people (a toy local planner)."""
        r = self.robot
        x, y = r.position.position.x, r.position.position.y
        gx, gy = self.robot_goal
        d = math.hypot(gx - x, gy - y)
        if d < 0.2:
            vx = vy = 0.0
        else:
            vx, vy = (gx - x) / d, (gy - y) / d
            for a in self.agents:
                ox, oy = x - a.position.position.x, y - a.position.position.y
                od = math.hypot(ox, oy)
                if 0.0 < od < 1.5:
                    k = (1.5 - od) / 1.5
                    vx += 1.5 * k * ox / od
                    vy += 1.5 * k * oy / od
            n = math.hypot(vx, vy)
            speed = min(self.robot_speed, d)
            vx, vy = (speed * vx / n, speed * vy / n) if n > 1e-6 else (0.0, 0.0)
        new_yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 1e-3 else r.yaw
        w = norm_angle(new_yaw - r.yaw) / self.dt
        r.position.position.x = x + vx * self.dt
        r.position.position.y = y + vy * self.dt
        r.yaw = new_yaw
        yaw_to_quat(r.position, r.yaw)
        r.velocity.linear.x, r.velocity.linear.y = vx, vy
        r.velocity.angular.z = w
        r.linear_vel = math.hypot(vx, vy)
        r.angular_vel = w
        return d

    def call(self, client, request, timeout=10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"service {client.srv_name} timed out")
        return future.result()

    def stamp(self, t):
        s = Time()
        s.sec = int(t)
        s.nanosec = int(round((t - int(t)) * 1e9))
        return s

    # ------------------------------------------------------------------- run
    def run(self):
        for cli in (self.compute_cli, self.start_cli, self.stop_cli):
            if not cli.wait_for_service(timeout_sec=60.0):
                self.get_logger().error(f"service {cli.srv_name} not available")
                return False

        t = 1.0
        init = {a.id: (a.position.position.x, a.position.position.y) for a in self.agents}
        path_len = {a.id: 0.0 for a in self.agents}
        active_steps = {a.id: 0 for a in self.agents}
        min_dist = {a.id: float("inf") for a in self.agents}
        reached = False
        failures = 0

        req_goal = PoseStamped()
        req_goal.header.frame_id = "map"
        req_goal.pose.position.x, req_goal.pose.position.y = self.robot_goal
        req_goal.pose.orientation.w = 1.0
        extra_steps = 0
        steps = int(self.duration / self.dt)
        recording = False
        for k in range(steps):
            tick = time.monotonic()
            self.clock_pub.publish(Clock(clock=self.stamp(t)))
            for a in self.agents:
                self.fill_obstacles(a)
            req = ComputeAgents.Request()
            req.robot = self.robot
            req.current_agents = Agents()
            req.current_agents.header.frame_id = "map"
            req.current_agents.header.stamp = self.stamp(t)
            req.current_agents.agents = self.agents
            try:
                res = self.call(self.compute_cli, req)
            except RuntimeError as e:
                failures += 1
                self.get_logger().error(str(e))
                if failures > 5:
                    return False
                continue
            updated = {a.id: a for a in res.updated_agents.agents}
            for i, a in enumerate(self.agents):
                u = updated.get(a.id)
                if u is None:
                    continue
                path_len[a.id] += math.hypot(u.position.position.x - a.position.position.x,
                                             u.position.position.y - a.position.position.y)
                if u.behavior.state != AgentBehavior.BEH_NO_ACTIVE:
                    active_steps[a.id] += 1
                u.closest_obs = []
                self.agents[i] = u
            if k == 1 and not recording:
                sreq = StartEvaluation.Request()
                sreq.robot_goal = req_goal
                sreq.experiment_tag = "headless_demo"
                sreq.run_id = 0
                recording = bool(self.call(self.start_cli, sreq).success)
                self.get_logger().info(f"hunav_evaluator recording started: {recording}")
            dist_goal = self.step_robot()
            for a in self.agents:
                min_dist[a.id] = min(min_dist[a.id], math.hypot(
                    a.position.position.x - self.robot.position.position.x,
                    a.position.position.y - self.robot.position.position.y))
            if k % int(5.0 / self.dt) == 0:
                self.get_logger().info(
                    f"t={t - 1.0:5.1f}s robot=({self.robot.position.position.x:5.2f},"
                    f"{self.robot.position.position.y:5.2f}) dist_to_goal={dist_goal:5.2f} "
                    + " ".join(f"{a.name}:{BEH_NAMES.get(a.behavior.type, '?')[:4]}/"
                               f"{a.behavior.state}@({a.position.position.x:4.1f},"
                               f"{a.position.position.y:4.1f})" for a in self.agents))
            t += self.dt
            if dist_goal < 0.2:
                reached = True
                # a few more steps so the evaluator sees the final pose
                extra_steps += 1
                if extra_steps > 5:
                    break
            # run in real time: the stateful BT nodes time their reactions
            # with the wall clock
            time.sleep(max(0.0, self.dt - (time.monotonic() - tick)))

        self.call(self.stop_cli, Empty.Request(), timeout=60.0)
        self.get_logger().info("hunav_evaluator recording stopped, metrics computed")

        print("\n[demo] ---- per-agent summary ----", flush=True)
        for a in self.agents:
            x0, y0 = init[a.id]
            print(f"[demo] {a.name:7s} {BEH_NAMES.get(a.behavior.type, '?'):11s} "
                  f"start=({x0:5.2f},{y0:5.2f}) end=({a.position.position.x:5.2f},"
                  f"{a.position.position.y:5.2f}) walked={path_len[a.id]:5.2f} m "
                  f"min_dist_to_robot={min_dist[a.id]:4.2f} m "
                  f"reaction_active_steps={active_steps[a.id]}", flush=True)
        print(f"[demo] robot reached goal: {reached} (sim time {t - 1.0:.1f} s)", flush=True)

        # PASS: robot arrives, every agent moved, and every agent with a
        # surprised/curious/threatening behavior reacted to the robot
        # (AgentBehavior.state != BEH_NO_ACTIVE at some step).  Scared agents
        # are not counted: AgentManager::avoidRobot sets state=1 but the
        # computeForces() call inside it resets it to 0, so the reaction never
        # shows up in the returned state (run_demo.sh checks the manager log).
        reactive = (AgentBehavior.BEH_SURPRISED, AgentBehavior.BEH_CURIOUS,
                    AgentBehavior.BEH_THREATENING)
        reacted = [a.name for a in self.agents
                   if a.behavior.type in reactive and active_steps[a.id] > 0]
        n_reactive = sum(1 for a in self.agents if a.behavior.type in reactive)
        print(f"[demo] agents that reacted to the robot: {len(reacted)}/{n_reactive} {reacted}",
              flush=True)
        ok = reached and all(v > 1.0 for v in path_len.values())
        ok = ok and len(reacted) == n_reactive
        csv_path = os.path.join(self.result_dir, self.result_file + ".csv")
        ok = self.report_metrics(csv_path) and ok
        print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
        return ok

    def report_metrics(self, csv_path):
        if not os.path.isfile(csv_path):
            print(f"[demo] metrics file not found: {csv_path}", flush=True)
            return False
        with open(csv_path, newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        if not rows:
            print("[demo] metrics file is empty", flush=True)
            return False
        row = rows[-1]
        print(f"[demo] ---- hunav_evaluator metrics ({csv_path}) ----", flush=True)
        finite = 0
        for key, value in row.items():
            print(f"[demo]   {key:34s} {value}", flush=True)
            try:
                if math.isfinite(float(value)):
                    finite += 1
            except (TypeError, ValueError):
                pass
        per_beh = sorted(p for p in os.listdir(self.result_dir) if "_beh_" in p)
        print(f"[demo] per-behavior metric files: {per_beh}", flush=True)
        print(f"[demo] {finite} numeric metrics in {len(row)} columns", flush=True)
        return finite >= 10


def main():
    rclpy.init(args=sys.argv)
    node = HeadlessSim()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
