#!/usr/bin/env python3
# Maintainer: gn6ks | email: pguifon@idf.upv.es

import copy
import csv
import math
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from datetime import datetime
from pathlib import Path

import PyKDL
import rclpy
import rclpy.duration
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, WrenchStamped
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    DisplayTrajectory,
    PlanningScene,
    PlanningSceneComponents,
    RobotTrajectory,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

# pymoveit2: stable wrapper around the MoveIt2 API
from pymoveit2 import MoveIt2, MoveIt2State
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from tf_transformations import quaternion_from_euler
from trajectory_msgs.msg import JointTrajectoryPoint

FT_TOPIC_CANDIDATES = [
    "/ft_sensor/wrench",
    "/lbr/ft_sensor/wrench",
]

WINDOW_SIZE = 5

# the pressed surface is the cart screen, i.e. lbr_base_link's own collision box,
# so MoveIt sees the press as self-collision unless these pairs are allowed
CONTACT_SURFACE_LINK = "lbr_base_link"
CONTACT_TOOL_LINKS = ["tool_layer1", "tool_layer2", "tool_layer3"]

# outermost sponge layer: the face of its collision cylinder is what touches the surface
CONTACT_FACE_LINK = "tool_layer3"
# last link rigid to the arm, upstream of the passive sponge layers
FLANGE_LINK = "tool_base"
SPONGE_JOINTS = ["tool_layer1_joint", "tool_layer2_joint", "tool_layer3_joint"]
# touch-off thresholds: summed layer compression (sim) or tared force norm (no layer joints)
CONTACT_COMPRESSION_M = 5e-5
CONTACT_FORCE_N = 0.3
PRECONTACT_GAP_M = 0.005
DATA_DIR = Path(__file__).resolve().parents[1] / "data_demo"
CSV_HEADER = [
    "t_s", "sponge", "phase", "target_penetration_mm", "speed_mm_s",
    "ee_z_mm", "penetration_mm", "comp_layer1_mm", "comp_layer2_mm",
    "comp_layer3_mm", "comp_total_mm", "fx_n", "fy_n", "fz_n", "f_norm_n",
]


class EEF:
    def __init__(
        self,
        EE_end_frame=PyKDL.Frame(),
        x=0,
        y=0,
        z=0,
        ATC_frame=PyKDL.Frame(),
        name="",
        path="",
    ):
        self.EE_end_frame = EE_end_frame
        self.x = x
        self.y = y
        self.z = z
        self.ATC_frame = ATC_frame
        self.name = name
        self.path = path


def all_close(goal, actual, tolerance):
    """compare two lists of joint angles or two poses (PoseStamped or Pose)"""
    if isinstance(goal, list):
        for i in range(len(goal)):
            if abs(actual[i] - goal[i]) > tolerance:
                return False
        return True
    elif isinstance(goal, PoseStamped):
        return all_close(goal.pose, actual.pose, tolerance)
    elif isinstance(goal, Pose):

        def _to_list(p):
            return [
                p.position.x,
                p.position.y,
                p.position.z,
                p.orientation.x,
                p.orientation.y,
                p.orientation.z,
                p.orientation.w,
            ]

        return all_close(_to_list(goal), _to_list(actual), tolerance)
    return True


def ask_speed(default: float = 50.0, max_recommended: float = 300.0) -> float:
    """ask user for a cartesian speed in mm/s, with validation and confirmation for high speeds"""
    while True:
        raw = input(f"Cartesian EEF speed in mm/s [Enter = {default}]: ").strip()
        if raw == "":
            return default
        try:
            speed = float(raw)
        except ValueError:
            print("  -> Non-numeric value. Valid example: 50 or 70.5")
            continue
        if speed <= 0:
            print("  -> Speed must be a positive number.")
            continue
        if speed > max_recommended:
            confirm = (
                input(
                    f"  -> {speed} mm/s is high; MoveIt2 may reject the plan. Continue? [y/N]: "
                )
                .strip()
                .lower()
            )
            if confirm != "s":
                continue
        return speed


class MoveGroupPythonIntefaceControl(Node):
    JOINT_NAMES = [
        "lbr_A1",
        "lbr_A2",
        "lbr_A3",
        "lbr_A4",
        "lbr_A5",
        "lbr_A6",
        "lbr_A7",
    ]
    BASE_LINK = "lbr_link_0"
    EEF_LINK = "lbr_link_ee"
    GROUP_NAME = "arm"

    def __init__(self):
        super().__init__("move_group_control", namespace="/lbr")

        self._cb_group = ReentrantCallbackGroup()
        self._moveit2 = MoveIt2(
            node=self,
            joint_names=self.JOINT_NAMES,
            base_link_name=self.BASE_LINK,
            end_effector_name=self.EEF_LINK,
            group_name=self.GROUP_NAME,
            callback_group=self._cb_group,
        )

        self._get_scene_cli = self.create_client(
            GetPlanningScene, "get_planning_scene", callback_group=self._cb_group
        )
        self._apply_scene_cli = self.create_client(
            ApplyPlanningScene, "apply_planning_scene", callback_group=self._cb_group
        )

        # publisher for RViz2 to visualize planned trajectories
        self._display_traj_pub = self.create_publisher(
            DisplayTrajectory, "display_planned_path", 20
        )

        self._wait_for_moveit_services()

        self.eef_link = self.EEF_LINK

        # cache for joint velocity limits (used in speed control)
        self._vel_limit: dict | None = None

        # ft sensor config
        self._wrench_lock = threading.Lock()
        self._active_ft_topic: str | None = None
        self._ft_sub = None
        self._fx_window: deque = deque(maxlen=WINDOW_SIZE)
        self._fy_window: deque = deque(maxlen=WINDOW_SIZE)
        self._fz_window: deque = deque(maxlen=WINDOW_SIZE)
        self._ft_offset = (0.0, 0.0, 0.0)
        self._tare_samples: list | None = None

        self._robot_description: str | None = None
        self._flange_to_ee: PyKDL.Frame | None = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._sponge_lock = threading.Lock()
        self._sponge_compression: list[float] | None = None
        self.create_subscription(
            JointState,
            "joint_states",
            self._sponge_js_cb,
            10,
            callback_group=self._cb_group,
        )

        self._csv_lock = threading.Lock()
        self._csv_file = None
        self._csv_writer = None
        self._csv_context = {}

        self.get_logger().info("MoveGroupPythonIntefaceControl created.")

    # needs the background executor running: subscriptions only deliver data while spun
    def start(self):
        self._discover_ft_topic()
        if self._active_ft_topic is None:
            self.get_logger().warn("No FT sensor topic found.")
        self.get_logger().info("MoveGroupPythonIntefaceControl ready.")

    def _wait_for_moveit_services(self, timeout: float = 15.0):
        """Wait for MoveIt2 services to be available."""
        from moveit_msgs.srv import GetCartesianPath, GetPositionFK

        deadline = time.time() + timeout
        for srv_type, srv_name in [
            (GetPositionFK, "compute_fk"),
            (GetCartesianPath, "compute_cartesian_path"),
        ]:
            client = self.create_client(srv_type, srv_name)
            self.get_logger().info(f"Waiting for service '{srv_name}'…")
            while time.time() < deadline:
                if client.wait_for_service(timeout_sec=2.0):
                    self.get_logger().info(f"  '{srv_name}' ready.")
                    break
                self.get_logger().info(f"  '{srv_name}' not available yet, retrying…")
            else:
                self.get_logger().warn(
                    f"Service '{srv_name}' not available after {timeout}s."
                )
            self.destroy_client(client)

    def _discover_ft_topic(self, timeout_per_topic: float = 2.0):
        self.get_logger().info("Searching FT sensor topic…")
        for topic in FT_TOPIC_CANDIDATES:
            self.get_logger().info(f"  trying: {topic}")
            found = threading.Event()

            def _cb(msg: WrenchStamped, t=topic, ev=found):
                with self._wrench_lock:
                    self._active_ft_topic = t
                ev.set()

            sub = self.create_subscription(
                WrenchStamped, topic, _cb, 10, callback_group=self._cb_group
            )
            found.wait(timeout=timeout_per_topic)

            if found.is_set():
                self.get_logger().info(f"  -> FT topic active: {topic}")
                self.destroy_subscription(sub)
                self._ft_sub = self.create_subscription(
                    WrenchStamped,
                    topic,
                    self._wrench_cb,
                    10,
                    callback_group=self._cb_group,
                )
                return
            self.destroy_subscription(sub)
        self.get_logger().warn("No FT sensor publishing data.")

    def _wrench_cb(self, msg: WrenchStamped):
        f = msg.wrench.force
        with self._wrench_lock:
            self._fx_window.append(f.x)
            self._fy_window.append(f.y)
            self._fz_window.append(f.z)
            if self._tare_samples is not None:
                self._tare_samples.append((f.x, f.y, f.z))
            ox, oy, oz = self._ft_offset
        self._log_sample(msg, f.x - ox, f.y - oy, f.z - oz)

    def get_force(self) -> tuple[float, float, float]:
        """Window-averaged force with the tare offset removed."""
        with self._wrench_lock:
            if not self._fx_window:
                return 0.0, 0.0, 0.0
            fx = sum(self._fx_window) / len(self._fx_window)
            fy = sum(self._fy_window) / len(self._fy_window)
            fz = sum(self._fz_window) / len(self._fz_window)
            ox, oy, oz = self._ft_offset
        return fx - ox, fy - oy, fz - oz

    # tool weight projects differently on the sensor axes for each orientation,
    # so the tare must be taken in the same orientation as the press, without contact
    def tare_force(self, duration: float = 1.0) -> bool:
        if self._active_ft_topic is None:
            self.get_logger().warn("tare_force: no FT topic available.")
            return False
        with self._wrench_lock:
            self._tare_samples = []
        time.sleep(duration)
        with self._wrench_lock:
            samples, self._tare_samples = self._tare_samples, None
            if not samples:
                self.get_logger().warn("tare_force: no FT samples received.")
                return False
            n = len(samples)
            self._ft_offset = tuple(sum(v[i] for v in samples) / n for i in range(3))
        ox, oy, oz = self._ft_offset
        self.get_logger().info(
            f"FT tared ({n} samples): offset Fx={ox:+.3f} Fy={oy:+.3f} Fz={oz:+.3f} N"
        )
        return True

    def _sponge_js_cb(self, msg: JointState):
        if SPONGE_JOINTS[0] not in msg.name:
            return
        # prismatic layers move negative when compressed
        comp = [-msg.position[msg.name.index(j)] for j in SPONGE_JOINTS]
        with self._sponge_lock:
            self._sponge_compression = comp

    def get_sponge_compression(self) -> list[float] | None:
        """Per-layer compression in metres, or None if the layer joints are not published."""
        with self._sponge_lock:
            return None if self._sponge_compression is None else list(self._sponge_compression)

    def get_ee_z(self) -> float | None:
        """Height in BASE_LINK of the rigid virtual tip (flange TF + uncompressed tool offset)."""
        if self._flange_to_ee is None:
            desc = self._fetch_robot_description()
            if desc is None:
                return None
            self._flange_to_ee = self._chain_frame(ET.fromstring(desc), FLANGE_LINK, self.EEF_LINK)
        try:
            tf = self._tf_buffer.lookup_transform(self.BASE_LINK, FLANGE_LINK, rclpy.time.Time())
        except Exception:
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        flange = PyKDL.Frame(PyKDL.Rotation.Quaternion(r.x, r.y, r.z, r.w), PyKDL.Vector(t.x, t.y, t.z))
        return (flange * self._flange_to_ee).p[2]

    def start_recording(self, sponge_name: str) -> Path:
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        path = DATA_DIR / f"{datetime.now():%Y%m%d_%H%M%S}_{sponge_name}.csv"
        with self._csv_lock:
            self._csv_file = open(path, "w", newline="")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(CSV_HEADER)
            self._csv_context = {"sponge": sponge_name, "phase": "idle", "p": 0.0, "s": 0.0, "z0": None}
        self.get_logger().info(f"Recording to {path}")
        return path

    def set_phase(self, phase: str, penetration: float = 0.0, speed: float = 0.0, z0=None):
        with self._csv_lock:
            self._csv_context.update(phase=phase, p=penetration, s=speed)
            if z0 is not None:
                self._csv_context["z0"] = z0

    def stop_recording(self):
        with self._csv_lock:
            if self._csv_file is not None:
                self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None

    def _log_sample(self, msg: WrenchStamped, fx: float, fy: float, fz: float):
        with self._csv_lock:
            if self._csv_writer is None:
                return
            ctx = dict(self._csv_context)
        ee_z = self.get_ee_z()
        comp = self.get_sponge_compression()
        pen = (ctx["z0"] - ee_z) * 1000 if (ee_z is not None and ctx["z0"] is not None) else ""
        row = [
            f"{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9:.4f}",
            ctx["sponge"], ctx["phase"], f"{ctx['p'] * 1000:.3f}", f"{ctx['s']:.2f}",
            "" if ee_z is None else f"{ee_z * 1000:.4f}",
            "" if pen == "" else f"{pen:.4f}",
            *(["", "", ""] if comp is None else [f"{c * 1000:.4f}" for c in comp]),
            "" if comp is None else f"{sum(comp) * 1000:.4f}",
            f"{fx:.4f}", f"{fy:.4f}", f"{fz:.4f}", f"{math.sqrt(fx**2 + fy**2 + fz**2):.4f}",
        ]
        with self._csv_lock:
            if self._csv_writer is not None:
                self._csv_writer.writerow(row)

    def reset_force(self, settle_time: float = 0.3) -> bool:
        if self._active_ft_topic is None:
            self.get_logger().warn("reset_force: no FT topic available.")
            return False
        with self._wrench_lock:
            self._fx_window.clear()
            self._fy_window.clear()
            self._fz_window.clear()
        time.sleep(max(settle_time, 0.05))
        with self._wrench_lock:
            filled = len(self._fx_window) >= self._fx_window.maxlen
        if not filled:
            self.get_logger().warn(
                f"reset_force: window not filled after {settle_time:.2f}s"
            )
        return filled

    def _call_service(self, client, request, timeout_sec: float = 3.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error(f"Service '{client.srv_name}' not available.")
            return None
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout_sec):
            self.get_logger().error(f"Service '{client.srv_name}' timed out.")
            return None
        return future.result()

    def set_contact_allowed(self, allow: bool) -> bool:
        """Allow/forbid collisions between the sponge layers and the pressed surface."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = self._call_service(self._get_scene_cli, req)
        if res is None:
            return False
        acm = res.scene.allowed_collision_matrix

        def _index(name: str) -> int:
            if name not in acm.entry_names:
                acm.entry_names.append(name)
                for entry in acm.entry_values:
                    entry.enabled.append(False)
                acm.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(acm.entry_names))
                )
            return acm.entry_names.index(name)

        i = _index(CONTACT_SURFACE_LINK)
        for link in CONTACT_TOOL_LINKS:
            j = _index(link)
            acm.entry_values[i].enabled[j] = allow
            acm.entry_values[j].enabled[i] = allow

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.allowed_collision_matrix = acm
        apply_res = self._call_service(
            self._apply_scene_cli, ApplyPlanningScene.Request(scene=scene)
        )
        ok = apply_res is not None and apply_res.success
        state = "allowed" if allow else "forbidden"
        if ok:
            self.get_logger().info(f"Sponge-surface contact {state} in MoveIt.")
        else:
            self.get_logger().error(f"Could not set sponge-surface contact {state}.")
        return ok

    def wait_for_joint_state(self, timeout_sec: float = 10.0) -> bool:
        """Wait for a joint state message on /joint_states."""
        return self._moveit2.wait_for_joint_state(timeout_sec=timeout_sec)

    # lbr_link_ee hangs from the passive sponge layers and KDL treats them as IK variables,
    # so planning from a compressed state "unloads" by stretching the layers instead of moving
    # the arm; plan and do FK with the layers at rest, i.e. a virtual tip rigid to the flange
    def _rigid_tool_state(self) -> JointState | None:
        js = self._moveit2.joint_state
        if js is None:
            self.wait_for_joint_state(timeout_sec=2.0)
            js = self._moveit2.joint_state
        if js is None:
            return None
        rigid = copy.deepcopy(js)
        rigid.position = [0.0 if n in SPONGE_JOINTS else v for n, v in zip(js.name, js.position)]
        return rigid

    def _get_current_eef_pose(self) -> Pose:
        """returns the current pose of the (rigid, virtual) end effector as a geometry_msgs/Pose"""
        js = self._rigid_tool_state()
        if js is None:
            self.get_logger().error("No joint_state available.")
            return Pose()
        # compute_fk espera JointState; si se omite usa el estado actual
        fk_result = self._moveit2.compute_fk(joint_state=js)
        if fk_result is None:
            self.get_logger().error("FK failed for current state.")
            return Pose()
        return fk_result.pose

    def go_to_joint_state(self):
        """Move the robot to a predefined joint configuration."""
        joint_goal = [
            90.0 * math.pi / 180.0,
            0.0 * math.pi / 180.0,
            0.0 * math.pi / 180.0,
            -90.0 * math.pi / 180.0,
            0.0 * math.pi / 180.0,
            90.0 * math.pi / 180.0,
            0.0,
        ]
        self._moveit2.move_to_configuration(joint_goal)
        return self._moveit2.wait_until_executed()

    def go_to_pose(self, pose: Pose) -> bool:
        """Plan and execute a cartesian movement without speed control."""
        try:
            self._moveit2.move_to_pose(
                position=[pose.position.x, pose.position.y, pose.position.z],
                quat_xyzw=[
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ],
            )
            ok = self._moveit2.wait_until_executed()
        except Exception as exc:
            self.get_logger().error(f"go_to_pose failed: {exc!r}")
            return False
        return ok

    def _plan_and_execute(self, trajectory, success: bool = True) -> bool:
        """publish the plan to RViz2 and execute it via pymoveit2.execute()."""
        if trajectory is None:
            self.get_logger().error("Null trajectory — cannot execute.")
            return False

        # publish to RViz2
        try:
            display_traj = DisplayTrajectory()
            display_traj.trajectory.append(trajectory)
            self._display_traj_pub.publish(display_traj)
            self.get_logger().info("Plan published to RViz2.")
        except Exception as exc:
            self.get_logger().warn(f"Could not publish to RViz: {exc}")

        if not success:
            self.get_logger().warn("Speed calculation had warnings; executing anyway.")

        # pymoveit2.execute() administrate FollowJointTrajectory internally, so we don't need to handle the action client directly.
        try:
            jt = (
                trajectory.joint_trajectory
                if hasattr(trajectory, "joint_trajectory")
                else trajectory
            )
            # execute()/wait_until_executed() report failure via their return value, not exceptions
            if not self._moveit2.execute(jt) or not self._moveit2.wait_until_executed():
                self.get_logger().error(
                    f"Execution failed: {self._moveit2.last_failure() or 'unknown reason'}"
                )
                return False
            self.get_logger().info("Trajectory executed successfully.")
            return True
        except Exception as exc:
            self.get_logger().error(f"Execution error: {exc!r}")
            return False

    def follow_trajectory_speed(
        self, waypoints, speeds, ang_speeds=None, accel=100.0
    ) -> bool:
        """Execute a multi-segment trajectory with speed control."""
        if ang_speeds is None:
            ang_speeds = []
        try:
            trajectory, success = self.compute_cartesian_path_velocity_control(
                waypoints, speeds, EE_ang_speed=ang_speeds, max_linear_accel=accel
            )
        except Exception as exc:
            self.get_logger().error(f"Error planning multi-section trajectory: {exc!r}")
            return False

        if trajectory is None:
            self.get_logger().error("Could not plan multi-section trajectory.")
            return False

        executed = self._plan_and_execute(trajectory, success)
        time.sleep(0.5)
        return executed

    def plan_pose_speed(self, pose: Pose, speed=10.0, ang_speed=None, accel=100.0, rigid_tool=True):
        """Plan a cartesian move at a given speed (mm/s); returns (trajectory, success)."""
        if ang_speed is None:
            ang_speed = []
        try:
            current_pose = self._get_current_eef_pose()
            waypoints = [[copy.deepcopy(current_pose), copy.deepcopy(pose)]]
            trajectory, success = self.compute_cartesian_path_velocity_control(
                waypoints, [speed], EE_ang_speed=ang_speed, max_linear_accel=accel,
                rigid_tool=rigid_tool,
            )
        except Exception as exc:
            self.get_logger().error(f"Error planning at {speed} mm/s: {exc!r}")
            return None, False
        if trajectory is None:
            self.get_logger().error(f"Could not plan move at {speed} mm/s.")
        return trajectory, success

    def go_to_pose_speed(
        self, pose: Pose, speed=10.0, ang_speed=None, accel=100.0, rigid_tool=True
    ) -> bool:
        """Execute a cartesian movement at a given speed (mm/s)."""
        trajectory, success = self.plan_pose_speed(pose, speed, ang_speed, accel, rigid_tool)
        if trajectory is None:
            return False

        if not success:
            self.get_logger().warn(
                f"Plan at {speed} mm/s has warnings; executing anyway."
            )

        executed = self._plan_and_execute(trajectory, success)
        time.sleep(0.5)
        return executed

    # upward cartesian plans are unreliable (IK compresses the layers instead of lifting the arm),
    # so every retreat replays the matching downward trajectory backwards: exact same path and
    # velocity profile, which also keeps loading and unloading symmetric
    @staticmethod
    def reverse_trajectory(trajectory: RobotTrajectory) -> RobotTrajectory:
        jt = trajectory.joint_trajectory
        total = jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9
        rev = RobotTrajectory()
        rev.joint_trajectory.header = jt.header
        rev.joint_trajectory.joint_names = list(jt.joint_names)
        for pt in reversed(jt.points):
            t = total - (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)
            new = JointTrajectoryPoint()
            new.positions = list(pt.positions)
            new.velocities = [-v for v in pt.velocities]
            new.accelerations = list(pt.accelerations)
            new.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)) % 1_000_000_000)
            rev.joint_trajectory.points.append(new)
        return rev

    def current_arm_joints(self) -> list[float] | None:
        js = self._moveit2.joint_state
        if js is None:
            return None
        return [js.position[js.name.index(n)] for n in self.JOINT_NAMES]

    def move_arm_joints(self, target: list[float], duration: float) -> bool:
        """Straight joint-space move over a fixed duration (for short, collision-free hops)."""
        start = self.current_arm_joints()
        if start is None:
            return False
        rt = RobotTrajectory()
        rt.joint_trajectory.joint_names = list(self.JOINT_NAMES)
        n = max(2, int(duration * 50))
        for k in range(n + 1):
            # smoothstep so the move starts and ends at rest
            u = k / n
            w = u * u * (3 - 2 * u)
            pt = JointTrajectoryPoint()
            pt.positions = [a + (b - a) * w for a, b in zip(start, target)]
            t = duration * u
            pt.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)) % 1_000_000_000)
            rt.joint_trajectory.points.append(pt)
        return self._plan_and_execute(rt)

    def _contact_detected(self) -> bool:
        comp = self.get_sponge_compression()
        if comp is not None:
            return sum(comp) > CONTACT_COMPRESSION_M
        fx, fy, fz = self.get_force()
        return math.sqrt(fx**2 + fy**2 + fz**2) > CONTACT_FORCE_N

    # touch-off: descend slowly and stop at the first compression/force reading, so z0 comes
    # from the actual contact instead of only from geometry; layer compression is added back
    # to undo the overshoot between contact and stop
    def detect_contact(self, pose_end: Pose, speed: float = 2.0) -> float | None:
        start_joints = self.current_arm_joints()
        trajectory, _ = self.plan_pose_speed(pose_end, speed, accel=50.0)
        if trajectory is None or start_joints is None:
            return None
        jt = trajectory.joint_trajectory
        if not self._moveit2.execute(jt):
            self.get_logger().error("detect_contact: execution was not accepted.")
            return None
        contact = False
        seen_active = False
        deadline = time.time() + 5.0 + jt.points[-1].time_from_start.sec
        while time.time() < deadline:
            if self._contact_detected():
                contact = True
                self._moveit2.cancel_execution()
                break
            if self._moveit2.query_state() != MoveIt2State.IDLE:
                seen_active = True
            elif seen_active:
                break
            time.sleep(0.002)
        self._moveit2.wait_until_executed(timeout_sec=5.0)
        time.sleep(0.5)
        ee_z = self.get_ee_z()
        comp = self.get_sponge_compression()
        if not self.move_arm_joints(start_joints, duration=3.0):
            self.get_logger().error("detect_contact: could not return to the probing start.")
            return None
        if not contact:
            self.get_logger().error("detect_contact: no contact within the probing range.")
            return None
        if ee_z is None:
            self.get_logger().error("detect_contact: no TF for the end effector.")
            return None
        z_contact = ee_z + (sum(comp) if comp is not None else 0.0)
        self.get_logger().info(
            f"Contact detected: ee z={ee_z:.4f} m, compression="
            f"{'n/a' if comp is None else f'{sum(comp) * 1000:.3f} mm'} -> z0={z_contact:.4f} m"
        )
        return z_contact

    def frame_to_pose(self, frame: PyKDL.Frame) -> Pose:
        pose = Pose()
        pose.position.x = frame.p[0]
        pose.position.y = frame.p[1]
        pose.position.z = frame.p[2]
        ang = frame.M.GetQuaternion()
        pose.orientation.x = ang[0]
        pose.orientation.y = ang[1]
        pose.orientation.z = ang[2]
        pose.orientation.w = ang[3]
        return pose

    @staticmethod
    def _pose_to_mm(pose: Pose) -> Pose:
        p = copy.deepcopy(pose)
        p.position.x *= 1000
        p.position.y *= 1000
        p.position.z *= 1000
        return p

    def pose_to_frame(self, pose: Pose) -> PyKDL.Frame:
        frame = PyKDL.Frame()
        frame.p = PyKDL.Vector(pose.position.x, pose.position.y, pose.position.z)
        frame.M = PyKDL.Rotation.Quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        return frame

    def get_transpose_rot(self, rot: PyKDL.Rotation) -> PyKDL.Rotation:
        return PyKDL.Rotation(
            rot[0, 0],
            rot[1, 0],
            rot[2, 0],
            rot[0, 1],
            rot[1, 1],
            rot[2, 1],
            rot[0, 2],
            rot[1, 2],
            rot[2, 2],
        )

    def get_inverse_frame(self, frame: PyKDL.Frame) -> PyKDL.Frame:
        inv = PyKDL.Frame()
        M, p = frame.M, frame.p
        x = -(p[0] * M[0, 0] + p[1] * M[1, 0] + p[2] * M[2, 0])
        y = -(p[0] * M[0, 1] + p[1] * M[1, 1] + p[2] * M[2, 1])
        z = -(p[0] * M[0, 2] + p[1] * M[1, 2] + p[2] * M[2, 2])
        inv.p = PyKDL.Vector(x, y, z)
        inv.M = self.get_transpose_rot(M)
        return inv

    def compute_distance(self, pose1: Pose, pose2: Pose) -> float:
        return math.sqrt(
            (pose1.position.x - pose2.position.x) ** 2
            + (pose1.position.y - pose2.position.y) ** 2
            + (pose1.position.z - pose2.position.z) ** 2
        )

    def compute_angle_distance(self, pose1: Pose, pose2: Pose) -> float:
        f1 = self.pose_to_frame(pose1)
        f2 = self.pose_to_frame(pose2)
        return abs((f1.Inverse() * f2).M.GetRotAngle()[0])

    def compute_lin_or_ang_distance(
        self, pose1: Pose, pose2: Pose, linear=True
    ) -> float:
        if linear:
            return self.compute_distance(pose1, pose2)
        return self.compute_angle_distance(pose1, pose2)

    def get_shifted_pose(self, origin_pose: Pose, shift: list) -> Pose:
        tf_origin = self.pose_to_frame(origin_pose)
        tf_shift = PyKDL.Frame()
        tf_shift.p = PyKDL.Vector(shift[0], shift[1], shift[2])
        tf_shift.M.DoRotX(shift[3])
        tf_shift.M.DoRotY(shift[4])
        tf_shift.M.DoRotZ(shift[5])
        return self.frame_to_pose(tf_origin * tf_shift)

    def degree_difference(self, R1: PyKDL.Rotation, R2: PyKDL.Rotation):
        R_1_2 = self.get_transpose_rot(R1) * R2
        rad_dif = R_1_2.GetRPY()
        deg_dif = [r * (180.0 / math.pi) for r in rad_dif]
        return deg_dif, rad_dif

    def interpolate_trajectory(
        self, initial_pose, final_pose, step_pos_min, step_deg_min, n_points_max
    ):
        waypoints = []
        if initial_pose == final_pose:
            self.get_logger().warn("Cannot interpolate: same pose.")
            return False, waypoints

        step_pos_min = float(step_pos_min)
        step_deg_min = float(step_deg_min)
        pos_dif = self.compute_distance(initial_pose, final_pose)
        deg_dif, rad_dif = self.degree_difference(
            self.pose_to_frame(initial_pose).M,
            self.pose_to_frame(final_pose).M,
        )
        n_points = n_points_max
        candidates = [
            pos_dif / step_pos_min,
            abs(deg_dif[0]) / step_deg_min,
            abs(deg_dif[1]) / step_deg_min,
            abs(deg_dif[2]) / step_deg_min,
        ]
        if max(candidates) < 20:
            n_points = int(max(candidates))

        waypoints.append(initial_pose)
        for point in range(n_points):
            if point > 0:
                frac = float(point) / float(n_points)
                x = (
                    initial_pose.position.x
                    + (final_pose.position.x - initial_pose.position.x) * frac
                )
                y = (
                    initial_pose.position.y
                    + (final_pose.position.y - initial_pose.position.y) * frac
                )
                z = (
                    initial_pose.position.z
                    + (final_pose.position.z - initial_pose.position.z) * frac
                )
                rotation = self.pose_to_frame(initial_pose).M
                rotation.DoRotX(rad_dif[0] * frac)
                rotation.DoRotY(rad_dif[1] * frac)
                rotation.DoRotZ(rad_dif[2] * frac)
                new_frame = PyKDL.Frame()
                new_frame.p = PyKDL.Vector(x, y, z)
                new_frame.M = rotation
                waypoints.append(self.frame_to_pose(new_frame))
        waypoints.append(final_pose)
        return True, waypoints

    def adjust_plan_speed(
        self,
        traj_poses,
        EE_speed_aux,
        v_change,
        traj_mov,
        max_accel,
        all_plans,
        linear=True,
    ):
        thres = 0.05
        if not linear:
            thres *= 0.7 * (math.pi / 180)

        n_joints = len(all_plans[0].joint_trajectory.points[0].positions)
        zero_Jvel = [0.0] * n_joints
        corrected_traj = [
            {
                "pose": traj_poses[0][0],
                "state": all_plans[0].joint_trajectory.points[0].positions,
                "EE_speed": 0,
                "EE_accel": 0,
                "time": 0,
                "Jspeed": copy.deepcopy(zero_Jvel),
                "Jaccel": copy.deepcopy(zero_Jvel),
            }
        ]

        success = True
        i = 0
        s_i = 1
        v_chg_i = 0
        init_speed_change = False
        final_speed_change = False
        speed_diff = 0.0
        trans_accel = 0.0

        for plan_poses in traj_poses:
            if traj_mov[i] < thres:
                j = -1
                for pose in plan_poses:
                    j += 1
                    if pose == corrected_traj[-1]["pose"]:
                        continue
                    corrected_traj.append(
                        {
                            "pose": pose,
                            "state": all_plans[i].joint_trajectory.points[j].positions,
                            "EE_speed": 0,
                            "EE_accel": 0,
                            "time": corrected_traj[-1]["time"],
                            "Jspeed": copy.deepcopy(zero_Jvel),
                            "Jaccel": copy.deepcopy(zero_Jvel),
                        }
                    )
                i += 1
                s_i += 1
                continue

            init_speed_change = EE_speed_aux[s_i] > EE_speed_aux[s_i - 1]
            final_speed_change = EE_speed_aux[s_i] > EE_speed_aux[s_i + 1]
            j = -1
            x_plan = 0
            init_transition_indexes = []
            first_final = True

            for pose in plan_poses:
                j += 1
                if pose == corrected_traj[-1]["pose"]:
                    continue

                if (
                    self.compute_lin_or_ang_distance(
                        pose, corrected_traj[-1]["pose"], linear
                    )
                    < thres
                    and not init_speed_change
                ):
                    corrected_traj.append(
                        {
                            "pose": corrected_traj[-1]["pose"],
                            "state": all_plans[i].joint_trajectory.points[j].positions,
                            "EE_speed": 0,
                            "EE_accel": 0,
                            "time": corrected_traj[-1]["time"],
                            "Jspeed": copy.deepcopy(zero_Jvel),
                            "Jaccel": copy.deepcopy(zero_Jvel),
                        }
                    )
                    continue

                # acceleration at the start of the segment
                if init_speed_change:
                    if final_speed_change:
                        if (
                            v_change[v_chg_i]["x_min_req"]
                            + v_change[v_chg_i + 1]["x_min_req"]
                        ) > traj_mov[i]:
                            t2 = (
                                -2 * EE_speed_aux[s_i + 1]
                                + math.sqrt(
                                    2
                                    * (
                                        EE_speed_aux[s_i + 1] ** 2
                                        + EE_speed_aux[s_i - 1] ** 2
                                        + 2 * max_accel * traj_mov[i]
                                    )
                                )
                            ) / (2 * max_accel)
                            v_change[v_chg_i + 1]["x_min_req"] = (
                                EE_speed_aux[s_i + 1] + max_accel * t2
                            ) * t2 - 0.5 * max_accel * t2**2
                            v_change[v_chg_i]["x_min_req"] = (
                                traj_mov[i] - v_change[v_chg_i + 1]["x_min_req"]
                            )

                    x_plan += self.compute_lin_or_ang_distance(
                        pose, corrected_traj[-1]["pose"], linear
                    )
                    corrected_traj.append(
                        {
                            "pose": pose,
                            "state": all_plans[i].joint_trajectory.points[j].positions,
                            "EE_speed": 0,
                            "EE_accel": 0,
                            "time": 0,
                            "Jspeed": copy.deepcopy(zero_Jvel),
                            "Jaccel": copy.deepcopy(zero_Jvel),
                        }
                    )
                    init_transition_indexes.append(len(corrected_traj) - 1)

                    next_dist = self.compute_lin_or_ang_distance(
                        pose, plan_poses[min(j + 1, len(plan_poses) - 1)], linear
                    )
                    if (x_plan + next_dist) > v_change[v_chg_i]["x_min_req"] or (
                        traj_mov[i] < v_change[v_chg_i]["x_min_req"]
                        and j >= len(plan_poses) - 1
                    ):
                        speed_diff = EE_speed_aux[s_i] - EE_speed_aux[s_i - 1]
                        trans_accel = min(
                            (2 * speed_diff * EE_speed_aux[s_i - 1] + speed_diff**2)
                            / (2 * x_plan),
                            max_accel,
                        )
                        for index in init_transition_indexes:
                            corrected_traj[index]["EE_accel"] = trans_accel
                            tA = trans_accel / 2
                            tB = corrected_traj[index - 1]["EE_speed"]
                            tC = -self.compute_lin_or_ang_distance(
                                corrected_traj[index]["pose"],
                                corrected_traj[index - 1]["pose"],
                                linear,
                            )
                            disc = tB**2 - 4 * tA * tC
                            new_time_1 = (-tB + math.sqrt(disc)) / (2 * tA)
                            new_time_2 = (-tB - math.sqrt(disc)) / (2 * tA)
                            if new_time_1 < 0 and new_time_2 < 0:
                                new_time = 0
                                success = False
                            elif new_time_1 < 0:
                                new_time = new_time_2
                            elif new_time_2 < 0:
                                new_time = new_time_1
                            elif new_time_1 < new_time_2:
                                new_time = new_time_1
                            else:
                                new_time = new_time_2
                            corrected_traj[index]["time"] = (
                                corrected_traj[index - 1]["time"] + new_time
                            )
                            corrected_traj[index]["EE_speed"] = (
                                corrected_traj[index - 1]["EE_speed"]
                                + trans_accel * new_time
                            )
                        corrected_traj[-1]["EE_accel"] = 0
                        corrected_traj[init_transition_indexes[0] - 1]["EE_accel"] = (
                            trans_accel
                        )
                        v_chg_i += 1
                        init_speed_change = False

                # deceleration at the end of the segment
                elif final_speed_change:
                    x_plan += self.compute_lin_or_ang_distance(
                        pose, corrected_traj[-1]["pose"], linear
                    )
                    x_left = traj_mov[i] - x_plan

                    if x_left < v_change[v_chg_i]["x_min_req"]:
                        if first_final:
                            x_trans = x_left + self.compute_lin_or_ang_distance(
                                pose, corrected_traj[-1]["pose"], linear
                            )
                            speed_diff = (
                                EE_speed_aux[s_i + 1] - corrected_traj[-1]["EE_speed"]
                            )
                            ta1 = (
                                2 * speed_diff * EE_speed_aux[s_i] + speed_diff**2
                            ) / (2 * x_trans)
                            ta2 = -max_accel
                            trans_accel = ta2 if abs(ta1) > abs(ta2) else ta1
                            first_final = False
                            corrected_traj[-1]["EE_accel"] = trans_accel

                        if speed_diff == 0:
                            corrected_traj.append(
                                {
                                    "pose": pose,
                                    "state": all_plans[i]
                                    .joint_trajectory.points[j]
                                    .positions,
                                    "EE_speed": 0,
                                    "EE_accel": 0,
                                    "time": corrected_traj[-1]["time"],
                                    "Jspeed": copy.deepcopy(zero_Jvel),
                                    "Jaccel": copy.deepcopy(zero_Jvel),
                                }
                            )
                            continue

                        tA = trans_accel / 2
                        tB = corrected_traj[-1]["EE_speed"]
                        tC = -self.compute_lin_or_ang_distance(
                            pose, corrected_traj[-1]["pose"], linear
                        )
                        disc = tB**2 - 4 * tA * tC
                        if disc <= 0:
                            new_time = (-tB) / (2 * tA)
                        else:
                            new_time_1 = (-tB + math.sqrt(disc)) / (2 * tA)
                            new_time_2 = (-tB - math.sqrt(disc)) / (2 * tA)
                            if new_time_1 < 0 and new_time_2 < 0:
                                new_time = 0
                                success = False
                            elif new_time_1 < 0:
                                new_time = new_time_2
                            elif new_time_2 < 0:
                                new_time = new_time_1
                            elif new_time_1 < new_time_2:
                                new_time = new_time_1
                            else:
                                new_time = new_time_2

                        new_total_time = corrected_traj[-1]["time"] + new_time
                        new_speed = (
                            corrected_traj[-1]["EE_speed"] + trans_accel * new_time
                        )
                        corrected_traj.append(
                            {
                                "pose": pose,
                                "state": all_plans[i]
                                .joint_trajectory.points[j]
                                .positions,
                                "EE_speed": new_speed,
                                "EE_accel": trans_accel,
                                "time": new_total_time,
                                "Jspeed": copy.deepcopy(zero_Jvel),
                                "Jaccel": copy.deepcopy(zero_Jvel),
                            }
                        )
                        if (linear and x_left < 0.1) or (
                            not linear and x_left < 0.07 * (math.pi / 180)
                        ):
                            corrected_traj[-1]["EE_accel"] = 0
                            v_chg_i += 1
                            final_speed_change = False
                    else:
                        corrected_traj.append(
                            {
                                "pose": pose,
                                "state": all_plans[i]
                                .joint_trajectory.points[j]
                                .positions,
                                "EE_speed": EE_speed_aux[s_i],
                                "EE_accel": 0,
                                "time": corrected_traj[-1]["time"]
                                + self.compute_lin_or_ang_distance(
                                    pose, corrected_traj[-1]["pose"], linear
                                )
                                / EE_speed_aux[s_i],
                                "Jspeed": copy.deepcopy(zero_Jvel),
                                "Jaccel": copy.deepcopy(zero_Jvel),
                            }
                        )

                else:
                    corrected_traj.append(
                        {
                            "pose": pose,
                            "state": all_plans[i].joint_trajectory.points[j].positions,
                            "EE_speed": EE_speed_aux[s_i],
                            "EE_accel": 0,
                            "time": corrected_traj[-1]["time"]
                            + self.compute_lin_or_ang_distance(
                                pose, corrected_traj[-1]["pose"], linear
                            )
                            / EE_speed_aux[s_i],
                            "Jspeed": copy.deepcopy(zero_Jvel),
                            "Jaccel": copy.deepcopy(zero_Jvel),
                        }
                    )

            i += 1
            s_i += 1

        return corrected_traj, success

    def compute_cartesian_path_velocity_control(
        self,
        waypoints_list: list,
        EE_speed: list,
        EE_ang_speed: list = None,
        max_linear_accel: float = 200.0,
        max_ang_accel: float = 140.0,
        extra_info: bool = False,
        step: float = 0.002,
        min_fraction: float = 0.999,
        rigid_tool: bool = True,
    ):
        """
        Planifies a multi-segment cartesian path with EEF speed control.

        Uses pymoveit2.plan(cartesian=True) for the segments and
        pymoveit2.compute_fk() for forward kinematics.
        """
        if EE_ang_speed is None:
            EE_ang_speed = []
        success = True

        # angular speed is 70% of linear speed if not specified
        if not EE_ang_speed:
            EE_ang_speed = [s * 0.7 for s in EE_speed]

        # convertion to rad
        EE_ang_speed = [a * (math.pi / 180) for a in EE_ang_speed]
        max_ang_accel *= math.pi / 180

        # velocity profiles with nul acceleration on extremes
        EE_speed_aux = [0] + list(EE_speed) + [0]
        EE_ang_speed_aux = [0] + list(EE_ang_speed) + [0]
        v_change = []
        v_change_ang = []

        for i in range(len(EE_speed_aux) - 1):
            a_lin = max_linear_accel * (
                -1 if EE_speed_aux[i] > EE_speed_aux[i + 1] else 1
            )
            a_ang = max_ang_accel * (
                -1 if EE_ang_speed_aux[i] > EE_ang_speed_aux[i + 1] else 1
            )
            t_lin = (EE_speed_aux[i + 1] - EE_speed_aux[i]) / a_lin
            t_ang = (EE_ang_speed_aux[i + 1] - EE_ang_speed_aux[i]) / a_ang
            v_change.append(
                {
                    "t_req": t_lin,
                    "x_min_req": EE_speed_aux[i] * t_lin + (a_lin * t_lin**2) / 2,
                }
            )
            v_change_ang.append(
                {
                    "t_req": t_ang,
                    "x_min_req": EE_ang_speed_aux[i] * t_ang + (a_ang * t_ang**2) / 2,
                }
            )

        # planification cartesian moves with pymoveit2.plan(cartesian=True) ──
        all_plans = []
        joint_names = None

        current_js = self._rigid_tool_state()
        if current_js is None:
            self.get_logger().error("No joint_state available for planning.")
            return None, False

        for traj in waypoints_list:
            # last point is the target, others are intermediate waypoints
            target = traj[-1]
            try:
                trajectory = self._moveit2.plan(
                    position=[target.position.x, target.position.y, target.position.z],
                    quat_xyzw=[
                        target.orientation.x,
                        target.orientation.y,
                        target.orientation.z,
                        target.orientation.w,
                    ],
                    start_joint_state=current_js,
                    cartesian=True,
                    cartesian_max_step=step,
                    # reject truncated paths instead of silently stopping short of the target
                    cartesian_fraction_threshold=min_fraction,
                )
            except Exception as exc:
                self.get_logger().error(f"Cartesian planning failed: {exc!r}")
                return None, False

            if trajectory is None:
                self.get_logger().error(
                    f"Cartesian plan returned None: {self._moveit2.last_failure()}"
                )
                return None, False

            # the controller ignores passive joints, so a plan that moves them would not reach the target
            layer_idx = [i for i, n in enumerate(trajectory.joint_names) if n in SPONGE_JOINTS]
            layer_motion = max((abs(pt.positions[i]) for pt in trajectory.points for i in layer_idx), default=0.0)
            if layer_motion > 1e-6:
                if rigid_tool:
                    self.get_logger().error("Cartesian plan moves the passive sponge joints; rejected.")
                    return None, False
                self.get_logger().warn(
                    f"Free-space plan moves passive sponge joints ({layer_motion * 1000:.2f} mm); "
                    "target accuracy reduced by that amount."
                )

            # pymoveit2.plan() returns JointTrajectory; wrap in RobotTrajectory
            rt = RobotTrajectory()
            rt.joint_trajectory = trajectory
            all_plans.append(rt)

            if joint_names is None:
                joint_names = list(trajectory.joint_names)

        self._moveit2.clear_goal_constraints()

        # FK for each waypoint with pymoveit2.compute_fk()
        traj_poses = []
        traj_mov_position = []
        traj_mov_angle = []

        for plan in all_plans:
            plan_poses = []
            traj_mov_i_pos = 0.0
            traj_mov_i_ang = 0.0

            for joint_state_pt in plan.joint_trajectory.points:
                js_msg = JointState()
                js_msg.name = list(joint_names) if joint_names else self.JOINT_NAMES
                js_msg.position = list(joint_state_pt.positions)
                fk_result = self._moveit2.compute_fk(joint_state=js_msg)
                if fk_result is None:
                    self.get_logger().error("FK failed at a trajectory waypoint.")
                    return None, False
                pose_m = fk_result.pose

                pose_mm = copy.deepcopy(pose_m)
                pose_mm.position.x *= 1000
                pose_mm.position.y *= 1000
                pose_mm.position.z *= 1000
                plan_poses.append(pose_mm)

                if len(plan_poses) > 1:
                    traj_mov_i_pos += self.compute_distance(
                        plan_poses[-2], plan_poses[-1]
                    )
                    traj_mov_i_ang += self.compute_angle_distance(
                        plan_poses[-2], plan_poses[-1]
                    )

            traj_poses.append(plan_poses)
            traj_mov_position.append(traj_mov_i_pos)
            traj_mov_angle.append(traj_mov_i_ang)

        # articulations limits for velocity (from URDF, under estimation)
        if self._vel_limit is None:
            self._vel_limit = self._load_vel_limits(
                joint_names if joint_names else self.JOINT_NAMES
            )
        vel_limit = self._vel_limit

        # adjust speed of each segment according to the desired EE speed and acceleration limits
        corrected_traj, success_lin = self.adjust_plan_speed(
            traj_poses,
            EE_speed_aux,
            v_change,
            traj_mov_position,
            max_linear_accel,
            all_plans,
            linear=True,
        )
        corrected_traj_ang, success_ang = self.adjust_plan_speed(
            traj_poses,
            EE_ang_speed_aux,
            v_change_ang,
            traj_mov_angle,
            max_ang_accel,
            all_plans,
            linear=False,
        )
        if not success_lin or not success_ang:
            success = False

        # fushion  of linear and angular trajectories, taking the maximum time step between them
        first_accel = True
        t_accel = 0.0
        t_dec = 0.0
        full_corrected_traj = copy.deepcopy(corrected_traj)
        for i in range(len(corrected_traj) - 1):
            dt_lin = corrected_traj[i + 1]["time"] - corrected_traj[i]["time"]
            dt_ang = corrected_traj_ang[i + 1]["time"] - corrected_traj_ang[i]["time"]
            full_corrected_traj[i + 1]["time"] = full_corrected_traj[i]["time"] + max(
                dt_lin, dt_ang
            )
            if extra_info:
                if (
                    corrected_traj[i + 1]["EE_accel"] == 0
                    and corrected_traj_ang[i + 1]["EE_accel"] == 0
                ):
                    if first_accel:
                        first_accel = False
                        t_accel = full_corrected_traj[i + 1]["time"]
                    if (i + 1) < (len(corrected_traj) - 1):
                        t_dec = full_corrected_traj[i + 1]["time"]

        # adjust joint speeds and accelerations to respect joint velocity limits
        n_joints = len(all_plans[0].joint_trajectory.points[0].positions)
        zero_Jvel = [0.0] * n_joints
        full_corrected_traj_with_limits = copy.deepcopy(full_corrected_traj)

        for i in range(len(full_corrected_traj) - 1):
            time_diff = (
                full_corrected_traj[i + 1]["time"] - full_corrected_traj[i]["time"]
            )

            if time_diff <= 0:
                if time_diff == 0:
                    self.get_logger().warn(
                        f"Waypoints {i + 1} and {i} share timestamp — copying state."
                    )
                full_corrected_traj_with_limits[i + 1]["Jspeed"] = copy.deepcopy(
                    full_corrected_traj_with_limits[i]["Jspeed"]
                )
                full_corrected_traj_with_limits[i + 1]["Jaccel"] = copy.deepcopy(
                    full_corrected_traj_with_limits[i]["Jaccel"]
                )
                full_corrected_traj_with_limits[i + 1]["time"] = (
                    full_corrected_traj_with_limits[i]["time"] + 0.001
                )
                continue

            updated_new_times = []
            update_time = False

            for j in range(n_joints):
                angle_diff = (
                    full_corrected_traj[i + 1]["state"][j]
                    - full_corrected_traj[i]["state"][j]
                )

                if abs(angle_diff) < 1e-12:
                    full_corrected_traj_with_limits[i + 1]["Jspeed"][j] = (
                        full_corrected_traj_with_limits[i]["Jspeed"][j]
                    )
                    full_corrected_traj_with_limits[i + 1]["Jaccel"][j] = 0.0
                    continue

                new_Jaccel = (
                    angle_diff
                    - full_corrected_traj_with_limits[i]["Jspeed"][j] * time_diff
                ) * (2 / time_diff**2)
                new_Jspeed = (
                    full_corrected_traj_with_limits[i]["Jspeed"][j]
                    + new_Jaccel * time_diff
                )

                j_name = (
                    joint_names[j] if (joint_names and j < len(joint_names)) else ""
                )
                limit = vel_limit.get(j_name, float("inf"))

                if abs(new_Jspeed) > limit:
                    new_Jspeed = math.copysign(limit, new_Jspeed)
                    if abs(angle_diff) > 1e-12:
                        new_Jaccel = (
                            2
                            * full_corrected_traj_with_limits[i]["Jspeed"][j]
                            * (
                                new_Jspeed
                                - full_corrected_traj_with_limits[i]["Jspeed"][j]
                            )
                            + (
                                new_Jspeed
                                - full_corrected_traj_with_limits[i]["Jspeed"][j]
                            )
                            ** 2
                        ) / (2 * angle_diff)
                    else:
                        new_Jaccel = 0.0
                    new_time_step = (
                        (angle_diff / new_Jspeed)
                        if abs(new_Jaccel) < 0.0001
                        else (
                            new_Jspeed - full_corrected_traj_with_limits[i]["Jspeed"][j]
                        )
                        / new_Jaccel
                    )
                    if new_time_step > 0:
                        updated_new_times.append(new_time_step)
                        update_time = True

                full_corrected_traj_with_limits[i + 1]["Jaccel"][j] = new_Jaccel
                full_corrected_traj_with_limits[i + 1]["Jspeed"][j] = new_Jspeed

            full_corrected_traj_with_limits[i + 1]["time"] = (
                full_corrected_traj_with_limits[i]["time"] + time_diff
            )

            if update_time and updated_new_times:
                self.get_logger().warn(
                    "Joint velocity limit exceeded — rescaling time."
                )
                new_time_diff = max(updated_new_times)
                if new_time_diff <= 0:
                    continue
                full_corrected_traj_with_limits[i + 1]["time"] = (
                    full_corrected_traj_with_limits[i]["time"] + new_time_diff
                )
                for j in range(n_joints):
                    angle_diff = (
                        full_corrected_traj[i + 1]["state"][j]
                        - full_corrected_traj[i]["state"][j]
                    )
                    if abs(angle_diff) < 1e-12:
                        continue
                    new_Jaccel = (
                        angle_diff
                        - full_corrected_traj_with_limits[i]["Jspeed"][j]
                        * new_time_diff
                    ) * (2 / new_time_diff**2)
                    new_Jspeed = (
                        full_corrected_traj_with_limits[i]["Jspeed"][j]
                        + new_Jaccel * new_time_diff
                    )
                    full_corrected_traj_with_limits[i + 1]["Jaccel"][j] = new_Jaccel
                    full_corrected_traj_with_limits[i + 1]["Jspeed"][j] = new_Jspeed

            if extra_info and t_accel == full_corrected_traj[i + 1]["time"]:
                t_accel = full_corrected_traj_with_limits[i + 1]["time"]
            if extra_info and t_dec == full_corrected_traj[i + 1]["time"]:
                t_dec = full_corrected_traj_with_limits[i + 1]["time"]

        full_corrected_traj_with_limits[-1]["Jspeed"] = copy.deepcopy(zero_Jvel)

        # final RobotTrajectory message with joint trajectory points
        new_plan = RobotTrajectory()
        new_plan.joint_trajectory.header.frame_id = self.BASE_LINK
        new_plan.joint_trajectory.joint_names = list(joint_names) if joint_names else []

        for state in full_corrected_traj_with_limits:
            point = JointTrajectoryPoint()
            point.positions = list(state["state"])
            point.velocities = list(state["Jspeed"])
            point.accelerations = list(state["Jaccel"])
            point.effort = []
            t_secs = int(state["time"])
            t_nsecs = int((state["time"] - t_secs) * 1_000_000_000)
            point.time_from_start = Duration(sec=t_secs, nanosec=t_nsecs)
            new_plan.joint_trajectory.points.append(point)

        if extra_info:
            return new_plan, success, t_accel, t_dec
        return new_plan, success

    def _fetch_robot_description(self) -> str | None:
        """URDF string from move_group or robot_state_publisher (cached)."""
        if self._robot_description:
            return self._robot_description
        from rcl_interfaces.srv import GetParameters

        for srv_name in [
            "/lbr/move_group/get_parameters",
            "/lbr/robot_state_publisher/get_parameters",
        ]:
            client = self.create_client(GetParameters, srv_name)
            try:
                req = GetParameters.Request()
                req.names = ["robot_description"]
                result = self._call_service(client, req, timeout_sec=2.0)
                if result and result.values and result.values[0].string_value:
                    self.get_logger().info(f"robot_description retrieved via {srv_name}.")
                    self._robot_description = result.values[0].string_value
                    return self._robot_description
            finally:
                self.destroy_client(client)
        return None

    def _load_vel_limits(self, joint_names: list) -> dict:
        """Joint velocity limits (90 % of URDF); empty dict disables enforcement."""
        desc = self._fetch_robot_description()
        if desc:
            return self._parse_vel_limits(desc, joint_names)
        self.get_logger().warn(
            "Could not retrieve robot_description; "
            "joint velocity limits will NOT be enforced."
        )
        return {}

    @staticmethod
    def _origin_frame(element) -> PyKDL.Frame:
        origin = element.find("origin") if element is not None else None
        xyz = [0.0, 0.0, 0.0] if origin is None else [float(v) for v in origin.get("xyz", "0 0 0").split()]
        rpy = [0.0, 0.0, 0.0] if origin is None else [float(v) for v in origin.get("rpy", "0 0 0").split()]
        return PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))

    def _chain_frame(self, root, from_link: str, to_link: str) -> PyKDL.Frame:
        """Pose of to_link in from_link following URDF joint origins (passive joints at 0)."""
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        frame = PyKDL.Frame()
        link = to_link
        while link != from_link:
            joint = by_child[link]
            frame = self._origin_frame(joint) * frame
            link = joint.find("parent").get("link")
        return frame

    # z0 is where lbr_link_ee sits when the sponge face first touches the surface,
    # computed from the URDF so it follows any change of cart, screen or tool geometry
    def compute_contact_z0(self, x: float, y: float) -> float | None:
        desc = self._fetch_robot_description()
        if desc is None:
            self.get_logger().error("compute_contact_z0: no robot_description.")
            return None
        root = ET.fromstring(desc)
        link = {l.get("name"): l for l in root.findall("link")}

        col = link[CONTACT_SURFACE_LINK].find("collision")
        size = [float(v) for v in col.find("geometry/box").get("size").split()]
        box = self._origin_frame(col)
        surface_to_base = self._chain_frame(root, CONTACT_SURFACE_LINK, self.BASE_LINK).Inverse()
        top = surface_to_base * (box * PyKDL.Vector(0.0, 0.0, size[2] / 2))

        # warn if the press point (x, y) falls outside the box footprint
        local = (surface_to_base * box).Inverse() * PyKDL.Vector(x, y, top[2])
        if abs(local[0]) > size[0] / 2 or abs(local[1]) > size[1] / 2:
            self.get_logger().warn(
                f"Press point ({x:.3f}, {y:.3f}) is outside the {CONTACT_SURFACE_LINK} box top."
            )

        face_col = link[CONTACT_FACE_LINK].find("collision")
        face_z = self._origin_frame(face_col).p[2] + float(face_col.find("geometry/cylinder").get("length")) / 2
        ee_z = self._chain_frame(root, CONTACT_FACE_LINK, self.EEF_LINK).p[2]
        ee_beyond_face = ee_z - face_z

        # assumes the tool axis points straight down (R=-pi, P=0)
        z0 = top[2] - ee_beyond_face
        self.get_logger().info(
            f"Surface top z={top[2]:.4f} m, ee {ee_beyond_face * 1000:.2f} mm beyond sponge face "
            f"-> geometric contact z0={z0:.4f} m"
        )
        return z0

    @staticmethod
    def _parse_vel_limits(urdf_string: str, joint_names: list) -> dict:
        """Extract joint velocity limits from URDF string (90 % of URDF)."""
        vel_limit = {}
        try:
            root = ET.fromstring(urdf_string)
            for child in root:
                if child.tag == "joint" and child.get("type") == "revolute":
                    j_name = child.get("name")
                    if j_name not in joint_names:
                        continue
                    for attrib in child:
                        if attrib.tag == "limit":
                            vel = float(attrib.get("velocity", 1.0))
                            vel_limit[j_name] = vel * 0.9
                            break
        except ET.ParseError:
            pass
        return vel_limit


def main(args=None):
    move_speed = ask_speed(default=50.0)
    print(f"-> Approach and retraction at {move_speed:.1f} Cartesian mm/s.\n")

    # keep the context alive on Ctrl+C so the finally block can still talk to move_group
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    control = MoveGroupPythonIntefaceControl()

    # pymoveit2 blocking calls wait on futures that only complete while an executor spins,
    # so the node is spun in a background thread and the demo logic runs in the main thread
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(control)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        control.start()
        control.get_logger().info(
            f"Cartesian speed (approach/retraction): {move_speed:.1f} mm/s"
        )

        control.get_logger().info("Waiting for first /joint_states message…")
        if not control.wait_for_joint_state(timeout_sec=10.0):
            control.get_logger().error(
                "No /joint_states message received after 10s. "
                "Check that the robot driver/simulation is publishing "
                "that topic and the namespace ('/lbr') is correct."
            )
            return
        control.get_logger().info("joint_state received. Starting demo.")

        offset = 0.1

        # contact height (z0) is no longer hard-coded: it comes from the URDF geometry
        # and is then refined by touch-off against the real surface
        SPONGES = [
            {"name": "green", "R": -math.pi, "P": 0.00},
            {"name": "yellow", "R": -math.pi, "P": 0.00},
            {"name": "orange", "R": -math.pi, "P": 0.00},
            {"name": "blue", "R": -math.pi, "P": 0.00},
            {"name": "red", "R": -math.pi, "P": 0.00},
        ]
        for s in SPONGES:
            s["P"] *= math.pi / 180.0
            s["Y"] = math.pi / 2.0

        print("\nAvailable sponges:")
        for i, s in enumerate(SPONGES):
            print(f"  [{i + 1}] {s['name']}  (P={s['P'] * 180.0 / math.pi:.2f}°)")
        print("  [a] all")

        choice = input("Select sponge [Enter = green]: ").strip().lower()
        if choice == "a":
            selected_sponges = SPONGES
        elif choice == "":
            selected_sponges = [SPONGES[0]]
        else:
            try:
                idx = int(choice) - 1
                if 0 <= idx < len(SPONGES):
                    selected_sponges = [SPONGES[idx]]
                else:
                    print("  -> Invalid index, using green.")
                    selected_sponges = [SPONGES[0]]
            except ValueError:
                print("  -> Invalid choice, using green.")
                selected_sponges = [SPONGES[0]]

        x0 = 0.0
        y0 = 0.543

        def at_z(pose: Pose, z: float) -> Pose:
            moved = copy.deepcopy(pose)
            moved.position.x, moved.position.y, moved.position.z = x0, y0, z
            return moved

        for sponge in selected_sponges:
            R = sponge["R"]
            P = sponge["P"]
            Y = sponge["Y"]

            z_geom = control.compute_contact_z0(x0, y0)
            if z_geom is None:
                control.get_logger().error(f"Skipping sponge '{sponge['name']}': no z0.")
                continue

            control.get_logger().info(
                f"Selected sponge: {sponge['name']} "
                f"(R={R:.4f} rad, P={P * 180.0 / math.pi:.2f}°)"
            )

            quat = quaternion_from_euler(R, P, Y)
            q_norm = math.sqrt(sum(q**2 for q in quat))

            target = Pose()
            target.orientation.x = quat[0] / q_norm
            target.orientation.y = quat[1] / q_norm
            target.orientation.z = quat[2] / q_norm
            target.orientation.w = quat[3] / q_norm

            # Approach pose, collision checking still active; free space, so passive joint drift is tolerated
            if not control.go_to_pose_speed(at_z(target, z_geom + offset), move_speed, accel=100.0, rigid_tool=False):
                control.get_logger().error(
                    f"Could not reach initial approach pose "
                    f"for sponge '{sponge['name']}'. Skipping."
                )
                continue

            if not control.set_contact_allowed(True):
                control.get_logger().error("Skipping sponge: contact not allowed.")
                continue

            # Touch-off: tare just above the surface in the press orientation, then probe;
            # this pre-contact pose is also the start and end of every hysteresis cycle
            descent, _ = control.plan_pose_speed(at_z(target, z_geom + PRECONTACT_GAP_M), move_speed, accel=100.0)
            if descent is None or not control._plan_and_execute(descent):
                control.get_logger().error("Could not reach pre-contact pose. Skipping.")
                control.set_contact_allowed(False)
                continue
            retreat = control.reverse_trajectory(descent)
            control.tare_force(duration=1.0)
            z0 = control.detect_contact(at_z(target, z_geom - 0.003), speed=2.0)
            if z0 is None:
                control.get_logger().error("Contact not found. Skipping sponge.")
                control._plan_and_execute(retreat)
                control.set_contact_allowed(False)
                continue
            control.get_logger().info(
                f"z0 touch-off={z0:.4f} m vs geometric={z_geom:.4f} m "
                f"(diff {(z0 - z_geom) * 1000:+.2f} mm)"
            )

            penetrations = [0.001, 0.003, 0.005, 0.007]  # m
            hysteresis_speeds = [30.0, 20.0, 10.0, 5.0]  # mm/s

            abort_demo = False
            control.start_recording(sponge["name"])
            control.set_phase("idle", z0=z0)

            # Hysteresis test
            for p in penetrations:
                if abort_demo:
                    break

                control.get_logger().info(
                    f"Sponge '{sponge['name']}' | Penetration: {p} m"
                )

                for s in hysteresis_speeds:
                    control.get_logger().info(
                        f"Sponge '{sponge['name']}' | Penetration speed (test): {s} mm/s"
                    )
                    control.tare_force(duration=0.5)

                    control.set_phase("load", p, s)
                    load, _ = control.plan_pose_speed(at_z(target, z0 - p), s, accel=200.0)
                    ok = load is not None and control._plan_and_execute(load)
                    if not ok:
                        control.get_logger().error(
                            f"Penetration move at {s} mm/s failed "
                            f"(sponge '{sponge['name']}', p={p} m). "
                            "Skipping this combination."
                        )
                        control.set_phase("idle")
                        continue

                    control.set_phase("dwell", p, s)
                    control.get_clock().sleep_for(rclpy.duration.Duration(seconds=5))
                    fx, fy, fz = control.get_force()
                    comp = control.get_sponge_compression()
                    ee_z = control.get_ee_z()
                    control.get_logger().info(
                        f"  end of dwell: penetration={(z0 - ee_z) * 1000 if ee_z else float('nan'):.3f} mm, "
                        f"compression={'n/a' if comp is None else f'{sum(comp) * 1000:.3f} mm'}, "
                        f"|F|={math.sqrt(fx**2 + fy**2 + fz**2):.3f} N"
                    )

                    # unloading at the same speed as loading, otherwise the loop is not comparable
                    control.set_phase("unload", p, s)
                    ok = control._plan_and_execute(control.reverse_trajectory(load))
                    if not ok:
                        control.get_logger().error(
                            "Failed to retract EEF after penetration "
                            f"(sponge '{sponge['name']}', p={p} m, "
                            f"s={s} mm/s). Stopping demo for safety."
                        )
                        abort_demo = True
                        break

                    control.set_phase("rest", p, s)
                    control.get_clock().sleep_for(rclpy.duration.Duration(seconds=2))

            control.stop_recording()
            if not abort_demo:
                control._plan_and_execute(retreat)
            control.set_contact_allowed(False)
            if abort_demo:
                break

    except KeyboardInterrupt:
        pass
    finally:
        # never leave the arm pushing or the ACM relaxed when the demo stops
        control.stop_recording()
        control._moveit2.cancel_execution()
        # the ACM change persists in move_group, so always restore it before exiting
        control.set_contact_allowed(False)
        executor.shutdown()
        control.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
