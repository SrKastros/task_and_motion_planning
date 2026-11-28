"""Execute a bartender plan using FADAR simulator feedback, with optional MoveIt replanning."""

import argparse
import json
import math
import signal
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListHardwareComponents
from fadar_moveit.configuration import ARM_JOINTS, BASE_VARIABLES
from fadar_moveit.validation import Validation, angle
from franka_msgs.action import Move
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from . import CARRY_TILT_LIMIT
from .moveit_scene import BarPlanningScene

GLASS_POSITION_TOLERANCE = 0.045  # metres in odom
GRASP_BAND_TOLERANCE = 0.035  # metres, same threshold as the simulator plugins


def xyz(position):
    return np.array([position.x, position.y, position.z])


def rotation(quaternion):
    return Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w])


def seconds(value):
    ticks = round(value * 1e9)
    return Duration(sec=ticks // 1_000_000_000, nanosec=ticks % 1_000_000_000)


def load_plan(path, scene):
    raw = json.loads(Path(path).read_text())
    if raw.get("frame") != "odom" or scene["frame"] != "odom":
        raise ValueError("Geometric plan and bartender scene must use odom")
    segments = raw["segments"]
    if not segments:
        raise ValueError("Empty geometric plan")
    held = False
    for seg in segments:
        op = seg["operation"]
        if op in ("arm", "base"):
            expected = BASE_VARIABLES if op == "base" else ARM_JOINTS[seg["side"]]
            names = seg["joint_names"]
            points = np.array(seg["waypoints"], dtype=float)
            if len(names) != len(expected) or set(names) != set(expected):
                raise ValueError(f"{seg['name']}: unexpected joints {names}")
            if (
                points.ndim != 2
                or points.shape[0] == 0
                or points.shape[1] != len(names)
                or not np.isfinite(points).all()
            ):
                raise ValueError(f"{seg['name']}: malformed waypoints")
        elif op in ("grasp", "release"):
            if (
                seg.get("side") != "left"
                or seg.get("object") != scene["glass"]["name"]
                or seg.get("section") not in scene["sections"]
            ):
                raise ValueError(f"{seg['name']}: unexpected hand, glass or station section")
            pose = np.asarray(seg["pose"], dtype=float)
            if (
                pose.shape != (7,)
                or not np.isfinite(pose).all()
                or abs(np.linalg.norm(pose[3:]) - 1.0) > 0.02
            ):
                raise ValueError(f"{seg['name']}: invalid target pose")
            if held == (op == "grasp"):
                raise ValueError(f"{seg['name']}: inconsistent grasp/release order")
            held = op == "grasp"
        elif op == "prepare":
            if held or seg.get("object") != scene["glass"]["name"]:
                raise ValueError(f"{seg['name']}: preparation requires the released glass")
        else:
            raise ValueError(f"Unknown geometric operation {op}")
    if held or not any(s["operation"] == "release" for s in segments):
        raise ValueError("A complete plan must release the delivered glass")
    return segments


class BartenderExecution(Validation):
    def __init__(self, backend, planner, scene):
        super().__init__()
        self.backend = backend
        self.planner_name = planner
        self.bar = scene
        self.clock_samples = 0
        self.sim_ns = None
        self.declared_hardware = None
        self.arm_limits = {}
        self.object_pose = None
        self.object_seq = 0
        self.last_object = 0.0
        self.held = None
        self.carry_tilt = 0.0
        self.prepared = False
        self.interrupted = False
        self.cleaning_up = False
        self.pending_goal = None
        self.owned_goal = None
        self.moveit_scene = None
        self.active_segment = None
        self.report = {
            "backend": backend,
            "planner": planner,
            "frame": "odom",
            "segments": [],
            "passed": False,
        }
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(
            String,
            "/robot_description",
            self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            PoseStamped, "/bartender/glass_pose", self.on_glass, qos_profile_sensor_data
        )
        self.hardware = self.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self.scene_grasp = self.create_client(Trigger, "/bartender/grasp")
        self.scene_release = self.create_client(Trigger, "/bartender/release")
        self.moveit_stop = self.create_publisher(String, "/trajectory_execution_event", 10)

    def on_clock(self, msg):
        stamp = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if self.sim_ns is None or stamp > self.sim_ns:
            self.clock_samples += 1
        self.sim_ns = stamp

    def on_description(self, msg):
        robot = ET.fromstring(msg.data)
        self.declared_hardware = {
            component.attrib["name"]: component.findtext("hardware/plugin")
            for component in robot.findall("ros2_control")
        }
        for joint in robot.findall("joint"):
            limit = joint.find("limit")
            if limit is not None and "lower" in limit.attrib and "upper" in limit.attrib:
                self.arm_limits[joint.get("name")] = (
                    float(limit.get("lower")),
                    float(limit.get("upper")),
                )

    def on_glass(self, msg):
        if msg.header.frame_id != "odom":
            raise RuntimeError("Measured glass pose must use odom")
        position = xyz(msg.pose.position)
        if not np.isfinite(position).all():
            raise RuntimeError("Nonfinite measured glass position")
        self.object_pose = msg.pose
        if self.held:
            self.carry_tilt = max(self.carry_tilt, self.tilt())
        self.object_seq += 1
        self.last_object = time.monotonic()

    def tilt(self):
        upright = rotation(self.object_pose.orientation).as_matrix()[2, 2]
        return math.acos(float(np.clip(upright, -1.0, 1.0)))

    def until(self, predicate, timeout=90.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            if self.interrupted and not self.cleaning_up:
                raise KeyboardInterrupt
            if self.held and self.carry_tilt > CARRY_TILT_LIMIT and not self.cleaning_up:
                raise RuntimeError(f"Carried glass tilted {math.degrees(self.carry_tilt):.2f} deg")
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timeout during {self.active_segment or 'simulator startup'}")
            rclpy.spin_once(self, timeout_sec=0.04)

    def require_simulator(self):
        self.until(
            lambda: (
                self.clock_samples >= 2
                and self.odom is not None
                and self.declared_hardware is not None
                and all(n in self.joints for names in ARM_JOINTS.values() for n in names)
            )
        )
        response = self.call(self.hardware, ListHardwareComponents.Request())
        plugins = {c.name: c.plugin_name for c in response.component if c.state.label == "active"}
        allowed = (
            {"FadarSimulation": "mujoco_ros2_control/MujocoSystemInterface"}
            if self.backend == "mujoco"
            else {
                "FadarSimulation": "gz_ros2_control/GazeboSimSystem",
                "FrankaDuoSimulation": "franka_gazebo_hardware/FrankaGazeboHardwareInterface",
            }
        )
        # Jazzy gz_ros2_control leaves plugin_name empty in the controller manager
        # response. Check the live URDF and every active component in both cases.
        reported_plugins_match = all(
            plugin == allowed.get(name) or (self.backend == "gazebo" and not plugin)
            for name, plugin in plugins.items()
        )
        if (
            self.declared_hardware != allowed
            or plugins.keys() != allowed.keys()
            or len(response.component) != len(allowed)
            or not reported_plugins_match
        ):
            raise RuntimeError(
                f"Unexpected simulator hardware: active={plugins}, URDF={self.declared_hardware}, expected={allowed}"
            )
        self.report["simulated_hardware"] = self.declared_hardware

    def hand_transform(self, side):
        link = f"{side}_fr3v2_hand_tcp"
        self.until(lambda: self.tf.can_transform("odom", link, Time()), 10.0)
        return self.tf.lookup_transform("odom", link, Time()).transform

    def glass(self):
        if self.object_pose is None or time.monotonic() - self.last_object > 2.0:
            raise RuntimeError("Missing fresh measured simulator glass pose")
        return xyz(self.object_pose.position)

    def fresh_glass(self):
        seq = self.object_seq
        self.until(lambda: self.object_seq > seq, 8.0)
        return self.glass()

    def send(self, client, goal, timeout=90.0):
        if not client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("Simulator action unavailable: " + client._action_name)
        self.pending_goal = client.send_goal_async(goal)
        self.until(self.pending_goal.done, 10.0)
        handle = self.pending_goal.result()
        self.pending_goal = None
        if not handle.accepted:
            raise RuntimeError("Simulator rejected " + client._action_name)
        self.owned_goal = handle
        result = handle.get_result_async()
        self.until(result.done, timeout)
        self.owned_goal = None
        reply = result.result()
        if reply.status != 4:
            raise RuntimeError(f"{client._action_name} status {reply.status}: {reply.result}")
        return reply.result

    def abort_goals(self):
        # A server may accept between the interrupt and the acknowledgement.
        for pending, active, moveit in [
            (self.pending_goal, self.owned_goal, False),
            (self.pending_execution, self.active_execution, True),
        ]:
            if pending is not None:
                Validation.until(self, pending.done, timeout=5.0)
                h = pending.result()
                active = h if h.accepted else None
            if active is not None:
                if moveit:
                    self.moveit_stop.publish(String(data="stop"))
                active.cancel_goal_async()
                result = active.get_result_async()
                Validation.until(self, result.done, timeout=8.0)
                if result.result().status not in (4, 5, 6):
                    raise RuntimeError("Action cancellation did not reach a terminal state")

    def measured(self, names):
        values = dict(self.joints)
        values.update(zip(BASE_VARIABLES, self.pose()))
        return np.array([values[n] for n in names])

    @staticmethod
    def differences(a, b, names):
        diff = np.asarray(a) - np.asarray(b)
        if "planar_base/theta" in names:
            i = names.index("planar_base/theta")
            diff[i] = angle(diff[i])
        return diff

    def follow(self, controller, names, points):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        if set(names) == set(BASE_VARIABLES):
            goal.trajectory.header.frame_id = "odom"
        elapsed = 0.15
        last = self.measured(names)
        speeds = np.array(
            [
                0.17 if name == "planar_base/theta" else 0.085 if name in BASE_VARIABLES else 0.45
                for name in names
            ]
        )
        for values in points:
            delta = self.differences(values, last, names)
            # Zero endpoint velocities keep the arm interpolant on its checked
            # straight segment; 1.5 covers the cubic interpolant's peak speed.
            elapsed += max(0.06, 1.5 * float(np.max(np.abs(delta) / speeds)))
            goal.trajectory.points.append(
                JointTrajectoryPoint(
                    positions=list(map(float, values)),
                    velocities=[0.0] * len(names),
                    time_from_start=seconds(elapsed),
                )
            )
            last = values
        client = ActionClient(self, FollowJointTrajectory, f"/{controller}/follow_joint_trajectory")
        try:
            result = self.send(client, goal, timeout=max(35.0, elapsed * 7.0 + 20.0))
            if result.error_code != 0:
                raise RuntimeError(f"Trajectory controller failed: {result.error_string}")
        finally:
            if self.owned_goal is None and self.pending_goal is None:
                client.destroy()
        return {"input_waypoints": len(points), "commanded_duration_s": elapsed}

    def move(self, seg):
        names = seg["joint_names"]
        base = seg["operation"] == "base"
        side = None if base else seg["side"]
        group = "platform" if base else f"{side}_fr3v2_arm"
        controller = (
            "platform_trajectory_controller" if base else f"{side}_arm_joint_trajectory_controller"
        )
        points = np.array(seg["waypoints"], dtype=float)
        initial = self.measured(names)
        others = [n for ns in ARM_JOINTS.values() for n in ns if n not in names]
        other_start = self.measured(others)
        odom_start = self.pose()
        start_error = self.differences(points[0], initial, names)
        # The native controller follows a precomputed path. MoveIt checks and
        # replans from its current measured state, including simulator startup sag.
        if self.planner_name == "kautham" and max(abs(start_error)) > (0.09 if base else 0.12):
            raise ValueError(f"{seg['name']}: planned start differs from measured {start_error}")
        if self.planner_name == "moveit":
            outcome = self.plan_execute(group, dict(zip(names, points[-1])))
        else:
            outcome = self.follow(controller, names, points)
            self.wait(0.3)
        final = self.measured(names)
        error = self.differences(final, points[-1], names)
        inactive = float(max(abs(self.measured(others) - other_start)))
        if inactive > 0.055:
            raise RuntimeError(f"Inactive arm moved {inactive:.3f} rad")
        if base:
            keyed = dict(zip(names, error))
            if (
                math.hypot(keyed["planar_base/x"], keyed["planar_base/y"]) > 0.03
                or abs(keyed["planar_base/theta"]) > 0.05
            ):
                raise RuntimeError(f"Measured platform missed the target: {keyed}")
        elif max(abs(error)) > 0.055 or math.dist(odom_start[:2], self.pose()[:2]) > 0.03:
            raise RuntimeError(f"Measured arm missed the target or base moved: {error}")
        outcome.update(
            measured=final.tolist(),
            target=points[-1].tolist(),
            measured_start=initial.tolist(),
            error=error.tolist(),
            inactive_arm_max_error_rad=inactive,
        )
        if self.held:
            target_side, local_offset = self.held
            transform = self.hand_transform(target_side)
            expected = xyz(transform.translation) + rotation(transform.rotation).apply(local_offset)
            pose = self.fresh_glass()
            offset_error = float(np.linalg.norm(pose - expected))
            if offset_error > GLASS_POSITION_TOLERANCE:
                raise RuntimeError(f"Glass lost during {seg['name']}: {offset_error:.3f} m")
            outcome.update(glass_measured=pose.tolist(), glass_tracking_error_m=offset_error)
        return outcome

    def gripper(self, side, width):
        action = ActionClient(self, Move, f"/{side}/franka_gripper/move")
        try:
            result = self.send(action, Move.Goal(width=float(width), speed=0.06), 20.0)
            if not result.success:
                raise RuntimeError("Frankahand move failed: " + result.error)
        finally:
            if self.owned_goal is None and self.pending_goal is None:
                action.destroy()
        names = [f"{side}_fr3v2_finger_joint{i}" for i in (1, 2)]
        self.until(
            lambda: (
                all(n in self.joints for n in names)
                and abs(sum(self.joints[n] for n in names) - width) < 0.008
            ),
            4.0,
        )
        return sum(self.joints[n] for n in names)

    def manipulate(self, seg):
        side = seg["side"]
        target = np.array(seg["pose"][:3])
        before = self.fresh_glass()
        tcp = self.hand_transform(side)
        hand = xyz(tcp.translation)
        glass = self.bar["glass"]
        grasp_band = before + rotation(self.object_pose.orientation).apply(
            [0, 0, glass["grasp_offset_z"]]
        )
        if (
            seg["object"] != glass["name"]
            or np.linalg.norm(before - target) > GLASS_POSITION_TOLERANCE
            or np.linalg.norm(grasp_band - hand) > GRASP_BAND_TOLERANCE
        ):
            raise RuntimeError(
                f"{seg['name']}: glass/TCP outside target, glass={before}, tcp={hand}, grasp band={grasp_band}, target={target}"
            )
        attach = seg["operation"] == "grasp"
        if attach:
            width = self.gripper(side, 2.0 * self.bar["glass"]["radius"])
        trigger = self.scene_grasp if attach else self.scene_release
        response = self.call(trigger, Trigger.Request())
        if not response.success:
            raise RuntimeError(f"{seg['name']}: scene backend refused: {response.message}")
        if not attach:
            width = self.gripper(side, 0.08)
        self.wait(0.25)
        after = self.fresh_glass()
        if self.moveit_scene:
            self.moveit_scene.attached(side, self.object_pose, attach)
        tcp = self.hand_transform(side)
        self.held = (
            (side, rotation(tcp.rotation).inv().apply(after - xyz(tcp.translation)))
            if attach
            else None
        )
        error = float(np.linalg.norm(after - target))
        if error > GLASS_POSITION_TOLERANCE or self.tilt() > CARRY_TILT_LIMIT:
            raise RuntimeError(f"{seg['name']}: measured glass error {error:.3f} m")
        return {
            "glass_before": before.tolist(),
            "glass_measured": after.tolist(),
            "target": target.tolist(),
            "glass_error_m": error,
            "glass_tilt_deg": math.degrees(self.tilt()),
            "grasp_band_to_tcp_m": float(np.linalg.norm(grasp_band - hand)),
            "measured_gripper_width_m": width,
            "attachment_reply": response.message,
        }

    def run_plan(self, segments):
        self.require_simulator()
        for seg in segments:
            if seg["operation"] == "arm":
                low, high = np.array([self.arm_limits[n] for n in seg["joint_names"]]).T
                waypoints = np.asarray(seg["waypoints"])
                if np.any(waypoints < low - 1e-6) or np.any(waypoints > high + 1e-6):
                    raise ValueError(f"{seg['name']}: arm waypoint outside simulator joint limits")
        self.until(lambda: self.object_pose is not None, 20.0)
        initial_section = self.bar["glass"]["initial_section"]
        initial_target = np.asarray(self.bar["sections"][initial_section]["center"])
        initial_glass = self.fresh_glass()
        if np.linalg.norm(initial_glass - initial_target) > GLASS_POSITION_TOLERANCE:
            raise RuntimeError(f"Initial glass outside {initial_section}: measured {initial_glass}")
        self.report["initial_glass"] = initial_glass.tolist()
        if self.planner_name == "moveit":
            self.moveit_scene = BarPlanningScene(self, self.bar)
            side = next(s["side"] for s in segments if s["operation"] == "grasp")
            self.moveit_scene.install(self.object_pose, side)
        for index, seg in enumerate(segments):
            self.active_segment = seg["name"]
            self.carry_tilt = 0.0
            carrying = self.held is not None
            self.get_logger().info(f"{self.active_segment}: {seg['operation']}")
            if seg["operation"] in ("arm", "base"):
                support = None
                if self.moveit_scene and self.held and seg["operation"] == "arm":
                    previous = segments[index - 1]
                    following = segments[index + 1] if index + 1 < len(segments) else {}
                    if previous["operation"] == "grasp":
                        support = previous["section"]
                    elif following.get("operation") == "release":
                        support = following["section"]
                    self.moveit_scene.contact_support(support)
                result = self.move(seg)
                if support:
                    result["allowed_glass_support"] = self.moveit_scene.active_support
                    self.moveit_scene.contact_support(None)
            elif seg["operation"] in ("grasp", "release"):
                result = self.manipulate(seg)
            else:
                center = np.asarray(self.bar["sections"]["prep-section1"]["center"])
                position = self.fresh_glass()
                if (
                    self.held
                    or np.linalg.norm(position - center) > GLASS_POSITION_TOLERANCE
                    or self.tilt() > CARRY_TILT_LIMIT
                    or seg["object"] != self.bar["glass"]["name"]
                ):
                    raise RuntimeError(
                        f"Preparation requires the released glass at prep-section1, measured {position}"
                    )
                self.prepared = True
                result = {"prepared_at": "prep-section1", "glass_measured": position.tolist()}
            if carrying:
                result["peak_carried_tilt_deg"] = math.degrees(self.carry_tilt)
            self.report["segments"].append(
                dict(name=self.active_segment, operation=seg["operation"], **result)
            )
        goal = np.asarray(self.bar["sections"]["table2-left"]["center"])
        self.wait(0.5)
        actual = self.fresh_glass()
        error = float(np.linalg.norm(actual - goal))
        if (
            not self.prepared
            or self.held
            or error > GLASS_POSITION_TOLERANCE
            or self.tilt() > CARRY_TILT_LIMIT
        ):
            raise RuntimeError(
                f"Glass delivery failed: prepared={self.prepared}, measured={actual}, "
                f"expected={goal}, tilt={math.degrees(self.tilt()):.2f} deg"
            )
        self.report.update(
            prepared=self.prepared,
            delivered=True,
            delivered_section="table2-left",
            measured_glass=actual.tolist(),
            delivery_target=goal.tolist(),
            delivery_error_m=error,
            delivered_tilt_deg=math.degrees(self.tilt()),
            passed=True,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--plan", type=Path, default=Path.home() / "fadar-bartender-plan/geometry.json"
    )
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--backend", choices=("gazebo", "mujoco"), required=True)
    parser.add_argument("--planner", choices=("kautham", "moveit"), default="kautham")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.output is None:
        args.output = args.plan.parent / f"{args.backend}-{args.planner}.json"
    if args.scene is None:
        args.scene = Path(get_package_share_directory("fadar_bartender")) / "config/bar.json"
    scene = json.loads(args.scene.read_text())
    segments = load_plan(args.plan, scene)
    rclpy.init(
        args=["--ros-args", "-r", "__node:=fadar_bartender_executor", "-p", "use_sim_time:=true"],
        signal_handler_options=SignalHandlerOptions.NO,
    )
    node = BartenderExecution(args.backend, args.planner, scene)

    def interrupt(*_):
        node.interrupted = True

    prev = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        node.run_plan(segments)
    except (Exception, KeyboardInterrupt) as exc:
        node.report.update(error=str(exc) or type(exc).__name__, failed_segment=node.active_segment)
        try:
            node.cleaning_up = True
            node.abort_goals()
            if node.moveit_scene:
                node.moveit_scene.contact_support(None)
        except Exception as stop_error:
            node.report["stop_error"] = str(stop_error)
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(node.report, indent=2) + "\n")
        for sig, action in prev.items():
            signal.signal(sig, action)
        node.destroy_node()
        rclpy.try_shutdown()
    if not node.report["passed"]:
        raise SystemExit(node.report["error"])
    print(f"Delivered at table2-left (measured error {node.report['delivery_error_m']:.4f} m)")


if __name__ == "__main__":
    main()
