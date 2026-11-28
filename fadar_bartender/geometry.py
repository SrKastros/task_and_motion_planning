"""Solve bartender motions on the FADAR URDF and export the native Kautham TaskFile."""
import json
import shutil
import signal
import subprocess
import uuid
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import rclpy
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fadar_bartender import CARRY_TILT_LIMIT, scene_signature
from fadar_kautham.model import ARMS, BASE, NAMES, create_problem, normalize, origin, rotation, validate_path
from kautham_ros_interfaces import srv
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HOME = [0., 0., 0., -1.57079, 0., 1.57079, -.7853]
ARM = ARMS['left']
TCP = 'left_fr3v2_hand_tcp'
WRIST = 'left_fr3v2_link7'  # The fixed hand and fingers merge into this link.
POSE_TOLERANCE = .002


def _write_xml(path, element):
    ET.indent(element)
    ET.ElementTree(element).write(path, encoding='utf-8', xml_declaration=True)


def _numbers(values):
    return ' '.join(format(float(value), '.16g') for value in values)


class ArmKinematics:
    """FK of the actual URDF, including the fixed mounting and hand frames."""

    def __init__(self, robot):
        joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
        self.chain = []
        link = TCP
        while link != 'base_footprint':
            joint = joints[link]
            name = joint.get('name')
            index = ARM.index(name) if name in ARM else None
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ') if index is not None else None
            self.chain.append((origin(joint.find('origin')), index, axis))
            link = joint.find('parent').get('link')
        self.chain.reverse()

    def fk(self, angles):
        frame = np.eye(4)
        for fixed, index, axis in self.chain:
            frame = frame @ fixed
            if index is not None:
                frame[:3, :3] = frame[:3, :3] @ rotation(axis, angles[index])
        return frame

    def ik(self, target, seed, limits):
        # The glass is rotationally symmetric. The hand's +Z axis points down.
        def residual(q):
            frame = self.fk(q)
            return np.r_[frame[:3, 3] - target, frame[:3, 2] - [0., 0., -1.],
                         .0001 * (q - seed)]
        low, high = np.asarray([limits[name] for name in ARM]).T
        fit = least_squares(residual, seed, bounds=(low + 1e-5, high - 1e-5),
                            max_nfev=400, gtol=1e-11, ftol=1e-11, xtol=1e-11)
        error = residual(fit.x)
        if np.linalg.norm(error[:3]) > .0005 or np.linalg.norm(error[3:6]) > .005:
            raise ValueError(f'No upright FADAR grasp at {target}: IK residual {error[:6]}')
        return fit.x


@contextmanager
def _kautham_server(output):
    # A private namespace ensures this run cannot replace another operator's open problem.
    space = '/bartender_' + uuid.uuid4().hex
    exe = Path(get_package_prefix('kautham_ros')) / 'lib/kautham_ros/kautham_ros_node'
    context = Context()
    rclpy.init(context=context, args=[])
    node = rclpy.create_node('planner', namespace=space, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    clients = {}
    try:
        with (output / 'kautham.log').open('a') as log, subprocess.Popen(
            [str(exe), '--ros-args', '-r', '__ns:=' + space], stdout=log,
            stderr=subprocess.STDOUT,
        ) as process:
            try:
                def call(service, name=None, **fields):
                    name = name or service.__name__
                    if name not in clients:
                        client = node.create_client(service, space + '/kautham_node/' + name)
                        clients[name] = client
                        if not client.wait_for_service(timeout_sec=25):
                            raise RuntimeError(f'Kautham {name} unavailable; see {log.name}')
                    if process.poll() is not None:
                        raise RuntimeError(f'Kautham server stopped; see {log.name}')
                    future = clients[name].call_async(service.Request(**fields))
                    executor.spin_until_future_complete(future, timeout_sec=60)
                    if not future.done():
                        raise TimeoutError(f'Kautham {name} timed out; see {log.name}')
                    reply = future.result()
                    if hasattr(reply, 'response') and isinstance(reply.response, bool) and not reply.response:
                        raise RuntimeError(f'Kautham rejected {name}; see {log.name}')
                    return reply
                yield call
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def _glass_model(path, name, glass):
    root = ET.Element('robot', name=name)
    link = ET.SubElement(root, 'link', name=name)
    visual = ET.SubElement(link, 'visual')
    diameter = 2 * glass['radius']
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename='bartender_glass.stl',
                  scale=_numbers([diameter, diameter, glass['height']]))
    ET.SubElement(ET.SubElement(visual, 'material', name='glass'), 'color', rgba='.1 .65 .95 1')
    # Permit contact with a support face at rest, with 1 mm of solver clearance per end.
    geometry = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
    ET.SubElement(geometry, 'cylinder', radius=str(glass['radius']), length=str(glass['height']-.002))
    _write_xml(path / (name + '.urdf'), root)


def _bar_model(scene, output):
    root = ET.Element('robot', name='bar')
    link = ET.SubElement(root, 'link', name='bar')
    visual = ET.SubElement(link, 'visual')
    share = Path(get_package_share_directory('fadar_bartender'))
    mesh = share / scene['environment_mesh']
    shutil.copyfile(mesh, output / mesh.name)
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename=mesh.name)
    ET.SubElement(ET.SubElement(visual, 'material', name='bar'), 'color', rgba='.66 .47 .30 1')
    for fixture in scene['fixtures']:
        collision = ET.SubElement(link, 'collision', name=fixture['name'])
        ET.SubElement(collision, 'origin', xyz=_numbers(fixture['center']))
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=_numbers(fixture['size']))
    _write_xml(output / 'bar.urdf', root)


def _obstacle(problem, name, pose):
    node = ET.SubElement(problem, 'Obstacle', obstacle=name + '.urdf', scale='1.0')
    ET.SubElement(node, 'KauthamName', name=name)
    axisangle = Rotation.from_quat(pose[3:]).as_rotvec()
    angle = np.linalg.norm(axisangle)
    axis = axisangle / angle if angle else [0., 0., 1.]
    ET.SubElement(node, 'Home', dict(zip(('X', 'Y', 'Z', 'WX', 'WY', 'WZ', 'TH'),
                                         map(str, [*pose[:3], *axis, angle]))))


def _controls(path, active, state, limits):
    controls = ET.Element('ControlSet')
    offsets = ET.SubElement(controls, 'Offset')
    for name in NAMES:
        value = .5 if name in active else normalize(name, state[name], limits)
        ET.SubElement(offsets, 'DOF', robot='fadar', name=name, value=str(value))
    for name in active:
        control = ET.SubElement(controls, 'Control', name=name, eigValue='1')
        ET.SubElement(control, 'DOF', robot='fadar', name=name, value='1')
    _write_xml(path, controls)


def _problem(template, control_file, active, start, goal, limits, poses):
    root = ET.fromstring(template)
    root.find('Controls').set('robot', control_file)
    query = root.find('Planner/Queries/Query')
    query.clear()
    for name in active:
        ET.SubElement(query, 'RobotControl', name=name, init=str(normalize(name, start[name], limits)),
                      goal=str(normalize(name, goal[name], limits)))
    for name, pose in poses.items():
        _obstacle(root, name, pose)
    return root


def _pose(call, name):
    p = call(srv.ObsPos, 'GetObstaclePos', obsname=name).get_pose
    return [p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]


def _world_tcp(kinematics, state):
    base = np.eye(4)
    base[:2, 3] = [state[n] for n in BASE[:2]]
    base[:3, :3] = rotation([0., 0., 1.], state[BASE[2]])
    return base @ kinematics.fk([state[n] for n in ARM])


def _grasped_center(kinematics, state, grasp_height):
    tcp = _world_tcp(kinematics, state)
    return tcp[:3, 3] + grasp_height * tcp[:3, 2]


class _Plan:
    def __init__(self, scene, output):
        self.scene, self.output = scene, output
        self.grasp_height = scene['glass']['grasp_offset_z']
        self.poses = {item['name']: [*scene['sections'][item['initial_section']]['center'], 0., 0., 0., 1.]
                      for item in scene['glasses']}
        self.holding = None
        self.station = 'home'
        self.segments = []
        self.native_names = None
        self.task = ET.Element('Task', name='FADAR bartender')
        self.block = None
        robot = xacro.process_file(str(Path(get_package_share_directory('fadar_description'))
                                       / 'urdf/fadar.urdf.xacro')).toxml()
        full = ET.fromstring(robot)
        self.kinematics = ArmKinematics(full)
        self.state = {j.get('name'): .04 if 'finger_joint' in j.get('name') else 0.
                      for j in full.findall('joint') if j.get('type') != 'fixed'}
        self.state.update(zip(BASE, scene['stations']['home']['base']))
        for names in ARMS.values():
            self.state.update(zip(names, HOME))
        corners = np.asarray([v['base'] for v in scene['stations'].values()])
        lo, hi = dict(self.state), dict(self.state)
        for index, name in enumerate(BASE[:2]):
            lo[name], hi[name] = float(corners[:, index].min()), float(corners[:, index].max())
        self.limits = create_problem(robot, self.state, lo, hi, output)
        root = ET.parse(output / 'problem.xml').getroot()
        # The BMM2 URDF contains visual CAD only. Cover its 0.3904 m swept radius
        # and 0.695 m height for base navigation and for sideways docking.
        reduced_path = output / 'fadar.urdf'
        reduced = ET.parse(reduced_path).getroot()
        shape = ET.SubElement(reduced.find("link[@name='base_footprint']"), 'collision', name='bmm2_chassis')
        ET.SubElement(shape, 'origin', xyz='0 0 .348')
        ET.SubElement(ET.SubElement(shape, 'geometry'), 'cylinder', radius='.392', length='.696')
        _write_xml(reduced_path, reduced)
        _bar_model(scene, output)
        _obstacle(root, 'bar', [0, 0, 0, 0, 0, 0, 1])
        share = Path(get_package_share_directory('fadar_bartender'))
        shutil.copyfile(share / 'meshes/glass.stl', output / 'bartender_glass.stl')
        initial = ET.SubElement(self.task, 'Initialstate')
        for name, pose in self.poses.items():
            _glass_model(output, name, scene['glass'])
            ET.SubElement(initial, 'Object', object=name).text = _numbers([*pose[:3], 0., 0., 1., 0.])
        self.template = ET.tostring(root)
        visual = _problem(self.template, 'fadar.cntr', NAMES, self.state, self.state,
                          self.limits, self.poses)
        _write_xml(output / 'problem.xml', visual)
        with _kautham_server(output) as call:
            call(srv.OpenProblem, problem=str(output / 'problem.xml'), dir=[str(output) + '/'])
            self.native_names = list(call(srv.PathDofNames).dofnames)
        if set(self.native_names) != set(NAMES):
            raise ValueError(f'Unexpected Kautham model joint names: {self.native_names}')

    def _playback(self, names, points):
        kind = 'Transfer' if self.holding else 'Transit'
        if self.block is None or self.block.tag != kind:
            kwargs = {'object': self.holding, 'robot': 'fadar', 'link': WRIST} if self.holding else {}
            self.block = ET.SubElement(self.task, kind, kwargs)
        for point in points:
            whole = {**self.state, **dict(zip(names, point))}
            # Kautham 5.4's TaskFile loader reads a seven-value SE3 prefix even
            # for fixed-root URDFs. All planar motions live in named FADAR joints.
            ET.SubElement(self.block, 'Conf').text = _numbers([0, 0, 0, 0, 0, 0, 1,
                                                             *(whole[n] for n in self.native_names)])

    def motion(self, label, active, targets):
        start = self.state.copy()
        goal = {**start, **dict(zip(active, targets))}
        if all(abs(start[n] - goal[n]) < 1e-7 for n in active):
            return
        prefix = f'{len(self.segments):02d}_{label}'
        cntr = prefix + '.cntr'
        problem = self.output / (prefix + '.xml')
        _controls(self.output / cntr, active, start, self.limits)
        root = _problem(self.template, cntr, active, start, goal, self.limits, self.poses)
        _write_xml(problem, root)
        # Kautham 5.4 retains native allocations across OpenProblem calls.
        # Each refinement has an independent query and all obstacle poses in XML.
        # Reap its worker before opening the next world, including on exceptions.
        with _kautham_server(self.output) as call:
            points, peak_tilt = self.solve_motion(call, label, active, start, goal, problem)
        self._playback(active, points)
        self.state = goal
        segment = {'name': label, 'operation': 'arm' if active == ARM else 'base',
                   'joint_names': active, 'waypoints': points, 'problem': problem.name}
        if active == ARM:
            segment['side'] = 'left'
        if self.holding:
            segment['peak_carried_tilt_deg'] = float(np.degrees(peak_tilt))
        self.segments.append(segment)

    def solve_motion(self, call, label, active, start, goal, problem):
        call(srv.OpenProblem, problem=str(problem), dir=[str(self.output) + '/'])
        controls = lambda state: [normalize(n, state[n], self.limits) for n in active]
        call(srv.SetRobotsConfig, controls=controls(start))
        glass_axis_in_tcp = None
        if self.holding:
            call(srv.AttachObstacle2RobotLink, obstacle_name=self.holding, robot_name='fadar', robot_link_name=WRIST)
            glass_axis = Rotation.from_quat(self.poses[self.holding][3:]).as_matrix()[:, 2]
            glass_axis_in_tcp = _world_tcp(self.kinematics, start)[:3, :3].T @ glass_axis

        def check(values, where):
            reply = call(srv.CheckCollision, config=values)
            if not reply.collisionfree:
                raise ValueError(f'{label} {where}: {reply.msg}')
        check(controls(start), 'start')
        check(controls(goal), 'goal')
        call(srv.SetControlQuery, 'SetQueryByControlName', control_names=active,
                  init=controls(start), goal=controls(goal))
        if not call(srv.Solve).is_solved:
            raise RuntimeError(f'Kautham did not solve {label}')
        path = call(srv.GetPath, only_controlled_joints=True).response
        native = [name for name in self.native_names if name in active]
        data = {'joint_names': native, 'positions': [list(point.v) for point in path]}
        points = validate_path(data, start, goal, self.limits, active).tolist()
        peak_tilt = 0.
        for k, point in enumerate(points):
            state = {**start, **dict(zip(active, point))}
            check(controls(state), f'waypoint {k}')
            if glass_axis_in_tcp is not None:
                up = _world_tcp(self.kinematics, state)[:3, :3] @ glass_axis_in_tcp
                tilt = np.arctan2(np.linalg.norm(up[:2]), up[2])
                if tilt > CARRY_TILT_LIMIT:
                    raise ValueError(f'{label} waypoint {k}: glass tilts {np.degrees(tilt):.2f} degrees')
                peak_tilt = max(peak_tilt, tilt)
        call(srv.SetRobotsConfig, controls=controls(goal))
        if self.holding:
            self.poses[self.holding] = _pose(call, self.holding)
            if np.linalg.norm(np.asarray(self.poses[self.holding][:3]) - _grasped_center(self.kinematics, goal, self.grasp_height)) > POSE_TOLERANCE:
                raise ValueError(f'Attached glass does not follow the FADAR TCP in {label}: {self.poses[self.holding]}')
            call(srv.DetachObstacle, obstacle_name=self.holding)
        return points, peak_tilt

    def section_motion(self, name, section):
        target = self.scene['sections'][section]
        if target['station'] != self.station:
            raise ValueError(f'{section} is not at {self.station}')
        dock = np.asarray(target['dock'])
        stage = dock.copy()
        stage[:2] -= .43 * np.asarray(self.scene['stations'][self.station]['normal'])
        relative = rotation([0., 0., 1.], -dock[2]) @ (
            np.asarray(target['center']) - [*dock[:2], 0.]) + [0., 0., self.grasp_height]
        above = relative + [0., 0., .04]
        if name == 'approach_section':
            self.motion('stage_' + section, BASE, stage)
            # Set the hand height in the aisle before entering a shelf opening.
            self.reach_upright('pregrasp_' + section, above)
            self.motion('dock_' + section, BASE, dock)
            self.reach_upright('approach_' + section, relative)
        else:
            self.reach_upright('lift_' + section, above)
            self.motion('undock_' + section, BASE, stage)
            if not self.holding:
                self.motion('stow_' + section, ARM, HOME)

    def reach_upright(self, label, target):
        start = np.asarray([self.state[n] for n in ARM])
        source = self.kinematics.fk(start)[:3, 3]
        # Short Cartesian increments limit tilt during transitions between the
        # original upper shelf and the serving counter. Each is solved by OMPL.
        steps = max(1, int(np.ceil(np.linalg.norm(target - source) / .12))) if self.holding else 1
        seed = start
        for i in range(1, steps + 1):
            point = source + (target - source) * i / steps
            seed = self.kinematics.ik(point, seed, self.limits)
            self.motion(f'{label}_{i}' if steps > 1 else label, ARM, seed)

    def apply(self, action):
        name, args = action['name'], action['args']
        if name == 'move':
            if args[-2] != self.station:
                raise ValueError(f'Wrong departure station: {action}')
            self.motion('move_' + args[-1], BASE, self.scene['stations'][args[-1]]['base'])
            self.station = args[-1]
        elif name in ('approach_section', 'retractarm'):
            if args[1] != 'left-hand':
                raise ValueError(f'Unsupported hand: {action}')
            self.section_motion(name, args[-1])
        elif name in ('pick', 'place'):
            picking = name == 'pick'
            glass = args[2]
            section = self.scene['sections'][args[-1]]
            if (self.station != section['station'] or glass not in self.poses or
                    (self.holding is not None if picking else self.holding != glass)):
                raise ValueError(f'Invalid grasp state at {action}')
            pose = self.poses[glass]
            if (np.linalg.norm(np.asarray(pose[:3]) - section['center']) > POSE_TOLERANCE or
                    np.linalg.norm(_grasped_center(self.kinematics, self.state, self.grasp_height) - pose[:3]) > POSE_TOLERANCE):
                raise ValueError(f'TCP and {glass} are not at {args[-1]}: {pose}')
            self.holding = glass if picking else None
            self.segments.append({'name': f'{name}_{glass}_{args[-1]}', 'operation': 'grasp' if picking else 'release',
                                  'side': 'left', 'object': glass, 'section': args[-1], 'pose': list(pose)})
        elif name == 'prepare_drink':
            self.segments.append({'name': f'{name}_{args[1]}', 'operation': 'prepare', 'object': args[1],
                                  'section': args[-1], 'station': self.scene['sections'][args[-1]]['station']})
        elif name == 'serve_order':
            self.segments.append({'name': f'serve_{args[3]}', 'operation': 'serve', 'object': args[1],
                                  'section': args[2], 'order': args[3]})
        elif name == 'start_next_order':
            return
        else:
            raise ValueError(f'Unknown bartender action: {name}')


def plan(scene, actions, output):
    """Return position waypoints in metres/radians, planning only in a private Kautham server."""
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    planner = _Plan(scene, output)
    for action in actions:
        planner.apply(action)
    if planner.holding:
        raise ValueError('Symbolic plan ended with the glass still held')
    _write_xml(output / 'task.xml', planner.task)
    result = {'frame': scene['frame'], 'scene_sha256': scene_signature(scene), 'planner': 'Kautham/omplRRTConnect', 'segments': planner.segments,
              'gui_problem': 'problem.xml', 'gui_task': 'task.xml', 'final_glass_poses': planner.poses,
              'orders': [{'object': s['object'], 'section': s['section']} for s in planner.segments
                         if s['operation'] == 'serve']}
    (output / 'geometry.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    return result
