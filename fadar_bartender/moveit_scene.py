"""Represent the simulator's bar fixtures and measured glass in MoveIt's planning scene."""

from copy import deepcopy
from math import isclose

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

# Only this surface layer may contact an attached glass during pickup/set-down.
# The solid interior of the table remains collision checked on every trajectory.
SUPPORT_LAYER = 0.003


def pose_at(xyz):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.w = 1.0
    return pose


def collision_object(name, kind, dimensions, pose):
    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = "odom"
    obj.primitives = [
        SolidPrimitive(type=kind, dimensions=list(map(float, dimensions)))
    ]
    obj.primitive_poses = [deepcopy(pose)]
    return obj


class BarPlanningScene:
    def __init__(self, node, scene):
        self.node = node
        self.scene = scene
        self.apply_service = node.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.read_service = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.supports = {}
        self.active_support = None
        self.active_glass = None
        self.touch_links = []
        for section, info in scene["sections"].items():
            x, y, z = info["center"]
            bottom = z - scene["glass"]["height"] / 2.0
            for fixture in scene["fixtures"]:
                fx, fy, fz = fixture["center"]
                dx, dy, dz = fixture["size"]
                if (
                    fixture["name"] == info["support"]
                    and abs(x - fx) <= dx / 2.0
                    and abs(y - fy) <= dy / 2.0
                    and isclose(fz + dz / 2.0, bottom, abs_tol=0.001)
                ):
                    self.supports[section] = fixture["name"]
                    break
            else:
                raise ValueError(f"Glass section {section} has no supporting surface")

    def glass(self, name, measured_pose):
        glass = self.scene["glass"]
        return collision_object(
            name,
            SolidPrimitive.CYLINDER,
            [glass["height"], glass["radius"]],
            measured_pose,
        )

    def submit(self, update):
        update.is_diff = True
        update.robot_state.is_diff = True
        response = self.node.call(
            self.apply_service, ApplyPlanningScene.Request(scene=update)
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected the bartender planning-scene update")

    def install(self, measured_poses):
        update = PlanningScene()
        for fixture in self.scene["fixtures"]:
            name = fixture["name"]
            x, y, z = fixture["center"]
            dx, dy, height = fixture["size"]
            if name in self.supports.values():
                top = z + height / 2.0
                update.world.collision_objects.append(
                    collision_object(
                        name + "_surface",
                        SolidPrimitive.BOX,
                        [dx, dy, SUPPORT_LAYER],
                        pose_at([x, y, top - SUPPORT_LAYER / 2.0]),
                    )
                )
                height -= SUPPORT_LAYER
                z -= SUPPORT_LAYER / 2.0
            update.world.collision_objects.append(
                collision_object(
                    name, SolidPrimitive.BOX, [dx, dy, height], pose_at([x, y, z])
                )
            )
        update.world.collision_objects.extend(
            self.glass(name, pose) for name, pose in measured_poses.items()
        )
        self.submit(update)

    def contacts(self, pairs):
        request = GetPlanningScene.Request(
            components=PlanningSceneComponents(
                components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            )
        )
        matrix = self.node.call(
            self.read_service, request
        ).scene.allowed_collision_matrix
        for glass, link, allowed in pairs:
            for name in (glass, link):
                if name in matrix.entry_names:
                    continue
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_names.append(name)
                matrix.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names))
                )
            a, b = matrix.entry_names.index(glass), matrix.entry_names.index(link)
            matrix.entry_values[a].enabled[b] = allowed
            matrix.entry_values[b].enabled[a] = allowed
        return matrix

    def select_glass(self, name, side):
        if name == self.active_glass:
            return
        if self.active_support is not None:
            raise RuntimeError("Cannot change target glass during contact with a table")
        links = [
            f"{side}_fr3v2_{part}" for part in ("hand", "leftfinger", "rightfinger")
        ]
        changes = [(self.active_glass, link, False) for link in self.touch_links]
        changes.extend((name, link, True) for link in links)
        self.submit(PlanningScene(allowed_collision_matrix=self.contacts(changes)))
        self.active_glass = name
        self.touch_links = links

    def contact_support(self, section):
        surface = self.supports[section] + "_surface" if section else None
        if surface == self.active_support:
            return
        changes = []
        if self.active_support:
            changes.append((self.active_glass, self.active_support, False))
        if surface:
            changes.append((self.active_glass, surface, True))
        update = PlanningScene(allowed_collision_matrix=self.contacts(changes))
        self.submit(update)
        self.active_support = surface

    def attached(self, name, side, measured_pose, attached):
        if self.active_glass != name:
            raise RuntimeError(
                f"Target glass {self.active_glass} disagrees with attachment {name}"
            )
        update = PlanningScene()
        link = f"{side}_fr3v2_hand_tcp"
        remove = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        if attached:
            # MoveIt removes an attached body from the world automatically.
            body = AttachedCollisionObject(
                link_name=link,
                object=self.glass(name, measured_pose),
                touch_links=[
                    f"{side}_fr3v2_{part}"
                    for part in ("hand", "leftfinger", "rightfinger", "hand_tcp")
                ],
            )
        else:
            body = AttachedCollisionObject(link_name=link, object=remove)
            update.world.collision_objects = [self.glass(name, measured_pose)]
        update.robot_state.attached_collision_objects = [body]
        self.submit(update)
