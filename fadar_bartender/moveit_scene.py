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
    obj.primitives = [SolidPrimitive(type=kind, dimensions=list(map(float, dimensions)))]
    obj.primitive_poses = [deepcopy(pose)]
    return obj


class BarPlanningScene:
    def __init__(self, node, scene):
        self.node = node
        self.scene = scene
        self.apply_service = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.read_service = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.supports = {}
        self.active_support = None
        for section, info in scene["sections"].items():
            x, y, z = info["center"]
            bottom = z - scene["glass"]["height"] / 2.0
            for fixture in scene["fixtures"]:
                fx, fy, fz = fixture["center"]
                dx, dy, dz = fixture["size"]
                if (
                    abs(x - fx) <= dx / 2.0
                    and abs(y - fy) <= dy / 2.0
                    and isclose(fz + dz / 2.0, bottom, abs_tol=0.001)
                ):
                    self.supports[section] = fixture["name"]
                    break
            else:
                raise ValueError(f"Glass section {section} has no supporting surface")

    def glass(self, measured_pose):
        glass = self.scene["glass"]
        return collision_object(
            glass["name"],
            SolidPrimitive.CYLINDER,
            [glass["height"], glass["radius"]],
            measured_pose,
        )

    def submit(self, update):
        update.is_diff = True
        update.robot_state.is_diff = True
        response = self.node.call(self.apply_service, ApplyPlanningScene.Request(scene=update))
        if not response.success:
            raise RuntimeError("MoveIt rejected the bartender planning-scene update")

    def install(self, measured_pose, side):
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
                collision_object(name, SolidPrimitive.BOX, [dx, dy, height], pose_at([x, y, z]))
            )
        update.world.collision_objects.append(self.glass(measured_pose))
        # Allow the gripper to touch the glass, retaining the default collision
        # matrix for the rest of FADAR, the bar, and the second arm.
        touch = [f"{side}_fr3v2_{part}" for part in ("hand", "leftfinger", "rightfinger")]
        update.allowed_collision_matrix = self.contacts({link: True for link in touch})
        self.submit(update)

    def contacts(self, changes):
        request = GetPlanningScene.Request(
            components=PlanningSceneComponents(
                components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            )
        )
        matrix = self.node.call(self.read_service, request).scene.allowed_collision_matrix
        name = self.scene["glass"]["name"]
        for link in [name, *changes]:
            if link in matrix.entry_names:
                continue
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_names.append(link)
            matrix.entry_values.append(
                AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names))
            )
        for link, allowed in changes.items():
            a, b = matrix.entry_names.index(name), matrix.entry_names.index(link)
            matrix.entry_values[a].enabled[b] = allowed
            matrix.entry_values[b].enabled[a] = allowed
        return matrix

    def contact_support(self, section):
        surface = self.supports[section] + "_surface" if section else None
        if surface == self.active_support:
            return
        changes = {}
        if self.active_support:
            changes[self.active_support] = False
        if surface:
            changes[surface] = True
        update = PlanningScene(allowed_collision_matrix=self.contacts(changes))
        self.submit(update)
        self.active_support = surface

    def attached(self, side, measured_pose, attached):
        name = self.scene["glass"]["name"]
        update = PlanningScene()
        link = f"{side}_fr3v2_hand_tcp"
        remove = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        if attached:
            # MoveIt removes an attached body from the world automatically.
            body = AttachedCollisionObject(
                link_name=link,
                object=self.glass(measured_pose),
                touch_links=[
                    f"{side}_fr3v2_{part}"
                    for part in ("hand", "leftfinger", "rightfinger", "hand_tcp")
                ],
            )
        else:
            body = AttachedCollisionObject(link_name=link, object=remove)
            update.world.collision_objects = [self.glass(measured_pose)]
        update.robot_state.attached_collision_objects = [body]
        self.submit(update)
