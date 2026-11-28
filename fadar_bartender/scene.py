"""Compose bar fixtures and a free glass into the installed FADAR simulation."""

import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fadar_sim_common.models import HOME, prepare as prepare_robot, write_xml

SHARE = Path(get_package_share_directory("fadar_bartender"))


def numbers(values):
    return " ".join(format(v, ".10g") for v in values)


def element(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if text is not None:
        node.text = str(text)
    return node


def add_mujoco(root, bar, glass_mesh, environment_mesh):
    world = root.find("worldbody")
    assets = root.find("asset")
    element(assets, "mesh", name="original_bar", file=str(environment_mesh))
    element(
        world,
        "geom",
        name="original_bar_visual",
        type="mesh",
        mesh="original_bar",
        contype="0",
        conaffinity="0",
        rgba=".65 .58 .49 1",
    )
    for item in bar["fixtures"]:
        element(
            world,
            "geom",
            name=item["name"],
            type="box",
            group="3",
            rgba="0 0 0 0",
            pos=numbers(item["center"]),
            size=numbers(x / 2 for x in item["size"]),
        )
    glass = bar["glass"]
    radius, height = glass["radius"], glass["height"]
    element(
        assets,
        "mesh",
        name="bar_glass",
        file=str(glass_mesh),
        scale=numbers([2 * radius, 2 * radius, height]),
    )
    home = root.find("keyframe/key[@name='home']")
    free_joint_positions = []
    for instance in bar["glasses"]:
        name = instance["name"]
        center = bar["sections"][instance["initial_section"]]["center"]
        body = element(world, "body", name=name, pos=numbers(center))
        element(body, "freejoint", name=name + "_free")
        element(
            body,
            "geom",
            type="cylinder",
            name=name + "_collision",
            mass="0.06",
            size=numbers([radius, height / 2]),
            group="3",
            rgba="0 0 0 0",
        )
        element(
            body,
            "geom",
            mesh="bar_glass",
            type="mesh",
            mass="0",
            contype="0",
            conaffinity="0",
            rgba=".18 .75 .91 .88",
        )
        # Vertical grasp: TCP +Z points down, the glass's local +Z points up.
        site = name + "_grasp_site"
        element(
            body,
            "site",
            name=site,
            pos=numbers([0, 0, glass["grasp_offset_z"]]),
            quat="0 1 0 0",
            size=".001",
            rgba="0 0 0 0",
        )
        element(
            root.find("equality"),
            "weld",
            name=name + "_weld",
            active="false",
            site1="left_fr3v2_hand_tcp_site",
            site2=site,
            solref=".01 1",
        )
        free_joint_positions.extend([*center, 1, 0, 0, 0])
    home.set("qpos", home.get("qpos") + " " + numbers(free_joint_positions))
    # Controller activation can take several simulated seconds. Hold the arms
    # at the keyframe until both trajectory controllers capture their references.
    for side in ("left", "right"):
        for i, home in enumerate(HOME, 1):
            joint = f"{side}_fr3v2_joint{i}"
            ref = float(
                root.find(f".//worldbody//joint[@name='{joint}']").get("ref", 0)
            )
            element(
                root.find("equality"),
                "joint",
                name="startup_" + joint,
                joint1=joint,
                polycoef=numbers([home - ref, 0, 0, 0, 0]),
                solref=".002 1",
                solimp=".9999 .9999 .001",
            )
    root.find("statistic").attrib.update(center="0.1 0 .85", extent="4.7")
    root.find("visual/global").attrib.update(elevation="-55", azimuth="45")


def gz_shape(link, kind, name, form, dimensions, color=None):
    item = element(link, kind, name=name)
    shape = element(element(item, "geometry"), form)
    for tag, value in dimensions.items():
        element(shape, tag, value)
    if color:
        material = element(item, "material")
        for tag in ("diffuse", "ambient"):
            element(material, tag, numbers(color))


def add_gazebo_glass(world, instance, bar, glass_mesh):
    glass = bar["glass"]
    center = bar["sections"][instance["initial_section"]]["center"]
    model = element(world, "model", name=instance["name"])
    element(model, "pose", numbers([*center, 0, 0, 0]))
    link = element(model, "link", name="glass")
    radius, height, mass = glass["radius"], glass["height"], 0.06
    inertial = element(link, "inertial")
    element(inertial, "mass", mass)
    inertia = element(inertial, "inertia")
    for tag, value in [
        ("ixx", mass * (3 * radius**2 + height**2) / 12),
        ("iyy", mass * (3 * radius**2 + height**2) / 12),
        ("izz", mass * radius**2 / 2),
    ]:
        element(inertia, tag, value)
    gz_shape(
        link,
        "collision",
        "glass_collision",
        "cylinder",
        {"radius": radius, "length": height},
    )
    gz_shape(
        link,
        "visual",
        "glass_visual",
        "mesh",
        {
            "uri": glass_mesh.as_uri(),
            "scale": numbers([2 * radius, 2 * radius, height]),
        },
        [0.18, 0.75, 0.91, 0.88],
    )


def add_gazebo(root, bar, glass_mesh, environment_mesh):
    world = root.find("world")
    model = element(world, "model", name="original_bar")
    element(model, "static", "true")
    link = element(model, "link", name="bar")
    gz_shape(
        link,
        "visual",
        "original_bar_visual",
        "mesh",
        {"uri": environment_mesh.as_uri()},
        [0.65, 0.58, 0.49, 1],
    )
    for item in bar["fixtures"]:
        collision = element(link, "collision", name=item["name"])
        element(collision, "pose", numbers([*item["center"], 0, 0, 0]))
        shape = element(element(collision, "geometry"), "box")
        element(shape, "size", numbers(item["size"]))
    for instance in bar["glasses"]:
        add_gazebo_glass(world, instance, bar, glass_mesh)
    plugin = (
        Path(get_package_prefix("fadar_bartender")) / "lib/libbartender_gazebo_glass.so"
    )
    grasp_plugin = element(
        world, "plugin", name="fadar_bartender::GazeboGlass", filename=str(plugin)
    )
    element(grasp_plugin, "grasp_offset_z", bar["glass"]["grasp_offset_z"])
    for instance in bar["glasses"]:
        element(grasp_plugin, "glass_name", instance["name"])


def prepare(engine, cache, gui):
    original = prepare_robot(
        engine, cache, gui=gui, controller="trajectory", platform_mode="kinematic"
    )
    manifest = json.loads(original.read_text())
    bar_path = SHARE / "config/bar.json"
    glass_mesh = (SHARE / "meshes/glass.stl").resolve()
    bar = json.loads(bar_path.read_text())
    environment_mesh = (SHARE / bar["environment_mesh"]).resolve(strict=True)
    signature = hashlib.sha256(
        original.read_bytes()
        + Path(__file__).read_bytes()
        + bar_path.read_bytes()
        + str(glass_mesh).encode()
        + str(environment_mesh).encode()
        + glass_mesh.read_bytes()
        + environment_mesh.read_bytes()
    ).hexdigest()[:16]
    out = Path(cache).expanduser().resolve() / ("bartender_" + signature)
    out.mkdir(parents=True, exist_ok=True)
    result = out / "manifest.json"
    with (out / ".lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if result.exists():
            return result
        scene = ET.parse(manifest["scene"]).getroot()
        description = ET.parse(manifest["urdf"]).getroot()
        config = yaml.safe_load(Path(manifest["controllers"]).read_text())
        world_path = out / Path(manifest["scene"]).name
        if engine == "mujoco":
            add_mujoco(scene, bar, glass_mesh, environment_mesh)
            description.find(".//hardware/param[@name='mujoco_model']").text = str(
                world_path
            )
            config["/**"]["ros__parameters"]["mujoco_plugins"]["bartender"] = {
                "type": "fadar_bartender/MujocoGlass"
            }
        else:
            add_gazebo(scene, bar, glass_mesh, environment_mesh)
            scene.find(
                ".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters"
            ).text = str(out / "controllers.yaml")
        write_xml(scene, world_path)
        write_xml(description, out / "robot.urdf")
        (out / "controllers.yaml").write_text(yaml.safe_dump(config))
        manifest.update(
            scene=str(world_path),
            urdf=str(out / "robot.urdf"),
            controllers=str(out / "controllers.yaml"),
        )
        result.write_text(json.dumps(manifest, indent=2))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--engine", choices=["mujoco", "gazebo"], required=True)
    parser.add_argument("--cache", required=True)
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    print(prepare(args.engine, args.cache, args.gui))
