"""Bake the original Blender scenery into a world-aligned STL in metres.

Run with Blender 4.2 or newer: blender -b --python blender/export_bar.py
"""

from pathlib import Path
import struct

import bpy
from mathutils import Matrix, Vector


HERE = Path(__file__).resolve().parent


def triangles(filename, object_name, placements):
    bpy.ops.wm.open_mainfile(filepath=str(HERE / filename), load_ui=False)
    obj = bpy.data.objects[object_name]
    mesh = obj.data
    mesh.calc_loop_triangles()
    result = []
    for placement in placements:
        transform = placement @ obj.matrix_world
        for triangle in mesh.loop_triangles:
            a, b, c = (transform @ mesh.vertices[i].co for i in triangle.vertices)
            normal = (b - a).cross(c - a)
            if normal.length > 0:
                result.append(struct.pack("<12fH", *normal.normalized(), *a, *b, *c, 0))
    return result


if __name__ == "__main__":
    # The original Kautham problem scales the environment by 50 and the bottles
    # by 2. Undo the scene scale; the Bottle URDF mesh origin is 0.127 in Z.
    faces = triangles("madar_case.blend", "Cube", [Matrix.Identity(4)])
    bottle_scale = 2 / 50
    placements = [
        Matrix.Translation(Vector((2.6, y, 43.5 / 50 + bottle_scale * 0.127)))
        @ Matrix.Scale(bottle_scale, 4)
        for y in (-0.4, -2.0)
    ]
    faces.extend(triangles("Bottle.blend", "Cylinder", placements))
    target = HERE.parent / "meshes/madar_case.stl"
    with target.open("wb") as stream:
        stream.write(b"MADAR bartender original world, metres Z-up".ljust(80, b"\0"))
        stream.write(struct.pack("<I", len(faces)))
        stream.writelines(faces)
    print(f"Exported {len(faces)} triangles to {target}")
