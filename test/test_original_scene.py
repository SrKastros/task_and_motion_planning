"""Regression checks for the original Blender room and its PDDL support surfaces."""

import json
from pathlib import Path
import struct

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
BAR = json.loads((ROOT / "config/bar.json").read_text())


@pytest.fixture(scope="module")
def triangles():
    data = (ROOT / BAR["environment_mesh"]).read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    # Binary STL stores a normal, three vertices and an attribute per triangle.
    facets = np.frombuffer(
        data,
        offset=84,
        count=count,
        dtype=[("normal", "<3f4"), ("v", "<f4", (3, 3)), ("attr", "<u2")],
    )
    return facets["v"].astype(float)


def surface_heights(tris, x, y):
    """Intersect a vertical line with the triangles' upward-facing surfaces."""
    a, b, c = tris.transpose(1, 0, 2)
    u, v = b - a, c - a
    determinant = np.cross(u, v)[:, 2]
    candidates = determinant > 1e-8
    a, u, v, determinant = (
        a[candidates],
        u[candidates],
        v[candidates],
        determinant[candidates],
    )
    dx, dy = x - a[:, 0], y - a[:, 1]
    s = (dx * v[:, 1] - dy * v[:, 0]) / determinant
    t = (u[:, 0] * dy - u[:, 1] * dx) / determinant
    inside = (s >= -1e-8) & (t >= -1e-8) & (s + t <= 1 + 1e-8)
    return (a[:, 2] + s * u[:, 2] + t * v[:, 2])[inside]


def test_original_room_scale_and_location(triangles):
    np.testing.assert_allclose(
        triangles.min(axis=(0, 1)), [-3, -3.29466, -0.01260], atol=0.00002
    )
    np.testing.assert_allclose(
        triangles.max(axis=(0, 1)), [3.21343, 3.19191, 2.03674], atol=0.00002
    )


@pytest.mark.parametrize("name", list(BAR["sections"]))
def test_each_section_has_a_matching_visible_and_physical_support(name, triangles):
    section = BAR["sections"][name]
    x, y, z = section["center"]
    expected_top = z - BAR["glass"]["height"] / 2
    support = next(
        item for item in BAR["fixtures"] if item["name"] == section["support"]
    )
    center = np.array(support["center"])
    half = np.array(support["size"]) / 2
    # The whole glass base fits on the physical primitive used by both engines.
    assert np.all(
        abs(np.array([x, y]) - center[:2]) + BAR["glass"]["radius"] <= half[:2]
    )
    assert center[2] + half[2] == pytest.approx(expected_top, abs=0.0001)
    # The serving counter has a slight bevel. Its flat contact primitive stays
    # within one centimetre of the original visible tabletop at the target.
    heights = surface_heights(triangles, x, y)
    assert len(heights) and min(abs(heights - expected_top)) < 0.01
