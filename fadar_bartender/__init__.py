"""Shared conventions between Kautham planning and simulator execution."""
from hashlib import sha256
import json
from math import radians

CARRY_TILT_LIMIT = radians(5)


def scene_signature(scene):
    """Identify the physical layout, section poses, glass geometry and docking poses."""
    return sha256(json.dumps(scene, sort_keys=True, separators=(',', ':'),
                             allow_nan=False).encode('utf-8')).hexdigest()
