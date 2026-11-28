"""Verify named multi-glass manipulation before the first controller goal."""
import json
from pathlib import Path

import pytest

from fadar_bartender import scene_signature
from fadar_bartender.execution import load_plan


@pytest.fixture
def scene():
    return json.loads((Path(__file__).resolve().parents[1] / 'config/bar.json').read_text())


def service(scene, name, shelf, target, order):
    def step(op, section):
        result = {'name': f'{op}_{name}_{section}', 'operation': op, 'section': section, 'object': name}
        if op in ('grasp', 'release'):
            result.update(side='left', pose=[*scene['sections'][section]['center'], 0, 0, 0, 1])
        if op == 'serve':
            result['order'] = order
        return result
    prep = 'prep-section1'
    return [step('grasp', shelf), step('release', prep), step('prepare', prep),
            step('grasp', prep), step('release', target), step('serve', target)]


def plan(scene):
    return {
        'frame': 'odom', 'scene_sha256': scene_signature(scene),
        'orders': [{'object': 'glass1', 'section': 'table4-right'}, {'object': 'glass2', 'section': 'table3-left'}],
        'segments': [*service(scene, 'glass1', 'shelf_1', 'table4-right', 'order1'),
                     *service(scene, 'glass2', 'shelf_2', 'table3-left', 'order2')],
    }


def load(tmp_path, scene, document):
    path = tmp_path / 'plan.json'
    path.write_text(json.dumps(document))
    return load_plan(path, scene)


def test_accepts_separate_glasses_at_left_and_right_sections(scene, tmp_path):
    document = plan(scene)
    assert load(tmp_path, scene, document) == document['segments']


def test_disallows_picking_up_a_previous_delivery(scene, tmp_path):
    document = plan(scene)
    document['segments'][6].update(object='glass1')
    with pytest.raises(ValueError, match='unavailable'):
        load(tmp_path, scene, document)


def test_rejects_prior_layout_and_out_of_order_delivery(scene, tmp_path):
    document = plan(scene)
    document['scene_sha256'] = 'old bar'
    with pytest.raises(ValueError, match='regenerate'):
        load(tmp_path, scene, document)
    document = plan(scene)
    document['orders'].reverse()
    with pytest.raises(ValueError, match='sequence'):
        load(tmp_path, scene, document)


def test_rejects_goal_from_another_table(scene, tmp_path):
    document = plan(scene)
    document['segments'][-2]['pose'][0] += 0.1
    with pytest.raises(ValueError, match='target disagrees'):
        load(tmp_path, scene, document)


def test_moveit_keeps_other_glasses_and_interior_collidable(scene):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AllowedCollisionMatrix
    from fadar_bartender.moveit_scene import BarPlanningScene

    # Inspect the same planning-scene messages that will go to move_group.
    # Planning-scene updates are diffs, so empty updates must preserve prior IDs.
    class Node:
        def create_client(self, *_):
            return None

    model = BarPlanningScene(Node(), scene)
    updates = []
    model.submit = updates.append
    model.install({glass['name']: Pose() for glass in scene['glasses']})
    ids = {obj.id for obj in updates[-1].world.collision_objects}
    assert {'glass1', 'glass2', 'glass3', 'glass4'} <= ids
    pairs = []

    def contacts(changes):
        pairs.extend(changes)
        return AllowedCollisionMatrix()

    model.contacts = contacts
    model.select_glass('glass1', 'left')
    model.contact_support('shelf_1')
    model.contact_support(None)
    model.select_glass('glass2', 'left')
    assert ('glass1', scene['sections']['shelf_1']['support'] + '_surface', True) in pairs
    assert ('glass1', scene['sections']['shelf_1']['support'], True) not in pairs
    assert ('glass1', 'left_fr3v2_hand', False) in pairs
    assert ('glass2', 'left_fr3v2_hand', True) in pairs
    assert not any(name == 'glass3' for name, _, _ in pairs)
