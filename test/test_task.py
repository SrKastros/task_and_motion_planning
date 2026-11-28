import json
from pathlib import Path
import re

import pytest

from fadar_bartender.task import solve_orders, solve_task, validate_task

PDDL = Path(__file__).resolve().parents[1] / 'pddl'


def test_serves_filled_glass_at_table2():
    actions = solve_task()
    assert any(step['name'] == 'prepare_drink' for step in actions)
    assert {'name': 'place', 'args': ['fadar', 'left-hand', 'glass1', 'table2-left']} in actions
    assert validate_task(actions) == actions


def test_required_retraction_and_fill():
    actions = solve_task()
    first_retract = next(i for i, action in enumerate(actions) if action['name'] == 'retractarm')
    with pytest.raises(ValueError, match='arm-retracted'):
        validate_task(actions[:first_retract] + actions[first_retract + 1:])
    with pytest.raises(ValueError, match='glass-filled'):
        validate_task([action for action in actions if action['name'] != 'prepare_drink'])


def test_disconnected_table_has_no_plan(tmp_path):
    unreachable = tmp_path / 'unreachable.pddl'
    original = (PDDL / 'serve-table2.pddl').read_text()
    unreachable.write_text(re.sub(r'\(connected [^\s)]+ table2\)', '', original))
    with pytest.raises(ValueError, match='No symbolic plan'):
        solve_task(unreachable)


@pytest.mark.parametrize('count', [3, 4])
def test_symbolic_orders(count):
    problem = PDDL / f'serve-{count}-tables.pddl'
    actions = solve_task(problem)
    assert {step['args'][1] for step in actions if step['name'] == 'prepare_drink'} == {
        f'glass{i}' for i in range(1, count + 1)
    }
    assert validate_task(actions, problem) == actions

def test_orders_keep_the_requested_sequence_and_each_glass(tmp_path):
    scene = json.loads((PDDL.parent / 'config/bar.json').read_text())
    sections = ['table4-right', 'table2-left', 'table3-right', 'table1-left']
    path = tmp_path / 'orders.pddl'
    actions = solve_orders(scene, sections, problem_path=path)
    assert validate_task(actions, path) == actions
    serves = [step for step in actions if step['name'] == 'serve_order']
    assert [(step['args'][1], step['args'][2]) for step in serves] == [
        (f'glass{i}', section) for i, section in enumerate(sections, 1)]
    delivered = set()
    for step in actions:
        if step['name'] == 'serve_order':
            delivered.add(step['args'][1])
        elif step['name'] == 'pick':
            assert step['args'][2] not in delivered


@pytest.mark.parametrize('sections', [[], ['prep-section1'], ['table5-left'],
                                      ['table1-left', 'table1-left'],
                                      ['table1-left', 'table2-left', 'table3-left', 'table4-left', 'table1-right']])
def test_rejects_invalid_orders(sections):
    scene = json.loads((PDDL.parent / 'config/bar.json').read_text())
    with pytest.raises(ValueError):
        solve_orders(scene, sections)
