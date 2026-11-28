from pathlib import Path

import pytest

from fadar_bartender.task import solve_task, validate_task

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
    unreachable.write_text(original.replace('(connected home table2)', ''))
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
