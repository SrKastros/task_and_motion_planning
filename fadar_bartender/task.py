"""Solve a bartender PDDL problem and replay each grounded STRIPS action."""

import argparse
import json
import os
import subprocess
import sys
from importlib.util import find_spec
from pathlib import Path
import re
import tempfile


def _pddl_files(domain, problem):
    if domain is None or problem is None:
        directory = Path(__file__).resolve().parents[1] / 'pddl'
        if not directory.is_dir():
            from ament_index_python.packages import get_package_share_directory

            directory = Path(get_package_share_directory('fadar_bartender')) / 'pddl'
        domain = domain or directory / 'domain.pddl'
        problem = problem or directory / 'serve-table2.pddl'
    return Path(domain).resolve(), Path(problem).resolve()


def _run_task(domain, problem, actions):
    domain, problem = _pddl_files(domain, problem)
    if find_spec('pyperplan') is None:
        # ROS may run the system Python while ship installs Pyperplan in its venv.
        python = os.environ.get('FADAR_SIM_PYTHON')
        if not python or os.path.abspath(python) == os.path.abspath(sys.executable):
            raise RuntimeError('Install pyperplan from the bartender requirements.txt.')
        command = [python, __file__, '--domain', str(domain), '--problem', str(problem)]
        if actions is not None:
            command.extend(['--validate', '-'])
        completed = subprocess.run(command, input=json.dumps({'actions': actions}),
                                   text=True, capture_output=True)
        if completed.returncode:
            raise ValueError(completed.stderr.strip() or 'Bartender PDDL solver failed')
        return json.loads(completed.stdout)['actions']

    from pyperplan.grounding import ground
    from pyperplan.heuristics.relaxation import hFFHeuristic
    from pyperplan.pddl.parser import Parser
    from pyperplan.search.a_star import greedy_best_first_search

    parser = Parser(str(domain), str(problem))
    # Keep every dynamic precondition and effect for replay, including facts
    # irrelevant to the final goal. The grounder checks static predicates.
    task = ground(parser.parse_problem(parser.parse_domain()), remove_irrelevant_operators=False)
    task.operators.sort(key=lambda operator: operator.name)
    if actions is None:
        solution = greedy_best_first_search(task, hFFHeuristic(task))
        if solution is None:
            raise ValueError(f'No symbolic plan satisfies {task.name}')
        actions = []
        for operator in solution:
            name, *arguments = operator.name[1:-1].split()
            actions.append({'name': name, 'args': arguments})

    operators = {operator.name: operator for operator in task.operators}
    state = task.initial_state
    if not isinstance(actions, list):
        raise ValueError('Expected an ordered list of actions')
    for index, action in enumerate(actions, start=1):
        if (not isinstance(action, dict) or not isinstance(action.get('name'), str)
                or not isinstance(action.get('args'), list)
                or not all(isinstance(arg, str) for arg in action['args'])):
            raise ValueError(f'Step {index} requires a name and an argument list')
        name = '(' + ' '.join([action['name'], *action['args']]) + ')'
        if name not in operators:
            raise ValueError(f'Step {index} is not a grounded action: {name}')
        operator = operators[name]
        if not operator.applicable(state):
            missing = ', '.join(sorted(operator.preconditions - state))
            raise ValueError(f'Step {index} {name} requires {missing}')
        state = operator.apply(state)
    if not task.goal_reached(state):
        missing = ', '.join(sorted(task.goals - state))
        raise ValueError(f'Plan ended without reaching {missing}')
    return actions


def order_problem(scene, destinations):
    """Build a typed STRIPS problem for an ordered list of original bar sections."""
    inventory = scene['glasses']
    sections = scene['sections']
    tables = [name for name in scene['stations'] if re.fullmatch(r'table[1-4]', name)]
    targets = {name for name, data in sections.items()
               if data['station'] in tables and name in (data['station'] + '-left', data['station'] + '-right')}
    if not destinations or len(destinations) > len(inventory):
        raise ValueError(f'Choose between 1 and {len(inventory)} service sections')
    if len(set(destinations)) != len(destinations):
        raise ValueError('Each glass needs its own service section')
    for section in destinations:
        if section not in targets:
            raise ValueError(f'Unknown service section {section!r}. Choose from {", ".join(sorted(targets))}')

    slots = [item['initial_section'] for item in inventory]
    prep = 'prep-section1'
    if prep not in sections or sections[prep]['station'] != 'preparation-table':
        raise ValueError('The original preparation counter requires prep-section1')
    if len(set(slots)) != len(slots) or any(sections[s]['station'] != 'shelf' for s in slots):
        raise ValueError('Each glass requires a distinct slot on the shelf')

    names = [item['name'] for item in inventory]
    locations = ['home', 'shelf', *tables]
    orders = [f'order{i+1}' for i in range(len(destinations))]
    facts = ['(at fadar home)', '(arm-retracted left-hand)', '(arm-retracted right-hand)',
             '(free-hand left-hand)', '(free-hand right-hand)', f'(enabled {names[0]})']
    # Keep the navigation graph of the original travel-to-shelf problem.
    edges = [('home', 'shelf'), ('shelf', 'preparation-table')]
    edges.extend(('home', table) for table in tables)
    edges.extend((a, b) for i, a in enumerate(tables) for b in tables[i+1:])
    for a, b in edges:
        facts.extend([f'(connected {a} {b})', f'(connected {b} {a})'])
    for section, data in sections.items():
        facts.append(f"(section-of {section} {data['station']})")
        if section in {*slots, *targets, prep}:
            facts.append(f'(can-reach left-hand {section})')
        if section not in slots:
            facts.append(f'(section-free {section})')
    for name, slot in zip(names, slots):
        facts.extend([f'(obj-at {name} {slot})', f'(glass-empty {name})'])
    goals = []
    for i, (name, section, order) in enumerate(zip(names, destinations, orders)):
        facts.extend([f'(placement {name} {prep})', f'(placement {name} {section})',
                      f'(requested {order} {name} {section})'])
        if i:
            facts.extend([f'(next-order {orders[i-1]} {order})', f'(pending {order})'])
        goals.extend([f'(served {order})', f'(obj-at {name} {section})', f'(glass-filled {name})'])

    objects = ['fadar - robot', ' '.join(locations) + ' - location',
               ' '.join(sections) + ' - section', ' '.join(names) + ' - glass',
               ' '.join(orders) + ' - order']
    lines = ['; FADAR in the original MADAR bar. Locations and left/right service sections',
             '; follow the travel-to-shelf problem. Each placed order keeps its own glass.',
             '(define (problem bartender-orders)', '  (:domain fadar-bartender)', '  (:objects']
    lines.extend('    ' + obj for obj in objects)
    lines.extend(['  )', '  (:init'])
    lines.extend('    ' + fact for fact in facts)
    lines.extend(['  )', '  (:goal (and'])
    lines.extend('    ' + goal for goal in goals)
    return '\n'.join([*lines, '  )))', ''])


def solve_orders(scene, destinations, *, problem_path=None):
    """Solve requests in order and retain every previously served glass at its goal."""
    problem = order_problem(scene, destinations)
    if problem_path is not None:
        path = Path(problem_path)
        path.write_text(problem)
        return solve_task(path)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'orders.pddl'
        path.write_text(problem)
        return solve_task(path)


def solve_task(problem=None, *, domain=None):
    """Return a verified list of {'name': str, 'args': list[str]} in execution order."""
    return _run_task(domain, problem, None)


def validate_task(actions, problem=None, *, domain=None):
    """Replay a candidate plan against PDDL. Raise ValueError on an invalid step or goal."""
    if actions is None:
        raise ValueError('Expected an ordered list of actions')
    return _run_task(domain, problem, actions)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=Path, help='Domain PDDL (default: FADAR bartender)')
    parser.add_argument('--problem', type=Path, help='Problem PDDL (default: serve-table2)')
    parser.add_argument('--validate', type=argparse.FileType('r'), metavar='PLAN.json',
                        help='Replay a previous JSON plan, or read it from stdin with -')
    args = parser.parse_args()
    try:
        if args.validate:
            actions = validate_task(json.load(args.validate)['actions'], args.problem,
                                    domain=args.domain)
        else:
            actions = solve_task(args.problem, domain=args.domain)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(1, f'{exc}\n')
    print(json.dumps({'actions': actions, 'validated': True}, indent=2))


if __name__ == '__main__':
    main()
