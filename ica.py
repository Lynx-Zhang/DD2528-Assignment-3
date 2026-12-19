"""ICA path planner for Assignment 4, Task 2.

One country holds two middle cells per robot, one on the leg to the pickup and
one on the leg to the goal. Dijkstra (RouteComputing) turns those cells into a
single route, so a new population is a new set of middle cells. The cost is
total length plus a penalty for cells shared by robots and a larger penalty for
cells where a robot without a task is parked.
"""

import random

POPULATION = 80
IMPERIALISTS = 4
DECADES = 60
ASSIMILATION_P = 0.8
BETA = 1.5
REVOLUTION_P = 0.2
XI = 0.1
SHARE_WEIGHT = 3
PARKED_WEIGHT = 100
SEED = 0


def plan_routes(robot_states, tasks, path_database, parked_cells=()):
    """Return one remaining route per active robot.

    robot_states and tasks are both keyed by robot id. A route starts at the
    robot's current cell, ends at the task goal, and visits the pickup cell
    when the box has not been picked up yet. parked_cells holds the cells of
    robots without a task; a route only passes them when no other route fits.
    """
    robot_ids = sorted(robot_states)
    if not robot_ids:
        return {}

    parked = frozenset(parked_cells)
    free_cells = _free_cells(path_database)
    direct = tuple(cell for robot_id in robot_ids for cell in _direct_middles(tasks[robot_id]))
    rng = random.Random(SEED)
    countries = [_evaluate(direct, robot_ids, robot_states, tasks, path_database, parked)]
    while len(countries) < POPULATION:
        waypoints = tuple(rng.choice(free_cells) for _ in direct)
        countries.append(_evaluate(waypoints, robot_ids, robot_states, tasks, path_database, parked))

    empires = _form_empires(countries)
    for _ in range(DECADES):
        if len(empires) < 2:
            break
        for empire in empires:
            _assimilate(empire, robot_ids, robot_states, tasks, path_database, parked, rng)
            _swap_if_colony_is_better(empire)
        _compete(empires)

    best = min(countries, key=lambda country: country["cost"])
    for empire in empires:
        best = min([best, empire["imperialist"], *empire["colonies"]], key=lambda country: country["cost"])
    if best["cost"] == float("inf"):
        best = countries[0]
    return {robot_id: list(path) for robot_id, path in zip(robot_ids, best["paths"])}


def route_cost(paths):
    """Return total length, shared-cell count and cost for routes already built."""
    length = sum(max(len(path) - 1, 0) for path in paths)
    seen = {}
    for path in paths:
        for cell in set(path):
            seen[cell] = seen.get(cell, 0) + 1
    shared = sum(count - 1 for count in seen.values() if count > 1)
    return length, shared, length + SHARE_WEIGHT * shared


def _direct_middles(task):
    return task["start"], task["goal"]


def _free_cells(path_database):
    territory = path_database.warehouse.territory
    return [cell for cell in range(len(territory)) if path_database.warehouse.is_free(cell)]


def _segment(path_database, start, end):
    if start == end:
        return [start]
    return [int(cell) for cell in path_database.get_route(start, end)]


def _join(parts):
    path = []
    for part in parts:
        if not path:
            path.extend(part)
        elif path[-1] == part[0]:
            path.extend(part[1:])
        else:
            path.extend(part)
    return path


def _build_path(position, task, middles, path_database):
    before, after = middles
    if task["picked_up"]:
        stops = [position, after, task["goal"]]
    else:
        stops = [position, before, task["start"], after, task["goal"]]
    return _join([_segment(path_database, a, b) for a, b in zip(stops, stops[1:])])


def _reaches_goal_once(path, task):
    # WMS marks the task DONE the first time a loaded robot stands on the goal.
    loaded_from = 0 if task["picked_up"] else path.index(task["start"])
    return task["goal"] not in path[loaded_from:-1]


def _evaluate(waypoints, robot_ids, robot_states, tasks, path_database, parked):
    paths = []
    feasible = True
    for index, robot_id in enumerate(robot_ids):
        state = robot_states[robot_id]
        task = tasks[robot_id]
        middles = waypoints[2 * index : 2 * index + 2]
        path = _build_path(state["position"], task, middles, path_database)
        if len(path) - 1 > state["battery"] or not _reaches_goal_once(path, task):
            feasible = False
        paths.append(path)
    length, shared, cost = route_cost(paths)
    blocked = sum(cell in parked for path in paths for cell in path[1:])
    return {
        "waypoints": tuple(waypoints),
        "paths": paths,
        "cost": cost + PARKED_WEIGHT * blocked if feasible else float("inf"),
    }


def _form_empires(countries):
    ranked = sorted(countries, key=lambda country: country["cost"])
    count = min(IMPERIALISTS, len(ranked))
    empires = [{"imperialist": country, "colonies": []} for country in ranked[:count]]
    for index, colony in enumerate(ranked[count:]):
        empires[index % count]["colonies"].append(colony)
    return empires


def _step_toward(path_database, start, end, rng):
    route = _segment(path_database, start, end)
    if len(route) == 1:
        return start
    jump = int(rng.random() * BETA * (len(route) - 1))
    jump = min(max(jump, 1), len(route) - 1)
    return route[jump]


def _assimilate(empire, robot_ids, robot_states, tasks, path_database, parked, rng):
    target = empire["imperialist"]["waypoints"]
    updated = []
    for colony in empire["colonies"]:
        waypoints = list(colony["waypoints"])
        for index in range(len(waypoints)):
            if rng.random() < ASSIMILATION_P:
                waypoints[index] = _step_toward(path_database, waypoints[index], target[index], rng)
            if rng.random() < REVOLUTION_P:
                waypoints[index] = rng.choice(_free_cells(path_database))
        updated.append(_evaluate(tuple(waypoints), robot_ids, robot_states, tasks, path_database, parked))
    empire["colonies"] = updated


def _swap_if_colony_is_better(empire):
    for index, colony in enumerate(empire["colonies"]):
        if colony["cost"] < empire["imperialist"]["cost"]:
            empire["colonies"][index] = empire["imperialist"]
            empire["imperialist"] = colony


def _empire_cost(empire):
    if not empire["colonies"]:
        return empire["imperialist"]["cost"]
    average = sum(colony["cost"] for colony in empire["colonies"]) / len(empire["colonies"])
    return empire["imperialist"]["cost"] + XI * average


def _compete(empires):
    if len(empires) < 2:
        return
    weakest = max(empires, key=_empire_cost)
    strongest = min(empires, key=_empire_cost)
    if weakest is strongest or not weakest["colonies"]:
        return
    lost = max(weakest["colonies"], key=lambda colony: colony["cost"])
    weakest["colonies"].remove(lost)
    strongest["colonies"].append(lost)
    if not weakest["colonies"]:
        empires.remove(weakest)
        strongest["colonies"].append(weakest["imperialist"])


def _check(robot_states, tasks, routes):
    errors = []
    for robot_id, route in routes.items():
        state = robot_states[robot_id]
        task = tasks[robot_id]
        if not route:
            errors.append(robot_id + " has an empty route")
        elif route[0] != state["position"]:
            errors.append(robot_id + " does not start at the current cell")
        elif route[-1] != task["goal"]:
            errors.append(robot_id + " does not end at the goal")
        elif not task["picked_up"] and task["start"] not in route:
            errors.append(robot_id + " misses the pickup cell")
        elif len(route) - 1 > state["battery"]:
            errors.append(robot_id + " exceeds the remaining battery")
    return errors


def _cell_at(path, step):
    return path[min(step, len(path) - 1)]


def _timed_conflicts(robot_ids, paths):
    """List meetings when every robot moves one cell per step without waiting."""
    conflicts = []
    for step in range(1, max(len(path) for path in paths)):
        for a in range(len(paths)):
            for b in range(a + 1, len(paths)):
                now_a, now_b = _cell_at(paths[a], step), _cell_at(paths[b], step)
                before_a, before_b = _cell_at(paths[a], step - 1), _cell_at(paths[b], step - 1)
                pair = robot_ids[a] + "/" + robot_ids[b]
                if now_a == now_b:
                    conflicts.append("step " + str(step) + " " + pair + " same cell " + str(now_a))
                elif now_a == before_b and now_b == before_a and now_a != before_a:
                    conflicts.append(
                        "step " + str(step) + " " + pair + " head-on " + str(before_a) + "<->" + str(before_b)
                    )
    return conflicts


def _show(title, robot_states, tasks, path_database, parked_cells):
    print("\n===== " + title + " =====")
    robot_ids = sorted(robot_states)
    direct = []
    for robot_id in robot_ids:
        task = tasks[robot_id]
        direct.append(_build_path(robot_states[robot_id]["position"], task, _direct_middles(task), path_database))
    planned = plan_routes(robot_states, tasks, path_database, parked_cells)
    print("parked robots at: " + (", ".join(str(cell) for cell in parked_cells) or "none"))
    ica_paths = [planned[robot_id] for robot_id in robot_ids]
    for robot_id, before, after in zip(robot_ids, direct, ica_paths):
        label = robot_id + " " + tasks[robot_id]["id"]
        print(label + " direct " + str(before))
        print(label + " ica    " + str(after))
    direct_length, direct_shared, direct_cost = route_cost(direct)
    ica_length, ica_shared, ica_cost = route_cost(ica_paths)
    print(
        "direct: length "
        + str(direct_length)
        + ", shared cells "
        + str(direct_shared)
        + ", cost "
        + str(direct_cost)
    )
    print(
        "ica:    length "
        + str(ica_length)
        + ", shared cells "
        + str(ica_shared)
        + ", cost "
        + str(ica_cost)
    )
    print("direct conflicts: " + (", ".join(_timed_conflicts(robot_ids, direct)) or "none"))
    print("ica conflicts:    " + (", ".join(_timed_conflicts(robot_ids, ica_paths)) or "none"))
    errors = _check(robot_states, tasks, planned)
    print("wms checks:", "ok" if not errors else "; ".join(errors))


if __name__ == "__main__":
    from scenarios import SCENARIOS
    from task_3_dijsktra import RouteComputing
    from wms import KnowledgeBase, Planner, RobotState, Task

    for name, scenario in SCENARIOS.items():
        path_database = RouteComputing(scenario["shelves"])
        scenario_tasks = {
            task_id: Task(task_id, start, goal) for task_id, start, goal in scenario["tasks"]
        }
        kb = KnowledgeBase(path_database.warehouse, scenario_tasks)
        for robot_id, position, battery in scenario["robots"]:
            kb.robotStates[robot_id] = RobotState(robot_id, position, battery)
        Planner(kb, path_database, plan_routes).assign_tasks()

        active_states, active_tasks, parked = {}, {}, []
        for robot_id, state in kb.robotStates.items():
            if state.task_id is not None:
                active_states[robot_id] = state.to_dict()
                active_tasks[robot_id] = scenario_tasks[state.task_id].to_dict()
            else:
                parked.append(state.position)
        _show("scenario " + name + ": " + scenario["title"], active_states, active_tasks, path_database, parked)
        waiting = [task.id for task in scenario_tasks.values() if task.status == "PENDING"]
        if waiting:
            print("not assigned yet (no idle robot has enough battery): " + ", ".join(waiting))
