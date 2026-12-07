"""ICA path planner for Assignment 4, Task 2.

One country is one middle cell per robot. Dijkstra (RouteComputing) turns
those cells into a single route, so a new population is a new set of middle
cells. The cost is total length plus a penalty for cells shared by robots.
"""

import random

POPULATION = 40
IMPERIALISTS = 4
DECADES = 30
ASSIMILATION_P = 0.8
BETA = 1.5
REVOLUTION_P = 0.2
XI = 0.1
SHARE_WEIGHT = 3
SEED = 0


def plan_routes(robot_states, tasks, path_database):
    """Return one remaining route per active robot.

    robot_states and tasks are both keyed by robot id. A route starts at the
    robot's current cell, ends at the task goal, and visits the pickup cell
    when the box has not been picked up yet.
    """
    robot_ids = sorted(robot_states)
    if not robot_ids:
        return {}

    free_cells = _free_cells(path_database)
    direct = tuple(_direct_middle(tasks[robot_id]) for robot_id in robot_ids)
    rng = random.Random(SEED)
    countries = [_evaluate(direct, robot_ids, robot_states, tasks, path_database)]
    while len(countries) < POPULATION:
        waypoints = tuple(rng.choice(free_cells) for _ in robot_ids)
        countries.append(_evaluate(waypoints, robot_ids, robot_states, tasks, path_database))

    empires = _form_empires(countries)
    for _ in range(DECADES):
        if len(empires) < 2:
            break
        for empire in empires:
            _assimilate(empire, robot_ids, robot_states, tasks, path_database, rng)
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


def _direct_middle(task):
    return task["goal"]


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


def _build_path(position, task, middle, path_database):
    goal = task["goal"]
    if task["picked_up"]:
        parts = [_segment(path_database, position, middle), _segment(path_database, middle, goal)]
    else:
        pickup = task["start"]
        parts = [
            _segment(path_database, position, pickup),
            _segment(path_database, pickup, middle),
            _segment(path_database, middle, goal),
        ]
    return _join(parts)


def _evaluate(waypoints, robot_ids, robot_states, tasks, path_database):
    paths = []
    feasible = True
    for robot_id, middle in zip(robot_ids, waypoints):
        state = robot_states[robot_id]
        path = _build_path(state["position"], tasks[robot_id], middle, path_database)
        if len(path) - 1 > state["battery"]:
            feasible = False
        paths.append(path)
    length, shared, cost = route_cost(paths)
    return {
        "waypoints": tuple(waypoints),
        "paths": paths,
        "cost": cost if feasible else float("inf"),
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


def _assimilate(empire, robot_ids, robot_states, tasks, path_database, rng):
    target = empire["imperialist"]["waypoints"]
    updated = []
    for colony in empire["colonies"]:
        waypoints = list(colony["waypoints"])
        for index in range(len(waypoints)):
            if rng.random() < ASSIMILATION_P:
                waypoints[index] = _step_toward(path_database, waypoints[index], target[index], rng)
            if rng.random() < REVOLUTION_P:
                waypoints[index] = rng.choice(_free_cells(path_database))
        updated.append(_evaluate(tuple(waypoints), robot_ids, robot_states, tasks, path_database))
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


def _show(title, robot_states, tasks, path_database):
    print("\n===== " + title + " =====")
    robot_ids = sorted(robot_states)
    direct = []
    for robot_id in robot_ids:
        task = tasks[robot_id]
        direct.append(_build_path(robot_states[robot_id]["position"], task, task["goal"], path_database))
    planned = plan_routes(robot_states, tasks, path_database)
    ica_paths = [planned[robot_id] for robot_id in robot_ids]
    for robot_id, before, after in zip(robot_ids, direct, ica_paths):
        print(robot_id + " direct " + str(before))
        print(robot_id + " ica    " + str(after))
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
    errors = _check(robot_states, tasks, planned)
    print("wms checks:", "ok" if not errors else "; ".join(errors))


if __name__ == "__main__":
    from task_3_dijsktra import RouteComputing

    path_database = RouteComputing()
    mission_states = {
        "R1": {"position": 0, "battery": 18, "id": "R1", "task_id": "T1"},
        "R2": {"position": 5, "battery": 16, "id": "R2", "task_id": "T2"},
        "R3": {"position": 36, "battery": 20, "id": "R3", "task_id": "T3"},
        "R4": {"position": 41, "battery": 14, "id": "R4", "task_id": "T4"},
    }
    mission_tasks = {
        "R1": {"start": 6, "goal": 13, "picked_up": False, "robot_id": "R1"},
        "R2": {"start": 4, "goal": 2, "picked_up": False, "robot_id": "R2"},
        "R3": {"start": 37, "goal": 40, "picked_up": False, "robot_id": "R3"},
        "R4": {"start": 35, "goal": 29, "picked_up": False, "robot_id": "R4"},
    }
    crossing_states = {
        "R1": {"position": 18, "battery": 20, "id": "R1", "task_id": "T1"},
        "R2": {"position": 19, "battery": 20, "id": "R2", "task_id": "T2"},
    }
    crossing_tasks = {
        "R1": {"start": 18, "goal": 23, "picked_up": True, "robot_id": "R1"},
        "R2": {"start": 19, "goal": 22, "picked_up": True, "robot_id": "R2"},
    }
    _show("placeholder mission in main.py", mission_states, mission_tasks, path_database)
    _show("two robots sharing a corridor", crossing_states, crossing_tasks, path_database)
