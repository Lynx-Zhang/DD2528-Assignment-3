"""Run the four-robot WMS setup on the Assignment 3 grid (zero-based cells).

Usage: python main.py [A|B|C]   (scenarios are defined in scenarios.py)
"""

import sys

from safety_monitor import monitor_safety
from ica import plan_routes
from scenarios import DEFAULT_SCENARIO, SCENARIOS
from task_3_dijsktra import RouteComputing
from task_4_two_robots import Robot, World
from wms import WMS, KnowledgeBase, Task


def create_setup(name=DEFAULT_SCENARIO):
    scenario = SCENARIOS[name]
    path_database = RouteComputing(scenario["shelves"])
    warehouse = path_database.warehouse
    world = World(warehouse.shelves, warehouse.obstacles)
    ### Each tuple holds a robot ID, starting cell and initial charge.
    robots = {}
    for priority, (robot_id, start, battery) in enumerate(scenario["robots"], start=1):
        robot = Robot(
            robot_id, priority, [start], world, coordinate=True, battery=battery
        )
        robots[robot_id] = robot

    for robot_id, robot in robots.items():
        robot.other = [r for rid, r in robots.items() if rid != robot_id]

    ### Each tuple holds a task ID, pickup cell and delivery cell.
    tasks = {
        task_id: Task(task_id, start=start, goal=goal)
        for task_id, start, goal in scenario["tasks"]
    }
    kb = KnowledgeBase(warehouse, tasks)
    return kb, path_database, world, robots


def ica_planner(robot_states, tasks, path_database, parked_cells=()):
    """Plan the remaining routes jointly for all robots with assigned tasks.

    Inputs:
        robot_states: dict keyed by robot ID. Each state contains position
            (zero-based cell), battery, status, id and task_id.
        tasks: dict keyed by the same robot IDs. For example, tasks["R1"]
            contains its task id, start (pickup cell), goal (delivery cell),
            picked_up, status and robot_id.
        path_database: Assignment 3 RouteComputing instance. Use
            get_route(start, dest) to look up a shortest path between cells.
        parked_cells: cells of robots without a task. They stand still, so
            ICA only routes through them when no other route fits.

    Output:
        A dict with one nonempty list of cell IDs per active robot, for example
        {"R1": [0, 6, 12, 13]}. Each route starts at the current position and
        ends at the task goal. Include the pickup cell if picked_up is False.
        WMS requires len(route) - 1 to be within the robot's remaining battery.
    """
    return plan_routes(robot_states, tasks, path_database, parked_cells)


def safety_monitor(robot_states, routes, warehouse_map):
    """Check the observed robot positions against the assigned routes and map.

    Inputs:
        robot_states: current state dictionaries keyed by robot ID. The
            position field gives the cell observed in this simulation step.
        routes: complete accepted routes keyed by robot ID. Before the first
            dispatch this dictionary is empty. Idle robots may have no route.
        warehouse_map: Assignment 3 Warehouse with the grid and obstacles.

    Output:
        Return a report such as {"safe": True, "deviations": []} or
        {"safe": False, "deviations": ["R2"], "reason": "ROUTE_DEVIATION"}.
        Set route_conflict or replan_required to True to request replanning.
        WMS also replans when safe is False or deviations contains robot IDs.
    """
    return monitor_safety(robot_states, routes, warehouse_map)


def main():
    name = sys.argv[1].upper() if len(sys.argv) > 1 else DEFAULT_SCENARIO
    if name not in SCENARIOS:
        sys.exit("Unknown scenario " + name + ", choose from " + ", ".join(SCENARIOS))
    print("Scenario " + name + ": " + SCENARIOS[name]["title"])
    kb, path_database, world, robots = create_setup(name)

    def planner(robot_states, tasks, path_database):
        parked = [
            state.position
            for robot_id, state in kb.robotStates.items()
            if robot_id not in robot_states
        ]
        return ica_planner(robot_states, tasks, path_database, parked)

    wms = WMS(kb, robots, path_database, planner, safety_monitor)

    tick = 0
    while True:
        wms.run()
        for robot_id, state in kb.robotStates.items():
            print(
                f"[{tick}] {robot_id}  cell={state.position}  battery={state.battery}"
                f"  task={state.task_id or '-'}  {state.status}"
            )
        if kb.mission_completed:
            break
        tick += 1
        world.round = tick
        for robot in robots.values():
            robot.read_inbox()
        for robot in robots.values():
            robot.plan()
        for robot in robots.values():
            robot.check()
        for robot in robots.values():
            robot.move()

    for task in kb.tasks.values():
        print(f"{task.id}  {task.start} -> {task.goal}  {task.robot_id}  {task.status}")


if __name__ == "__main__":
    main()
