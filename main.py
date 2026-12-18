"""Run the four-robot WMS setup on the Assignment 3 grid (zero-based cells).

Usage: python main.py [A|B|C|D]
"""

import sys

from ica import plan_routes
from safety_monitor import monitor_safety
from scenarios import CHARGING_CELLS, DEFAULT_SCENARIO, SCENARIOS
from task_3_dijsktra import RouteComputing
from task_4_two_robots import Robot, World
from wms import WMS, ChargingError, KnowledgeBase, Task


def create_setup(name=DEFAULT_SCENARIO):
    scenario = SCENARIOS[name]
    path_database = RouteComputing(scenario["shelves"])
    warehouse = path_database.warehouse
    world = World(warehouse.shelves, warehouse.obstacles)
    robots = {}
    for priority, (robot_id, start, battery) in enumerate(scenario["robots"], start=1):
        robot = Robot(
            robot_id, priority, [start], world, coordinate=True, battery=battery
        )
        if "extra_drain" in scenario:
            robot.extra_drain = scenario["extra_drain"].get(robot_id, {})
        robots[robot_id] = robot

    for robot_id, robot in robots.items():
        robot.other = [r for rid, r in robots.items() if rid != robot_id]

    tasks = {
        task_id: Task(task_id, start=start, goal=goal)
        for task_id, start, goal in scenario["tasks"]
    }
    kb = KnowledgeBase(warehouse, tasks, CHARGING_CELLS, scenario.get("battery_capacity"))
    return kb, path_database, world, robots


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
        return plan_routes(robot_states, tasks, path_database, parked)

    wms = WMS(kb, robots, path_database, planner, monitor_safety)

    while True:
        try:
            wms.run()
        except ChargingError as error:
            sys.exit(f"[{world.round}] Simulation stopped. {error}")
        for robot_id, state in kb.robotStates.items():
            print(
                f"[{world.round}] {robot_id}  cell={state.position}  battery={state.battery}"
                f"  task={state.task_id or '-'}  {state.status}"
            )
        if kb.mission_completed:
            break

        world.round += 1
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
