"""Run the four-robot WMS setup on the Assignment 3 grid (zero-based cells)."""

from ica import plan_routes
from task_3_dijsktra import RouteComputing
from task_4_two_robots import Robot, World
from wms import WMS, KnowledgeBase, Task


def create_setup():
    path_database = RouteComputing()
    warehouse = path_database.warehouse
    world = World(warehouse.shelves, warehouse.obstacles)
    ### Each tuple holds a robot ID, starting cell and initial charge. The cells and charges are placeholders.
    initial_robot_configs = [
        ("R1", 0, 18),
        ("R2", 5, 16),
        ("R3", 36, 20),
        ("R4", 41, 14),
    ]
    robots = {}
    for priority, (robot_id, start, battery) in enumerate(
        initial_robot_configs, start=1
    ):
        robot = Robot(
            robot_id, priority, [start], world, coordinate=False, battery=battery
        )
        robots[robot_id] = robot

    ### These pickup and delivery tasks are placeholders until the team defines the mission.
    tasks = {
        "T1": Task("T1", start=6, goal=13),
        "T2": Task("T2", start=4, goal=2),
        "T3": Task("T3", start=37, goal=40),
        "T4": Task("T4", start=35, goal=29),
    }
    kb = KnowledgeBase(warehouse, tasks)
    return kb, path_database, world, robots


def ica_planner(robot_states, tasks, path_database):
    """Plan the remaining routes jointly for all robots with assigned tasks.

    Inputs:
        robot_states: dict keyed by robot ID. Each state contains position
            (zero-based cell), battery, status, id and task_id.
        tasks: dict keyed by the same robot IDs. For example, tasks["R1"]
            contains its task id, start (pickup cell), goal (delivery cell),
            picked_up, status and robot_id.
        path_database: Assignment 3 RouteComputing instance. Use
            get_route(start, dest) to look up a shortest path between cells.

    Output:
        A dict with one nonempty list of cell IDs per active robot, for example
        {"R1": [0, 6, 12, 13]}. Each route starts at the current position and
        ends at the task goal. Include the pickup cell if picked_up is False.
        WMS requires len(route) - 1 to be within the robot's remaining battery.
    """
    return plan_routes(robot_states, tasks, path_database)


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


def main():
    kb, path_database, world, robots = create_setup()
    # Robot still needs getStatus() and handle(request) for the WMS cycle.
    wms = WMS(kb, robots, path_database, ica_planner, safety_monitor)

    tick = 0
    while not kb.mission_completed:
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
