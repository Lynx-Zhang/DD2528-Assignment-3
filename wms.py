"""WMS implementation for DD2528 Assignment 4, Task 2."""


class RobotState:
    def __init__(self, robot_id, position, battery):
        self.id = robot_id
        self.position = position
        self.battery = battery
        self.status = "IDLE"
        self.task_id = None

    def update(self, data):
        self.position = data.get("position", self.position)
        self.battery = data.get("battery", self.battery)
        self.status = data.get("status", self.status)

    def to_dict(self):
        return {
            "id": self.id,
            "position": self.position,
            "battery": self.battery,
            "status": self.status,
            "task_id": self.task_id,
        }


class Task:
    def __init__(self, task_id, start, goal):
        self.id = task_id
        self.start = start
        self.goal = goal
        self.robot_id = None
        self.status = "PENDING"
        self.picked_up = False

    def to_dict(self):
        return {
            "id": self.id,
            "start": self.start,
            "goal": self.goal,
            "robot_id": self.robot_id,
            "picked_up": self.picked_up,
            "status": self.status,
        }


class KnowledgeBase:
    """Shared data used by the four MAPE-K components."""

    def __init__(self, warehouse_map, robot_states, tasks):
        self.warehouseMap = warehouse_map
        self.robotStates = robot_states
        self.tasks = tasks
        self.routes = {}
        self.symptoms = []
        self.requests = []
        self.mission_completed = False


class Monitor:
    """M: read device status and track pickup and delivery."""

    def __init__(self, knowledge_base, robot_devices):
        self.kb = knowledge_base
        self.robot_devices = robot_devices

    def readSensors(self):
        for robot_id, device in self.robot_devices.items():
            status = device.getStatus()
            if robot_id not in self.kb.robotStates:
                self.kb.robotStates[robot_id] = RobotState(
                    robot_id, status["position"], status["battery"]
                )
            robot_state = self.kb.robotStates[robot_id]
            robot_state.update(status)
            if robot_state.task_id is None:
                if robot_state.status == "DONE":
                    robot_state.status = "IDLE"
                continue

            task = self.kb.tasks[robot_state.task_id]
            if task.status == "RUNNING":
                if robot_state.position == task.start:
                    task.picked_up = True
                if task.picked_up and robot_state.position == task.goal:
                    task.status = "DONE"
                    robot_state.status = "IDLE"
                    robot_state.task_id = None
                    self.kb.routes.pop(robot_id, None)


class Analyzer:
    """A: analyse the current state using the Safety Monitor."""

    def __init__(self, knowledge_base, safety_monitor):
        self.kb = knowledge_base
        self.safety_monitor = safety_monitor

    def analyse(self):
        robot_states = {
            robot_id: robot_state.to_dict()
            for robot_id, robot_state in self.kb.robotStates.items()
        }

        report = self.safety_monitor(
            robot_states,
            self.kb.routes,
            self.kb.warehouseMap,
        )
        if (
            report.get("replan_required", False)
            or report.get("route_conflict", False)
            or report.get("deviations")
            or not report.get("safe", True)
        ):
            self.kb.symptoms.append(report.get("reason", "REPLAN_REQUIRED"))


class Planner:
    """P: assign tasks and call ICA when paths must be planned or replanned."""

    def __init__(self, knowledge_base, path_database, ica_planner):
        self.kb = knowledge_base
        self.path_database = path_database
        self.ica_planner = ica_planner

    def plan(self):
        self.assign_tasks()

        if self.kb.symptoms:
            self.replan()
            self.kb.symptoms.clear()

        self.kb.mission_completed = all(
            task.status == "DONE" for task in self.kb.tasks.values()
        )

    def assign_tasks(self):
        for task in self.kb.tasks.values():
            if task.status != "PENDING":
                continue

            selected_robot_state = None
            shortest_energy = None

            for robot_state in self.kb.robotStates.values():
                if robot_state.status != "IDLE" or robot_state.task_id is not None:
                    continue

                energy = self.required_energy(robot_state.position, task.start, task.goal)
                if energy is None or robot_state.battery < energy:
                    continue

                if shortest_energy is None or energy < shortest_energy:
                    selected_robot_state = robot_state
                    shortest_energy = energy

            if selected_robot_state is not None:
                selected_robot_state.task_id = task.id
                selected_robot_state.status = "ASSIGNED"
                task.robot_id = selected_robot_state.id
                task.status = "ASSIGNED"
                self.kb.symptoms.append("NEW_TASK_ASSIGNED")

    def required_energy(self, current, pickup, destination):
        energy = 0
        for start, end in ((current, pickup), (pickup, destination)):
            if start == end:
                continue
            path = self.path_database.get_route(start, end)
            if not path:
                return None
            energy += len(path) - 1
        return energy

    def replan(self):
        active_robot_states = {}
        active_tasks = {}

        for robot_id, robot_state in self.kb.robotStates.items():
            if robot_state.task_id is None:
                continue

            task = self.kb.tasks[robot_state.task_id]
            active_robot_states[robot_id] = robot_state.to_dict()
            active_tasks[robot_id] = task.to_dict()

        if not active_robot_states:
            return

        # ICA routes include the pickup unless this task already has its box.
        paths = self.ica_planner(
            active_robot_states,
            active_tasks,
            self.path_database,
        )

        requests = []
        for robot_id, robot_state in active_robot_states.items():
            path = paths[robot_id]
            task = active_tasks[robot_id]

            if not path:
                raise ValueError("ICA returned an empty path for " + robot_id)
            if path[0] != robot_state["position"]:
                raise ValueError("ICA path has an incorrect start for " + robot_id)
            if path[-1] != task["goal"]:
                raise ValueError(
                    "ICA path has an incorrect destination for " + robot_id
                )
            if not task["picked_up"] and task["start"] not in path:
                raise ValueError("ICA path misses the pickup for " + robot_id)
            if len(path) - 1 > robot_state["battery"]:
                raise ValueError("ICA path exceeds the battery capacity of " + robot_id)

            requests.append(
                {"type": "UPDATE_ROUTE", "robot_id": robot_id, "path": path}
            )

        self.kb.requests.extend(requests)


class Executor:
    """E: send the planned requests to the robots."""

    def __init__(self, knowledge_base, robot_devices):
        self.kb = knowledge_base
        self.robot_devices = robot_devices

    def execute(self):
        while self.kb.requests:
            request = self.kb.requests[0]
            robot_id = request["robot_id"]
            accepted = self.robot_devices[robot_id].handle(request)
            self.kb.requests.pop(0)
            if accepted is not True:
                self.kb.symptoms.append("UPDATE_ROUTE_FAILED")
                continue

            robot_state = self.kb.robotStates[robot_id]
            self.kb.routes[robot_id] = request["path"]
            robot_state.status = "MOVING"
            task = self.kb.tasks[robot_state.task_id]
            task.status = "RUNNING"
            if robot_state.position == task.start:
                task.picked_up = True


class WMS:
    """Run one MAPE-K cycle per simulation step.

    Devices return a status dictionary from getStatus() and True or False from
    handle(request) to accept or reject a route. The safety monitor reports
    deviations as a list of robot IDs. ICA receives each task's pickup, goal
    and picked_up flag and returns one remaining route per active robot.
    """

    def __init__(
        self,
        knowledge_base,
        robot_devices,
        path_database,
        ica_planner,
        safety_monitor,
    ):
        self.kb = knowledge_base
        self.monitor = Monitor(knowledge_base, robot_devices)
        self.analyzer = Analyzer(knowledge_base, safety_monitor)
        self.planner = Planner(knowledge_base, path_database, ica_planner)
        self.executor = Executor(knowledge_base, robot_devices)

    def run(self):
        self.monitor.readSensors()
        self.analyzer.analyse()
        self.planner.plan()
        self.executor.execute()
