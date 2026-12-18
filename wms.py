"""WMS implementation for DD2528 Assignment 4, Task 2."""

from devices import ChargingStation


class ChargingError(RuntimeError):
    """Stop the simulation when a robot cannot safely reach or use a charger."""


def route_energy(path_database, *stops):
    """Nominal cost is one unit per move, including any outstanding pickup."""
    return sum(
        len(path_database.get_route(a, b)) - 1
        for a, b in zip(stops, stops[1:]) if a != b
    )


class RobotState:
    def __init__(self, robot_id, position, battery):
        self.id = robot_id
        self.position = position
        self.battery = battery
        self.status = "IDLE"
        self.task_id = None
        self.waiting = False
        self.currentbug2steps = False
        self.remaining_steps = None
        self.station = None

    def update(self, data):
        self.position = data.get("position", self.position)
        self.battery = data.get("battery", self.battery)
        self.status = data.get("status", self.status)
        self.waiting = data.get("waiting", self.waiting)
        self.currentbug2steps = data.get("currentbug2steps", self.currentbug2steps)
        self.remaining_steps = data.get("remaining_steps")

    def to_dict(self):
        return {
            "id": self.id,
            "position": self.position,
            "battery": self.battery,
            "status": self.status,
            "task_id": self.task_id,
            "waiting": self.waiting,
            "currentbug2steps": self.currentbug2steps,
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
        # ICA can override the destination without modifying the delivery task.
        return vars(self).copy()


class KnowledgeBase:
    """Shared data used by the four MAPE-K components."""

    def __init__(self, warehouse_map, tasks, charging_cells=(), battery_capacity=None):
        self.warehouseMap = warehouse_map
        self.chargingStates = dict.fromkeys(charging_cells)
        self.battery_capacity = 30 if battery_capacity is None else battery_capacity
        self.robotStates = {}
        self.tasks = tasks
        self.routes = {}
        self.symptoms = []
        self.requests = []
        self.mission_completed = False


class Monitor:
    """M: read device status and track pickup and delivery."""

    def __init__(self, knowledge_base, robot_devices, stations):
        self.kb = knowledge_base
        self.robot_devices = robot_devices
        self.stations = stations

    def readSensors(self):
        for cell, station in self.stations.items():
            self.kb.chargingStates[cell] = station.getStatus()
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

    def __init__(self, knowledge_base, safety_monitor, path_database):
        self.kb = knowledge_base
        self.safety_monitor = safety_monitor
        self.path_database = path_database

    def check_batteries(self):
        for state in self.kb.robotStates.values():
            if state.status == "TO_CHARGER":
                if route_energy(self.path_database, state.position, state.station) > state.battery:
                    raise ChargingError(f"{state.id} can no longer reach charger {state.station}")
                if state.remaining_steps is not None and state.remaining_steps > state.battery:
                    self.kb.symptoms.append("SHORTER_CHARGING_ROUTE")
                continue
            if state.status != "MOVING":
                continue

            task = self.kb.tasks[state.task_id]
            # Bug2 can leave the planned route, so its route index is stale.
            steps = state.remaining_steps
            if steps is None:
                pickup = state.position if task.picked_up else task.start
                steps = route_energy(self.path_database, state.position, pickup, task.goal)
            if state.battery < steps:
                print(f"LOW_BATTERY {state.id} has {state.battery}, needs {steps}")
                state.status = "WAITING_FOR_CHARGER"
                task.status = "PAUSED"
                self.kb.symptoms.append("LOW_BATTERY")

    def analyse(self):
        self.check_batteries()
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
            report.get("replan_required")
            or report.get("route_conflict")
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
        self.plan_charging()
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
            shortest_energy = float("inf")

            for robot_state in self.kb.robotStates.values():
                if robot_state.status != "IDLE" or robot_state.task_id is not None:
                    continue

                energy = route_energy(self.path_database, robot_state.position, task.start, task.goal)
                if energy <= robot_state.battery and energy < shortest_energy:
                    selected_robot_state = robot_state
                    shortest_energy = energy

            if selected_robot_state is not None:
                selected_robot_state.task_id = task.id
                selected_robot_state.status = "ASSIGNED"
                task.robot_id = selected_robot_state.id
                task.status = "ASSIGNED"
                self.kb.symptoms.append("NEW_TASK_ASSIGNED")

    def reserve_charger(self, state, available):
        reachable = []
        for cell in self.kb.chargingStates:
            cost = route_energy(self.path_database, state.position, cell)
            if cost <= state.battery:
                reachable.append((cost, cell))
        if not reachable:
            raise ChargingError(f"{state.id} cannot reach any charger with {state.battery} units")

        occupied = {r.position for r in self.kb.robotStates.values() if r.id != state.id}
        for _, cell in sorted(reachable):
            if cell not in available or cell in occupied:
                continue
            available.remove(cell)
            self.kb.requests.append({"type": "RESERVE", "cell": cell, "robot_id": state.id})
            state.station = cell
            state.status = "TO_CHARGER"
            self.kb.symptoms.append("CHARGER_RESERVED")
            return

        # Park while all reachable plugs are busy. Retry next cycle.
        if self.kb.routes.get(state.id) != [state.position]:
            self.kb.requests.append(
                {"type": "UPDATE_ROUTE", "robot_id": state.id, "path": [state.position]}
            )

    def plan_charging(self):
        states = self.kb.robotStates
        available = set(self.kb.chargingStates)
        for cell, station in self.kb.chargingStates.items():
            owner = station["robot_id"]
            if station["status"] == "OCCUPIED" and states[owner].position != cell:
                # Keep the plug occupied until the robot actually leaves.
                self.kb.requests.append({"type": "RELEASE", "cell": cell, "robot_id": owner})
            elif owner is not None:
                available.remove(cell)

        for state in states.values():
            if state.status == "WAITING_FOR_CHARGER":
                self.reserve_charger(state, available)

            if state.status == "TO_CHARGER" and state.position == state.station:
                self.kb.requests.append({
                    "type": "DOCK", "cell": state.station,
                    "robot_id": state.id, "capacity": self.kb.battery_capacity,
                })
                state.status = "CHARGING"
            elif state.status == "CHARGING" and state.battery >= self.kb.battery_capacity:
                state.station = None
                state.status = "ASSIGNED"
                self.kb.symptoms.append("CHARGE_COMPLETE")

    def replan(self):
        active_robot_states = {}
        active_tasks = {}

        for robot_id, state in self.kb.robotStates.items():
            if state.task_id is None or state.status in ("CHARGING", "WAITING_FOR_CHARGER"):
                continue

            active_robot_states[robot_id] = state.to_dict()
            active_tasks[robot_id] = self.kb.tasks[state.task_id].to_dict()
            if state.status == "TO_CHARGER":
                active_tasks[robot_id].update(goal=state.station, picked_up=True)

        if not active_robot_states:
            return

        paths = self.ica_planner(active_robot_states, active_tasks, self.path_database)
        print(f"ICA {', '.join(dict.fromkeys(self.kb.symptoms))} {paths}")

        updates = []
        for robot_id, state in active_robot_states.items():
            path = paths[robot_id]
            # ICA can fall back to a direct route when no candidate fits the battery.
            if len(path) - 1 > state["battery"]:
                raise ValueError("ICA path exceeds the battery capacity of " + robot_id)
            updates.append({"type": "UPDATE_ROUTE", "robot_id": robot_id, "path": path})
        self.kb.requests.extend(updates)


class Executor:
    """E: send the planned requests to the robots."""

    def __init__(self, knowledge_base, robot_devices, stations):
        self.kb = knowledge_base
        self.robot_devices = robot_devices
        self.stations = stations

    def execute(self):
        while self.kb.requests:
            request = self.kb.requests.pop(0)
            robot_id = request["robot_id"]
            robot = self.robot_devices[robot_id]
            if request["type"] in ("RESERVE", "DOCK", "RELEASE"):
                cell = request["cell"]
                station = self.stations[cell]
                if not station.handle(request):
                    raise ChargingError(f"Charger {cell} rejected {request}")
                if request["type"] == "DOCK" and not robot.handle(request):
                    raise ChargingError(f"{robot_id} rejected docking at {cell}")
                self.kb.chargingStates[cell] = station.getStatus()
                print(f"{request['type']} charger {cell} for {robot_id}")
                continue
            if not robot.handle(request):
                self.kb.symptoms.append("UPDATE_ROUTE_FAILED")
                continue

            robot_state = self.kb.robotStates[robot_id]
            self.kb.routes[robot_id] = request["path"]
            if robot_state.status in ("TO_CHARGER", "WAITING_FOR_CHARGER"):
                continue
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
        stations = {cell: ChargingStation(cell) for cell in knowledge_base.chargingStates}
        self.monitor = Monitor(knowledge_base, robot_devices, stations)
        self.analyzer = Analyzer(knowledge_base, safety_monitor, path_database)
        self.planner = Planner(knowledge_base, path_database, ica_planner)
        self.executor = Executor(knowledge_base, robot_devices, stations)

    def run(self):
        self.monitor.readSensors()
        self.analyzer.analyse()
        self.planner.plan()
        self.executor.execute()
