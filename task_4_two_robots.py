"""Task 4: two robots with a synchronised collision avoidance manoeuvre.
Run: python task_4_two_robots.py [scenario numbers] [--maps]
"""

import argparse
import random
from devices import ManagedElement
from task_3_dijsktra import Warehouse

# (dx, dy), same order as in task_3_bug2.py: 0 = left, 1 = down, 2 = right, 3 = up
DIRECTIONS = [(-1, 0), (0, 1), (1, 0), (0, -1)]
MAX_ROUNDS = 80

NORMAL, BUG2, HOLD, DONE, FAILED = "NORMAL", "BUG2", "HOLD", "DONE", "FAILED"
CHARGING = "CHARGING"
CHARGE_PER_TICK = 2
STOPPED = (HOLD, DONE, FAILED, CHARGING)  # stationary robots are obstacles

random.seed(0)

class World:
    def __init__(self, shelves, obstacles):
        self.map = Warehouse(shelves) if shelves else Warehouse()
        self.map.add_obstacles(list(obstacles))
        self.round = 0
        self.collision = None

    def free(self, pos):
        return self.map.is_free(pos)

    def neighbour(self, pos, direction):
        width, height = self.map.width, self.map.height
        dx, dy = DIRECTIONS[direction]
        x, y = pos % width + dx, pos // width + dy
        if 0 <= x < width and 0 <= y < height:
            return y * width + x
        return None

    def adjacent(self, a, b):
        return any(self.neighbour(a, d) == b for d in range(4))

    def log(self, who, text):
        print(f"[{self.round:02d}] {who:<5} {text}")

    # independent safety monitor: checks the actual positions of all robots
    def monitor(self, *robots):
        if self.collision is not None:
            return

        # Check whether two robots occupy the same cell
        for i, r1 in enumerate(robots):
            for r2 in robots[i + 1:]:
                if r1.pos == r2.pos:
                    self.collision = (
                        f"{r1.name} and {r2.name} are both at {r1.pos}"
                    )

                # Check whether two robots swapped cells
                elif (r1.pos == r2.prev and
                      r2.pos == r1.prev and
                      r1.pos != r1.prev):
                    self.collision = (
                        f"{r1.name} and {r2.name} swapped cells "
                        f"{r1.prev} <-> {r2.prev} head-on"
                    )

        # Check whether any robot entered an obstacle
        for r in robots:
            if not self.free(r.pos):
                self.collision = (
                    f"{r.name} drove into a shelf or obstacle at {r.pos}"
                )

        if self.collision:
            self.log("WORLD", f"COLLISION: {self.collision}")
    # independent safety monitor: only looks at where the robots really are
    def monitor_two_robots(self, r1, r2):
        if r1.pos == r2.pos:
            self.collision = f"{r1.name} and {r2.name} are both at {r1.pos}"
        elif r1.pos == r2.prev and r2.pos == r1.prev and r1.pos != r1.prev:
            self.collision = f"{r1.name} and {r2.name} swapped cells {r1.prev} <-> {r2.prev} head-on"
        for r in (r1, r2):
            if not self.free(r.pos):
                self.collision = f"{r.name} drove into a shelf or obstacle at {r.pos}"
        if self.collision:
            self.log("WORLD", f"COLLISION: {self.collision}")

    def print_map(self, marks):
        width = self.map.width
        print("+" + "---" * width + "+")
        for y in range(self.map.height):
            row = ""
            for x in range(width):
                pos = y * width + x
                cell = "#" if pos in self.map.shelves else "O" if pos in self.map.obstacles else " "
                row += f" {marks.get(pos, cell)} "
            print("|" + row + "|")
        print("+" + "---" * width + "+")


class Robot(ManagedElement):
    def __init__(self, name, priority, route, world, coordinate, battery=None):
        for a, b in zip(route, route[1:]):
            if not world.adjacent(a, b) or not world.free(b):
                raise ValueError(f"{name}: route step {a} -> {b} is not a safe single step")
        self.name = name
        self.battery = battery
        self.extra_drain = None
        self.priority = priority  # lower number = higher priority
        self.route = route
        self.w = world
        self.coordinate = coordinate  # False: the robot ignores the other robot (scenario 2)
        self.pos = self.prev = route[0]
        self.idx = 0
        self.mode = NORMAL
        self.other = [] # other robots in the warhehouse
        self.inbox = []
        self.intent = None  # (cell, direction) the robot wants to enter this round
        self.go = None  # intent accepted after the safety checks
        self.trail = [route[0]]
        self.bypassing = []  # robots that holds for us while we drive around it
        self.tried_bypass = False
        self.waiting = None
        self.visited = set()
        

    def reset(self):
        self.idx = 0
        self.mode = NORMAL
        self.inbox = []
        self.intent = None  # (cell, direction) the robot wants to enter this round
        self.go = None  # intent accepted after the safety checks
        self.trail = [self.route[0]]
        self.bypassing = []  # robots that holds for us while we drive around it
        self.tried_bypass = False
        self.waiting = None
        self.visited = set()


    def handle(self, request):
        if request["type"] == "UPDATE_ROUTE":
            path = request["path"]
            if not path:
                return False
            self.reset()
            self.route = path

            return True

        if request["type"] == "DOCK" and self.pos == request["cell"]:
            self.mode = CHARGING
            self.charge_target = request["capacity"]
            return True

        return False

    def getStatus(self):
        return {
            "position": self.pos,
            "battery": self.battery,
            "waiting": self.waiting,
            "currentbug2steps": len(self.visited),
            "remaining_steps": len(self.route) - 1 - self.idx
            if self.mode != BUG2
            else None,
        }

    def send(self, msg, other_idx_list):
        # send message to one robot or all robots in the provided list
        if isinstance(other_idx_list, int):
            other_idx_list = [other_idx_list]
        else:
            other_idx_list = list(other_idx_list)

        

        for other_idx in other_idx_list:
            self.w.log(self.name, f"-> {self.other[other_idx].name}: {msg}") # send message to robot
            self.other[other_idx].inbox.append((msg, self.name)) # add message with sender ID to other robots inbox

    def wait(self, reason):
        if self.waiting != reason:
            self.w.log(self.name, f"WAIT {reason}")
            self.waiting = reason

    def fail(self, reason):
        self.mode = FAILED
        self.w.log(self.name, f"STOP {reason} -> {FAILED}, report to WMS")

    # messages

    def robot_name_to_others_idx(self, robot_name):
        for idx, o in enumerate(self.other):
            if o.name == robot_name:
                return idx
        return None

    def read_inbox(self):
        for msg in self.inbox:
            msg, from_robot_name = msg
            other_robot_idx = self.robot_name_to_others_idx(from_robot_name)
            if other_robot_idx is None:
                continue
            if msg == "HOLDING":  # the other robot has stopped for us: drive around it
                self.bypassing.append(other_robot_idx)
                #self.bypassing.append(self.other[other_robot_idx])
                self.tried_bypass = True
                self.start_bug2("other robot holds")
            elif msg == "PASSED":
                self.mode = NORMAL
                self.w.log(self.name, f"{self.other[other_robot_idx].name} has passed -> {NORMAL}")
            elif msg == "CANNOT_PASS":
                if self.tried_bypass:
                    self.fail("deadlock: neither robot can pass")
                    self.send("FAILED", self.bypassing)
                else:
                    self.tried_bypass = True
                    self.bypassing.append(other_robot_idx)
                    #self.bypassing.append(self.other[other_robot_idx])
                    self.mode = NORMAL
                    self.w.log(self.name, f"{self.other[other_robot_idx].name} cannot pass, now I try -> {NORMAL}")
            elif msg == "FAILED" and self.mode != FAILED:
                self.fail("other robot gave up")
        self.inbox = []

    # Bug2 (Task 3), one step at a time

    def start_bug2(self, reason):
        if self.idx >= len(self.route) - 1:
            return
        nxt = self.route[self.idx + 1]
        self.hit_idx = self.idx
        heading = next(d for d in range(4) if self.w.neighbour(self.pos, d) == nxt)
        self.dir = (heading - 1) % 4  # turn right so the obstacle is on the left
        self.visited = set()
        self.mode = BUG2
        self.waiting = None
        self.w.log(self.name, f"{reason}, blocked at {nxt} -> {BUG2} (hit point {self.pos})")

    def passable(self, pos):
        if not self.w.free(pos):
            return False

        #return not (self.coordinate and self.other[0].mode in STOPPED and self.other[0].pos == pos)
        return  not (self.coordinate and any(robot.mode in STOPPED and robot.pos == pos for robot in self.other))

    def wall_follow(self):
        for d in [(self.dir + 1) % 4, self.dir, (self.dir - 1) % 4, (self.dir + 2) % 4]:
            nxt = self.w.neighbour(self.pos, d)
            if nxt is not None and self.passable(nxt):
                if (self.pos, d) in self.visited:
                    return self.bug2_failed("Bug2 came back to the same place: no way around")
                return nxt, d
        return self.bug2_failed("Bug2: no free neighbour")

    def bug2_failed(self, reason):
        if len(self.bypassing) > 0:
            self.mode = HOLD
            self.w.log(self.name, f"{reason} -> {HOLD}")
            self.send("CANNOT_PASS", self.bypassing)
            self.bypassing = []
        else:
            self.fail(reason)
        return None

    # one round: plan, check, move

    def plan(self):
        self.intent = self.go = None
        if self.mode == BUG2 and self.pos in self.route and self.route.index(self.pos) > self.hit_idx:
            self.idx = self.route.index(self.pos)
            self.mode = NORMAL
            self.w.log(self.name, f"back on the route at {self.pos} -> {NORMAL}")
            if len(self.bypassing) > 0:
                self.send("PASSED", self.bypassing)
                self.bypassing = []

        if self.mode == NORMAL:
            if self.idx == len(self.route) - 1:
                self.mode = DONE
                self.w.log(self.name, f"reached destination {self.pos} -> {DONE}")
                return
            nxt = self.route[self.idx + 1]
            if self.w.free(nxt):
                self.intent = (nxt, None)
                return
            self.start_bug2(f"static obstacle at {nxt}")

        if self.mode == BUG2:
            self.intent = self.wall_follow()




    def check(self):
        # check based on approved actions not just on intent
        self.go = None

        if self.intent is None or not self.coordinate:
            self.go = self.intent
            return

        nxt = self.intent[0]

        blockers = []
        same_destination = []
        head_on = []


        for other_idx, other in enumerate(self.other):

            other_next = other.intent[0] if other.intent else None

            # Another robot currently occupies my destination
            if nxt == other.pos:
                # Head-on encounter
                if other_next == self.pos:
                    head_on.append((other_idx, other))
                else:
                    blockers.append((other_idx, other))

            # Another robot wants my destination
            elif nxt == other_next:
                same_destination.append((other_idx, other))

        # Resolve head-on conflicts
        if head_on:
            other_idx, other = min( head_on, key=lambda item: item[1].priority )
            self.head_on(other, other_idx)
            return

        # Resolve conflicts over the same destination
        higher_priority = [ other for _, other in same_destination  if other.priority < self.priority ]

        if higher_priority:
            winner = min(higher_priority, key=lambda r: r.priority)
            self.wait(f"{winner.name} has priority for {nxt}")
            return

        # Resolve occupied destination
        if blockers:

            # If any blocker is stationary, negotiate a bypass
            stationary = [ (idx, other) for idx, other in blockers if other.mode in STOPPED ]

            if stationary:
                for other_idx, other in stationary:
                    if other.mode == HOLD:
                        if other_idx not in self.bypassing:
                            self.bypassing.append(other_idx)

                if self.mode == NORMAL:
                    self.start_bug2(
                        f"blocked by {stationary[0][1].name}"
                    )
                return

            # Otherwise wait until the other robot vacates
            names = ", ".join(r.name for _, r in blockers)
            self.wait(f"waiting for {names} to vacate {nxt}")
            return

        self.go = self.intent
        self.waiting = None


    def head_on(self, other, other_idx):
        if self.priority < other.priority:
            self.wait(f"head-on with {other.name}, I have priority")
            return

        self.mode = HOLD
        self.go = None

        self.w.log( self.name, f"head-on with {other.name}: entering {HOLD}")
        self.send("HOLDING", other_idx)


    def head_on_old(self, nxt, other_idx):
        self.w.log(self.name, f"head-on with {self.other[other_idx].name}: I want {nxt}, it wants {self.pos}")
        if self.priority > self.other[other_idx].priority:
            self.mode = HOLD
            self.send("HOLDING", other_idx)

    def move(self):
        if self.mode == CHARGING:
            self.prev = self.pos
            self.battery_charge(min(CHARGE_PER_TICK, self.charge_target - self.battery))
            return
        if self.go is None or self.battery == 0:
            self.prev = self.pos
            return
        nxt, d = self.go
        if self.mode == BUG2:
            self.visited.add((self.pos, d))
            self.dir = d
        else:
            self.idx += 1
        self.prev, self.pos = self.pos, nxt
        if self.battery is not None and self.pos != self.prev:
            self.battery_discharge()
        self.trail.append(nxt)
        self.w.log(self.name, f"move {self.prev} -> {nxt} ({self.mode})")

    def battery_discharge(self, random_jumps=True):
        diff = 1

        if self.extra_drain is not None:
            diff += self.extra_drain.get(self.w.round, 0)
        elif random_jumps and random.random() < 0.05:
            diff = random.randint(1, 4)

        self.battery = max(0, self.battery - diff)
        
    def battery_charge(self, diff = 1):
        self.battery += diff

       



def run(name, route1, route2, shelves=None, obstacles=(), coordinate=True, maps=False):
    print(f"\n===== {name} =====")
    world = World(shelves, obstacles)
    r1 = Robot("R1", 1, route1, world, coordinate)
    r2 = Robot("R2", 2, route2, world, coordinate)
    # Addition
    r3 = Robot("R3", 3, [41,40], world, coordinate)
    r4 = Robot("R4", 4, [35,41], world, coordinate)

    ##
    #r1.other = [r2, r3, r4]
    #r2.other = [r1, r3, r4]
    #r3.other = [r1,r2, r4]
    #r4.other = [r1,r2, r3]

    robots = (r1, r2,r3, r4)
    for robot in robots:
        robot.other = [r for r in robots if r is not robot]


  
    marks = {p: "." for p in route1}
    marks.update({p: "*" if p in marks else ":" for p in route2})
    marks.update({r1.pos: "1", r2.pos: "2", r3.pos:"3" , r4.pos: "4"})
    world.print_map(marks)

    while world.round < MAX_ROUNDS:
        world.round += 1
        for r in robots:
            r.read_inbox()
        for r in robots:
            r.plan()
        for r in robots:
            r.check()
        for r in robots:
            r.move()
        #world.monitor(r1, r2, r3, r4)
        world.monitor(*robots)
        if maps:
            world.print_map({r1.pos: "1", r2.pos: "2", r3.pos:"3" , r4.pos: "4"})
        if world.collision:
            break
        if all(r.mode in (DONE, FAILED) for r in robots):
            break
        if all(r.mode in STOPPED and not r.inbox for r in robots):
            print("(both robots stand still, scenario stopped)")
            break

    print("travelled (+ = R1, x = R2, * = both):")
    marks = {p: "+" for p in r1.trail}
    marks.update({p: "*" if p in marks else "x" for p in r2.trail})
    marks.update({r1.pos: "1", r2.pos: "2", r3.pos:"3" , r4.pos: "4"})
    world.print_map(marks)
    print(f"result: R1 {r1.mode} at {r1.pos}, R2 {r2.mode} at {r2.pos}")
    print("collision:", world.collision or "none")


ROUTE_R1 = [34,35]  # 4,10,16,22,28,34,40,41 in the assignment
ROUTE_R2 = [40, 34]  # 41,40,34,28,22,16,10,4 in the assignment

SCENARIOS = [
    ("Head-on encounter from the assignment", dict(route1=ROUTE_R1, route2=ROUTE_R2)),
    ("Same encounter without coordination", dict(route1=ROUTE_R1, route2=ROUTE_R2, coordinate=False)),
    ("Both robots want the same cell",
     dict(route1=[12, 13, 14, 15, 16, 17], route2=[33, 27, 21, 15, 9, 3])),
    ("Head-on encounter with a static obstacle on the way around",
     dict(route1=ROUTE_R1, route2=ROUTE_R2, obstacles=[20])),
    ("Head-on encounter in a dead-end aisle: nobody can pass",
     dict(route1=[3, 9, 15], route2=[21, 15, 9, 3, 2], obstacles=[14, 20, 16, 22, 27])),
]

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scenarios", type=int, nargs="*", help="scenario numbers, default: all")
    parser.add_argument("--maps", action="store_true", help="print the map after every round")
    args = parser.parse_args()

    for number, (name, setup) in enumerate(SCENARIOS, 1):
        if not args.scenarios or number in args.scenarios:
            run(f"{number}. {name}", maps=args.maps, **setup)