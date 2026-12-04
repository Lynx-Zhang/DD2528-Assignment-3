"""Task 4: two robots with a synchronised collision avoidance manoeuvre.
Run: python task_4_two_robots.py [scenario numbers] [--maps]
"""

import argparse

from task_3_dijsktra import Warehouse

# (dx, dy), same order as in task_3_bug2.py: 0 = left, 1 = down, 2 = right, 3 = up
DIRECTIONS = [(-1, 0), (0, 1), (1, 0), (0, -1)]
MAX_ROUNDS = 80

NORMAL, BUG2, HOLD, DONE, FAILED = "NORMAL", "BUG2", "HOLD", "DONE", "FAILED"
STOPPED = (HOLD, DONE, FAILED)  # the robot does not move, so it is a static obstacle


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

    # independent safety monitor: only looks at where the robots really are
    def monitor(self, r1, r2):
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


class Robot:
    def __init__(self, name, priority, route, world, coordinate, battery=None):
        for a, b in zip(route, route[1:]):
            if not world.adjacent(a, b) or not world.free(b):
                raise ValueError(f"{name}: route step {a} -> {b} is not a safe single step")
        self.name = name
        self.battery = battery
        self.priority = priority  # lower number = higher priority
        self.route = route
        self.w = world
        self.coordinate = coordinate  # False: the robot ignores the other robot (scenario 2)
        self.pos = self.prev = route[0]
        self.idx = 0
        self.mode = NORMAL
        self.other = None
        self.inbox = []
        self.intent = None  # (cell, direction) the robot wants to enter this round
        self.go = None  # intent accepted after the safety checks
        self.trail = [route[0]]
        self.bypassing = None  # robot that holds for us while we drive around it
        self.tried_bypass = False
        self.waiting = None

    def send(self, msg):
        self.w.log(self.name, f"-> {self.other.name}: {msg}")
        self.other.inbox.append(msg)

    def wait(self, reason):
        if self.waiting != reason:
            self.w.log(self.name, f"WAIT {reason}")
            self.waiting = reason

    def fail(self, reason):
        self.mode = FAILED
        self.w.log(self.name, f"STOP {reason} -> {FAILED}, report to WMS")

    # messages

    def read_inbox(self):
        for msg in self.inbox:
            if msg == "HOLDING":  # the other robot has stopped for us: drive around it
                self.bypassing = self.other
                self.tried_bypass = True
                self.start_bug2("other robot holds")
            elif msg == "PASSED":
                self.mode = NORMAL
                self.w.log(self.name, f"{self.other.name} has passed -> {NORMAL}")
            elif msg == "CANNOT_PASS":
                if self.tried_bypass:
                    self.fail("deadlock: neither robot can pass")
                    self.send("FAILED")
                else:
                    self.tried_bypass = True
                    self.bypassing = self.other
                    self.mode = NORMAL
                    self.w.log(self.name, f"{self.other.name} cannot pass, now I try -> {NORMAL}")
            elif msg == "FAILED" and self.mode != FAILED:
                self.fail("other robot gave up")
        self.inbox = []

    # Bug2 (Task 3), one step at a time

    def start_bug2(self, reason):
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
        return not (self.coordinate and self.other.mode in STOPPED and self.other.pos == pos)

    def wall_follow(self):
        for d in [(self.dir + 1) % 4, self.dir, (self.dir - 1) % 4, (self.dir + 2) % 4]:
            nxt = self.w.neighbour(self.pos, d)
            if nxt is not None and self.passable(nxt):
                if (self.pos, d) in self.visited:
                    return self.bug2_failed("Bug2 came back to the same place: no way around")
                return nxt, d
        return self.bug2_failed("Bug2: no free neighbour")

    def bug2_failed(self, reason):
        if self.bypassing:
            self.mode = HOLD
            self.w.log(self.name, f"{reason} -> {HOLD}")
            self.send("CANNOT_PASS")
            self.bypassing = None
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
            if self.bypassing:
                self.send("PASSED")
                self.bypassing = None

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
        if self.intent is None:
            return
        nxt = self.intent[0]
        other = self.other
        if self.coordinate:
            other_next = other.intent[0] if other.intent else None
            if nxt == other.pos:
                if other_next == self.pos:
                    self.head_on(nxt)
                elif other.mode in STOPPED and self.mode == NORMAL:
                    if other.mode == HOLD:
                        self.bypassing = other
                    self.start_bug2(f"{other.name} stands still")
                else:
                    self.wait(f"{other.name} is at {nxt}")
                return
            if nxt == other_next and other.priority < self.priority:
                self.wait(f"both want {nxt}, {other.name} has priority")
                return
        self.go = self.intent
        self.waiting = None

    def head_on(self, nxt):
        self.w.log(self.name, f"head-on with {self.other.name}: I want {nxt}, it wants {self.pos}")
        if self.priority > self.other.priority:
            self.mode = HOLD
            self.send("HOLDING")

    def move(self):
        if self.go is None:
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
            self.battery = max(0, self.battery - 1)
        self.trail.append(nxt)
        self.w.log(self.name, f"move {self.prev} -> {nxt} ({self.mode})")


def run(name, route1, route2, shelves=None, obstacles=(), coordinate=True, maps=False):
    print(f"\n===== {name} =====")
    world = World(shelves, obstacles)
    r1 = Robot("R1", 1, route1, world, coordinate)
    r2 = Robot("R2", 2, route2, world, coordinate)
    r1.other, r2.other = r2, r1
    robots = (r1, r2)

    print(f"R1 route: {route1}\nR2 route: {route2}\n(. = R1 route, : = R2 route, * = both)")
    marks = {p: "." for p in route1}
    marks.update({p: "*" if p in marks else ":" for p in route2})
    marks.update({r1.pos: "1", r2.pos: "2"})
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
        world.monitor(r1, r2)
        if maps:
            world.print_map({r1.pos: "1", r2.pos: "2"})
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
    marks.update({r1.pos: "1", r2.pos: "2"})
    world.print_map(marks)
    print(f"result: R1 {r1.mode} at {r1.pos}, R2 {r2.mode} at {r2.pos}")
    print("collision:", world.collision or "none")


ROUTE_R1 = [3, 9, 15, 21, 27, 33, 39, 40]  # 4,10,16,22,28,34,40,41 in the assignment
ROUTE_R2 = [40, 39, 33, 27, 21, 15, 9, 3]  # 41,40,34,28,22,16,10,4 in the assignment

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