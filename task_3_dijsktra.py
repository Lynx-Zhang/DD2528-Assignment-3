import argparse
import heapq

import numpy as np


class Warehouse:
    # Warehouse represents the current territory, including shelves and obstacles

    def __init__(self, shelves=[7, 8, 28, 34], width=6, height=7):
        self.width = width
        self.height = height
        self.shelves = shelves

        self.territory = np.ones(width * height, dtype=bool)
        for pos in shelves:
            self.territory[pos] = False

        self.obstacles = []

    def print_state(self, intended_route=None, travelled_route=None, current_pos=None):
        intended_route = intended_route or []
        travelled_route = travelled_route or []

        rows = []
        border = "+" + "---" * self.width + "+"
        rows.append(border)

        for y in range(self.height):
            row = "|"

            for x in range(self.width):
                pos = y * self.width + x

                # Default: free space
                cell = " "

                # Shelves
                if pos in self.shelves:
                    cell = "#"

                # Obstacles
                if pos in self.obstacles:
                    cell = "O"

                # Intended route
                if (
                    pos in intended_route and cell == " "
                ):  # do not overwrite obstacles and shelves
                    cell = "."

                # Travelled route (overrides intended route)
                if pos in travelled_route:
                    cell = "+"

                # Start and destination
                if intended_route and pos == intended_route[0]:
                    cell = "S"

                if intended_route and pos == intended_route[-1]:
                    cell = "D"

                # Current robot position
                if pos == current_pos:
                    cell = "R"

                row += f" {cell} "

            row += "|"
            rows.append(row)

        rows.append(border)

        print("\n".join(rows))

    def get_neighbours(self, pos):
        # get all neighbouring fields that are not occupied
        neighbours = []
        x = pos % self.width
        y = pos // self.width

        # Move up
        if y > 0:
            neighbours.append(pos - self.width)
        # Move down
        if y < self.height - 1:
            neighbours.append(pos + self.width)
        # Move left
        if x > 0:
            neighbours.append(pos - 1)
        # Right
        if x < self.width - 1:
            neighbours.append(pos + 1)

        # Only keep fields that are free
        return [n for n in neighbours if self.is_free(n)]

    def add_obstacles(self, obstacles):
        self.obstacles = [
            pos for pos in obstacles if pos not in self.shelves
        ]  # ibstacles cannot be placed on shelves
        for o in self.obstacles:
            self.territory[o] = False

    def is_free(self, pos):
        return self.territory[pos]

    def dijkstra(self, start):
        # initialize
        distances = np.ones(self.width * self.height) * np.inf
        distances[start] = 0
        predecessors = np.ones(self.width * self.height, dtype=int) * (-1)

        Q = [(0, start)]

        while Q:
            dist, current = heapq.heappop(Q)  # node with smallest distance

            # Skip outdated entries
            if dist > distances[current]:
                continue

            # Expansion of tentative set
            for n in self.get_neighbours(current):
                dist_n = dist + 1
                if dist_n < distances[n]:
                    distances[n] = dist_n
                    predecessors[n] = current
                    heapq.heappush(Q, (dist_n, n))

        return predecessors


class RouteComputing:
    # WMS computing the routes

    def __init__(self, shelf_pos=None):
        if shelf_pos:
            self.warehouse = Warehouse(shelf_pos)
        else:
            self.warehouse = Warehouse()

        self.warehouse.print_state()
        # compute all routes from/to all free positions
        self.all_routes = self.compute_all_routes()

    def get_route(self, start, dest):
        # get specific route from self.all_routes
        if start not in range(len(self.warehouse.territory)) or dest not in range(
            len(self.warehouse.territory)
        ):
            raise ValueError(
                f"Start: {start} and Dest: {dest} must be in ragen 0 to {len(self.warehouse.territory) - 1}"
            )
        route = self.all_routes[start, dest]

        if route is not None:
            return route

        raise ValueError(f"No route from {start} to {dest}")

    def compute_all_routes(self):
        # initialize
        n_pos = len(self.warehouse.territory)
        all_routes = np.full((n_pos, n_pos), None, dtype=object)

        for i in range(len(self.warehouse.territory)):
            if self.warehouse.is_free(i):
                predecessors = self.warehouse.dijkstra(i)

                for j in range(len(self.warehouse.territory)):
                    if not self.warehouse.is_free(j):
                        continue
                    if i < j:  # paths are symmetric
                        forward, backward = self.get_route_from_predecessors(
                            predecessors, i, j
                        )
                        all_routes[i][j] = forward
                        all_routes[j][i] = backward
        return all_routes

    def get_route_from_predecessors(self, predecessors, start_idx, dest_idx):
        # retrace route from dest to start
        route = []
        current_idx = dest_idx

        while current_idx != start_idx:
            route.append(current_idx)
            current_idx = predecessors[current_idx]

        route.append(start_idx)

        return route[::-1], route


def main(start, dest, shelves):
    # initalize planner
    routePlanner = RouteComputing(shelves)
    route = routePlanner.get_route(start, dest)

    print(f"\n Route from {route[0]} to {route[-1]}")
    routePlanner.warehouse.print_state(intended_route=route)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument("--start", type=int)
    parser.add_argument("--dest", type=int)
    parser.add_argument("--shelves", type=int, nargs="+")
    parser.add_argument("--example", type=int)

    args = parser.parse_args()

    if args.example is not None:
        match args.example:
            case 0:
                start = 6
                dest = 33
                shelves = None  # default shelves
            case 1:
                start = 6
                dest = 33
                shelves = [16, 17, 7, 8, 28, 34, 13, 19, 25, 31, 18]
            case 2:
                start = 6
                dest = 27
                shelves = [7, 8, 9, 12, 20, 21, 22, 23, 26, 32]
            case _:
                raise ValueError(f"{args.example} is not a predefined example")

    else:  # custom input
        start = args.start
        dest = args.dest
        if args.shelves:
            shelves = args.shelves
        else:
            shelves = None

    main(start, dest, shelves)
