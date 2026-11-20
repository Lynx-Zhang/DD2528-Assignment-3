from task_3_dijsktra import RouteComputing
import argparse

# 0 = up, 1 = right, 2 = down, 3 = left
DIRECTIONS = [
    (-1, 0),  
    (0, 1),   
    (1, 0),   
    (0, -1) 
]

class Robot():

    def __init__(self, current_position, routePlanner):
        self.current_positon = current_position
        self.routePlanner = routePlanner
        self.traveled_positions = []

    def request_route(self, dest):
        self.route = self.routePlanner.get_route(self.current_positon,dest) 
        self.traveled_positions = []

        print("Planned Route:")
        self.routePlanner.warehouse.print_state(intended_route = self.route)
        

    def pos_to_xy(self, pos):
        return pos % self.routePlanner.warehouse.width, pos // self.routePlanner.warehouse.width

    def xy_to_pos(self, x, y):
        return y * self.routePlanner.warehouse.width + x

    def follow_wall_next_step(self,  direction_idx):
        # keep obstacle to the left if possible
        possible_directions = [(direction_idx + 1) % 4, direction_idx,  (direction_idx - 1) % 4,  (direction_idx + 2) % 4 ]

        x, y = self.pos_to_xy(self.current_positon)
        for new_dir in possible_directions:
            diff_x, diff_y = DIRECTIONS[new_dir]

            new_x = x + diff_x
            new_y = y + diff_y

            if not (0 <= new_x < self.routePlanner.warehouse.width and  0 <= new_y < self.routePlanner.warehouse.height): # position not in warehouse
                continue

            next_pos = self.xy_to_pos(new_x, new_y ) # convert to position number

            if self.routePlanner.warehouse.is_free(next_pos):
                return next_pos, new_dir

        # No legal moves
        return self.current_positon, direction_idx





    def bug2(self, hitpoint):
        goal = self.route[-1]
        bug2_visited = set() # to detect loops

        # compute direction of last move
        if hitpoint == self.route[0]: 
            direction_idx = 0 # default
        else:       
            previous_pos = self.route[self.route.index(hitpoint) - 1]
            # direction  
            x1, y1 = self.pos_to_xy(previous_pos)
            x2, y2 = self.pos_to_xy(hitpoint)
            diff_x = x2 - x1
            diff_y = y2 - y1
            direction_idx = DIRECTIONS.index((diff_x, diff_y))

        while self.current_positon != goal:
            if self.current_positon in self.route:
                leave_point_step_idx = self.route.index(self.current_positon)
                hit_point_step_idx = self.route.index(hitpoint)
                if leave_point_step_idx > hit_point_step_idx: # point is closer to the goal than the hit point -> leave point
                    break
            # follow wall/obstacle
            next_pos, direction_idx = self.follow_wall_next_step( direction_idx )

            if next_pos == self.current_positon: # Cannot move or loop
                print("[ERROR: ] Robot cannot Move")
                return False
            state = (self.current_positon, direction_idx)

            if state in bug2_visited:
                print("[ERROR] Robot is caught in a loop")
                return False

            bug2_visited.add(state)
            self.move_to(next_pos, mode="BUG2")
            self.current_positon = next_pos
            
        return True

    def move_to(self, next_pos, mode="NORMAL"):
        # Move and print
        self.current_positon = next_pos
        self.traveled_positions.append(next_pos)

        print(f"[{len(self.traveled_positions)-1}] " f"Move to: {next_pos} | Mode: {mode}" )
        self.routePlanner.warehouse.print_state(intended_route = self.route, travelled_route = self.traveled_positions , current_pos = self.current_positon)

    def move(self, territory_map):
        print("\n ##################\n \tMove \n ##################")

        if not self.route:
            raise RuntimeError("Robot has no route")

        idx = 0
        while idx < len(self.route): 
            # Move on precomputed route
            step = self.route[idx]

            if idx == 0:
                print(f"[{idx}] Start Position {self.current_positon}")
                self.traveled_positions = [self.current_positon]
                self.routePlanner.warehouse.print_state(intended_route = self.route, travelled_route = self.traveled_positions , current_pos = self.current_positon)
            else:
                if territory_map.is_free(step): # normal route
                    self.current_positon = step
                    self.move_to(step, mode="NORMAL")
                else: # bug2
                    print(f"\nObstacle detected at {step} -> Starting Bug2")
                    bug2_succesful = self.bug2(self.current_positon)

                    if not bug2_succesful:
                        return False
                    else:
                        # update position on the route
                        idx = self.route.index(self.current_positon)

                    print("\nObstacle avoided -> Resuming original route")
            idx += 1

            
        print("\nReached Destination")
        return True
            

    
def main(start, dest, shelves, obstacles):
    # Compute all routes
    routePlanner = RouteComputing(shelves)
    robot = Robot(start, routePlanner)
    # request route
    robot.request_route(dest)

    # add obstacles
    if obstacles:
        # remove current robot position from the obstacles
        if start in obstacles:
            obstacles.remove(start)
        routePlanner.warehouse.add_obstacles(obstacles)
        print("Warehouse with obstacles")
        routePlanner.warehouse.print_state()

    robot.move(routePlanner.warehouse)




if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument("--start", type=int)
    parser.add_argument("--dest", type=int)
    parser.add_argument("--shelves", type=int, nargs="+")  
    parser.add_argument("--obstacles", type=int, nargs="+")  
    parser.add_argument("--example", type=int)
  
    args = parser.parse_args()

    if args.example is not None:
        match(args.example):
            case 0: # no obstacles
                start = 27
                dest = 0
                obstacles = []
                shelves = None # shelves
            case 1: # robot cannot move
                start = 27
                dest = 0
                obstacles = [26,21]
                shelves = None # default shelves
            case 2: # robot cannot move - more complicated routes
                start = 27
                dest = 3
                obstacles = [26,21, 29,0]
                shelves = None # default shelves
            case 3: # robot cannot move
                start = 27
                dest = 0
                obstacles = [26,21,33]
                shelves = None # default shelves
            case 4: # Loop
                start = 27
                dest = 0
                obstacles = [25, 19 ,20 ,21 ,22 ,23 ,40 ,31 ,37]
                shelves = None # default shelves
            case _:
                raise ValueError(f"{args.example} is not a predefined example")

    else: # custom input
        start = args.start 
        dest = args.dest
        if args.shelves:
            shelves = args.shelves
        else:
            shelves = None

        if args.obstacles:
            obstacles = args.obstacles
        else:
            obstacles = []

    main(start, dest, shelves, obstacles)
    