import numpy as np
import math

class AMRNavigationSystem:
    def __init__(self, grid_size=20):
        # Initialize a 20x20 2D Occupancy Grid (0 = Free Space, 1 = Wall/Obstacle)
        self.grid_size = grid_size
        self.grid = np.zeros((grid_size, grid_size), dtype=int)
        self.generate_mock_maze()

    def generate_mock_maze(self):
        """Builds a simple structural maze wall system inside the grid."""
        # Create a wall barrier down the center column with a gap to navigate through
        for i in range(0, 15):
            self.grid[i, 10] = 1
        # Add an unexpected dynamic obstacle close to the goal path
        self.grid[12, 11] = 1

    def process_lidar_data(self, laser_ranges, angle_min, angle_increment):
        """
        Parses raw LiDAR range streams to dynamically map objects 
        and update the local 2D Occupancy Grid.
        """
        for idx, r in enumerate(laser_ranges):
            # Ignore infinite readings (max range out of bounds)
            if math.isinf(r) or r > 10.0:
                continue
            
            # Calculate the explicit 2D angle of the laser pulse
            angle = angle_min + (idx * angle_increment)
            
            # Convert polar coordinates (range, angle) to Cartesian (X, Y) relative to robot
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            
            # Map the local coordinate onto our discrete occupancy matrix grid indexes
            grid_x = int(self.grid_size / 2 + x)
            grid_y = int(self.grid_size / 2 + y)
            
            if 0 <= grid_x < self.grid_size and 0 <= grid_y < self.grid_size:
                self.grid[grid_y, grid_x] = 1 # Mark cell as an occupied wall

    def a_star_pathfinding(self, start, goal):
        """
        Calculates the absolute shortest route from start coordinate to goal 
        coordinate using a standard deterministic A* search routine.
        """
        # Node structure tracking: (Current Coordinate, Cost-from-Start, Total-Estimated-Cost)
        open_list = [(start, 0, self.heuristic(start, goal))]
        came_from = {}
        g_score = {start: 0}
        
        while open_list:
            # Sort open nodes to always pick the lowest estimated total cost node
            open_list.sort(key=lambda x: x[2])
            current, current_g, _ = open_list.pop(0)

            # Check if target goal is successfully reached
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1] # Return organized forward path sequence

            # Inspect neighboring adjacent directions (Up, Down, Left, Right)
            for dx, dy in [(-1,0), (1,0), (0,-1), (0,1)]:
                neighbor = (current[0] + dx, current[1] + dy)
                
                # Verify bounds and make sure cell isn't an obstacle wall
                if 0 <= neighbor[0] < self.grid_size and 0 <= neighbor[1] < self.grid_size:
                    if self.grid[neighbor[0], neighbor[1]] == 1:
                        continue # Wall detected, bypass
                        
                    tentative_g = current_g + 1
                    if tentative_g < g_score.get(neighbor, float('inf')):
                        came_from[neighbor] = current
                        g_score[neighbor] = tentative_g
                        f_score = tentative_g + self.heuristic(neighbor, goal)
                        open_list.append((neighbor, tentative_g, f_score))
        return None # No valid safe path found

    def heuristic(self, p1, p2):
        """Standard Manhattan Distance formulation calculation."""
        return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])

    def check_dynamic_collision_avoidance(self, immediate_path):
        """
        Safety monitoring system: Checks if a sudden obstacle blocks the immediate next 
        steps of the path, triggering emergency halting or re-routing logic.
        """
        if not immediate_path or len(immediate_path) < 2:
            return "STATIONARY"

        next_step = immediate_path[1]
        # Look ahead into the grid to verify path integrity
        if self.grid[next_step[0], next_step[1]] == 1:
            print("ALERT: Unexpected obstacle block detected on current path!")
            return "EMERGENCY_HALT_AND_REROUTE"
        
        return "PROCEED_SAFELY"

if __name__ == "__main__":
    print("Initializing Autonomous Mobile Robot (AMR) Navigation Controller...")
    navigation = AMRNavigationSystem()
    
    # Define start location and objective goal location
    start_pos = (2, 2)
    goal_pos = (15, 18)
    
    # 1. Run global route path planning loop
    planned_route = navigation.a_star_pathfinding(start_pos, goal_pos)
    print(f"Global path calculation complete. Generated Route Waypoints: {planned_route is not None}")
    
    # 2. Monitor look-ahead safety vector fields
    safety_status = navigation.check_dynamic_collision_avoidance(planned_route)
    print(f"Real-Time Navigation State: [ {safety_status} ]")