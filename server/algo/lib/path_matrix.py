import numpy as np
import random
import math
from algo.lib.dubin import (
    StraightLine, LeftTurn, RightTurn, OverallPath,
    calculate_shortest_viable_path_with_extra_straight_distance
)
from algo.lib.data_structures import Grid, Position

WAYPOINTS_PER_REGION = 2

class PathMatrix:

    def __init__(self, grid: Grid):
        self.grid = grid

        self.start_positions = {
            # "north_facing": Position(self.grid.robot_start[0], self.grid.robot_start[1], 90),
            "east_facing": Position(self.grid.robot_start[0], self.grid.robot_start[1], 0),
        }

        self.matrices = {
            # "north_facing": None,
            "east_facing": None,
        }

        self.calculate_path_matrix()


    def calculate_path_matrix(self):
        
        # Calculate the base matrix for obstacles to obstacles
        temp_matrix = []

        distances_matrix = []

        for i in range(len(self.grid.obstacles)):
            temp_matrix.append([])
            distances_matrix.append([])
            for j in range(len(self.grid.obstacles)):
                if i == j:
                    temp_matrix[i].append(0)
                    continue
                path = calculate_shortest_viable_path_with_extra_straight_distance(self.grid.obstacles[i].get_backoff_point(), self.grid.obstacles[j].get_image_point(), self.grid.right_turning_radius, self.grid.left_turning_radius, self.grid)
                temp_matrix[i].append(path)
                if path is not None:
                    distances_matrix[i].append(path.adjusted_distance)
                else:
                    distances_matrix[i].append(99999)

            
        import json
        with open('distances_matrix.json', 'w') as f:
            json.dump(distances_matrix, f)

        # Create matrices for both orientations with start position included
        for orientation, start_pos in self.start_positions.items():
            # Create matrix with extra row and column for start position
            matrix_size = len(self.grid.obstacles) + 1
            matrix = [[0 for _ in range(matrix_size)] for _ in range(matrix_size)]
            
            # Fill the obstacle-to-obstacle part (excluding first row and column)
            for i in range(1, matrix_size):
                for j in range(1, matrix_size):
                    matrix[i][j] = temp_matrix[i-1][j-1]
            
            # Fill the first row: from start position to each obstacle's image point
            for j in range(1, matrix_size):
                obstacle_idx = j - 1
                path = calculate_shortest_viable_path_with_extra_straight_distance(start_pos, self.grid.obstacles[obstacle_idx].get_image_point(), self.grid.right_turning_radius, self.grid.left_turning_radius, self.grid)
                matrix[0][j] = path
            
            # First column remains all zeros (can't go from obstacles back to start)
            self.matrices[orientation] = matrix

        return self.matrices

    def search_all_paths(self):
        """
        Computes all possible paths for each starting orientation using BFS.
        A path is considered complete if it starts at index 0 and cannot be
        extended to any more unvisited obstacle nodes.
        """
        all_orientation_paths = {}
        num_obstacles = len(self.grid.obstacles)
        nodes_to_visit = set(range(1, num_obstacles + 1))

        for orientation, matrix in self.matrices.items():
            if matrix is None:
                continue

            complete_paths = []
            
            # The queue will store tuples of: 
            # (current_path_indices, current_total_distance, current_path_segment_sequence)
            queue = []

            # Initialize the queue with paths from the start (node 0) to each obstacle.
            for i in range(1, num_obstacles + 1):
                path_segment = matrix[0][i]
                if path_segment:  # Check if a path exists
                    initial_path = [0, i]
                    initial_distance = path_segment.adjusted_distance
                    initial_sequence = [path_segment]
                    queue.append((initial_path, initial_distance, initial_sequence))

            while queue:
                current_path, current_distance, current_sequence = queue.pop(0)  # FIFO for BFS

                # If the path visits all obstacles, it's a complete Hamiltonian path.
                if len(current_path) == num_obstacles + 1:
                    complete_paths.append({
                        'path': current_path,
                        'distance': current_distance,
                        'path_sequence': current_sequence
                    })
                    continue

                # Expand to the next unvisited nodes.
                last_node = current_path[-1]
                
                # Determine which nodes are not yet in the current path.
                visited_nodes = set(current_path[1:]) # Exclude start node 0
                unvisited_nodes = nodes_to_visit - visited_nodes

                path_extended = False
                for next_node in unvisited_nodes:
                    path_segment = matrix[last_node][next_node]
                    if path_segment:  # If a path exists between the nodes
                        new_path = current_path + [next_node]
                        new_distance = current_distance + path_segment.adjusted_distance
                        new_sequence = current_sequence + [path_segment]
                        queue.append((new_path, new_distance, new_sequence))
                        path_extended = True
                
                # If the path was not extended, it's a complete path because it's at a dead end.
                if not path_extended:
                    complete_paths.append({
                        'path': current_path,
                        'distance': current_distance,
                        'path_sequence': current_sequence
                    })
            
            all_orientation_paths[orientation] = complete_paths

        return all_orientation_paths
    
    def get_direction_to_api(self, dir):
        if dir == 0:
            return 2
        elif dir == 90:
            return 0
        elif dir == 180:
            return 6
        elif dir == 270:
            return 4
    
    def get_position_to_api(self, x, y, dir):
        return ((x - 5) / 10, (y - 5) / 10, self.get_direction_to_api(dir))
    
    def get_obstacles_to_api(self):
        return [
            {'x': ob.x / 10, 'y': ob.y / 10, 'd': self.get_direction_to_api(ob.image_side), 'id': ob.id}
            for ob in self.grid.obstacles
        ]

    def get_command_from_api(self, command):
        if command["type"] == "FINISH":
            return "FINISH"
        if command["type"] == "SNAP":
            return f"TAKEIMAGE {command["id"]}"
        
        if command["type"] == "FORWARD":
            if command["degrees"]:
                return f"tn {command['degrees']}"
            return f"go {command['distance']}"
        
        if command["type"] == "BACKWARD":
            return f"go -{command['distance']}"
        
        return "INVALID"
    
    def get_commands_from_api(self, commands):
        return [self.get_command_from_api(command) for command in commands]
    
    def get_segment_from_api(self, start, end):
        print(start)
        return
    
    def _get_direction_from_api(self, api_dir):
        """Converts API direction to simulation orientation in degrees."""
        if api_dir == 0:  # API North
            return 90
        elif api_dir == 2:  # API East
            return 0
        elif api_dir == 4:  # API South
            return 270
        elif api_dir == 6:  # API West
            return 180
        return 0  # Default case

    def _convert_api_pos_to_position(self, api_pos):
        """Converts a position dictionary from the API to a Position object."""
        # Reverse the logic from get_position_to_api
        x = api_pos['x'] * 10 + 5
        y = api_pos['y'] * 10 + 5
        orientation = self._get_direction_from_api(api_pos['d'])
        return Position(x, y, orientation)

    def get_overall_path_from_api(self, positions):
        """
        Converts a list of position dictionaries from an API call into a list of PathSegment objects.
        """
        import math
        from lib.dubin import StraightLine, LeftTurn, RightTurn, OverallPath

        if not positions or len(positions) < 2:
            return OverallPath([])

        path_segments = []
        for i in range(len(positions) - 1):
            start_pos_api = positions[i]
            end_pos_api = positions[i+1]

            start_pos = self._convert_api_pos_to_position(start_pos_api)
            end_pos = self._convert_api_pos_to_position(end_pos_api)

            start_d = start_pos_api['d']
            end_d = end_pos_api['d']

            # Determine segment type based on direction change
            if start_d == end_d:
                # No change in direction means a straight line
                segment = StraightLine(start_pos, end_pos)
                path_segments.append(segment)
            else:
                # Change in direction means a turn
                o_rad = math.radians(start_pos.orientation)
                
                # Check for a right turn. A right turn corresponds to adding 2 to the API direction (with wraparound from 6 to 0).
                if end_d == (start_d + 2) % 8:  # Right turn
                    center_x = start_pos.x + self.grid.right_turning_radius * math.sin(o_rad)
                    center_y = start_pos.y - self.grid.right_turning_radius * math.cos(o_rad)
                    segment = RightTurn(start_pos, end_pos, self.grid.right_turning_radius, (center_x, center_y))
                    path_segments.append(segment)
                # Check for a left turn. A left turn corresponds to subtracting 2 from the API direction (with wraparound from 0 to 6).
                elif end_d == (start_d - 2 + 8) % 8:  # Left turn
                    center_x = start_pos.x - self.grid.left_turning_radius * math.sin(o_rad)
                    center_y = start_pos.y + self.grid.left_turning_radius * math.cos(o_rad)
                    segment = LeftTurn(start_pos, end_pos, self.grid.left_turning_radius, (center_x, center_y))
                    path_segments.append(segment)
                else:
                    # Fallback for unexpected turns (e.g., 180 degrees)
                    segment = StraightLine(start_pos, end_pos)
                    path_segments.append(segment)

        return OverallPath(path_segments)

    def get_best_path(self):
        all_paths = self.search_all_paths()
        best_path = None
        max_obstacles = 0
        min_distance = float('inf')

        for _, paths in all_paths.items():
            for path_info in paths:
                cur_obstacles = len(path_info['path']) - 1  # Exclude start node 0
                if (cur_obstacles > max_obstacles) or (cur_obstacles == max_obstacles and path_info['distance'] < min_distance):
                    max_obstacles = cur_obstacles
                    min_distance = path_info['distance']
                    best_path = path_info

        return best_path

    def calculate_hamiltonian_path(self):
        import itertools
        
        # Generate all permutations of obstacle indices (1 to n, where n is number of obstacles)
        num_obstacles = len(self.grid.obstacles)
        obstacle_indices = list(range(1, num_obstacles + 1))  # 1, 2, 3, ..., n
        
        # Generate all possible permutations
        all_permutations = list(itertools.permutations(obstacle_indices))
        
        best_paths = {}
        
        # Test each orientation
        for orientation, matrix in self.matrices.items():
            min_distance = float('inf')
            best_permutation = None
            best_path_sequence = None
            
            # Test each permutation
            for permutation in all_permutations:
                # Calculate total distance for this permutation
                # Path: 0 -> permutation[0] -> permutation[1] -> ... -> permutation[n-1]

                total_distance = 0
                path_sequence = []
                
                # Distance from start (0) to first obstacle
                start_to_first = matrix[0][permutation[0]]

                if not start_to_first:
                    continue

                total_distance += start_to_first.adjusted_distance
                path_sequence.append(start_to_first)
                
                # Distances between consecutive obstacles in the permutation
                for i in range(len(permutation) - 1):
                    from_obstacle = permutation[i]
                    to_obstacle = permutation[i + 1]
                    segment_path = matrix[from_obstacle][to_obstacle]

                    if not segment_path:
                        continue

                    total_distance += segment_path.adjusted_distance
                    path_sequence.append(segment_path)
                
                # Update best path if this is shorter
                if total_distance < min_distance:
                    min_distance = total_distance
                    best_permutation = permutation
                    best_path_sequence = path_sequence
            
            best_paths[orientation] = {
                'path': [0] + list(best_permutation),
                'distance': min_distance,
                'permutation': best_permutation,
                'path_sequence': best_path_sequence
            }
        
        min_distance = float('inf')
        best_path = None
        for orientation, path in best_paths.items():
            if path['distance'] < min_distance:
                min_distance = path['distance']
                best_path = path
        
        return best_path
        