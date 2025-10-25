import math
import numpy as np
from algo.lib.constants import DISTANCE_BETWEEN_IMAGE_POINT_AND_BACKOFF_POINT

class Position:
    """Represents a position with coordinates and orientation"""
    def __init__(self, x, y, orientation):
        self.x = x
        self.y = y
        self.orientation = orientation

    def __str__(self):
        return f"({self.x}, {self.y}, {math.degrees(self.orientation)})"

class Point:
    def __init__(self, x, y):
        self.x = x
        self.y = y

class Obstacle:
    """Represents a single obstacle with image and backoff points"""
    def __init__(self, obstacle_id, x, y, size, image_side):
        self.id = obstacle_id
        self.x = x
        self.y = y
        self.size = size
        self.image_side = image_side  # 0°, 90°, 180°, 270°
        self.center = (x + size/2, y + size/2)
        
        # Will be calculated by Grid class
        self.image_point = None
        self.backoff_point = None
    
    def calculate_points(self, image_distance, backoff_distance):
        """Calculate image and backoff points based on image side"""
        center_x, center_y = self.center
        
        # Direction vectors for each side
        directions = {
            0: (1, 0),    # East - image on right side of obstacle
            90: (0, 1),   # North - image on top side of obstacle  
            180: (-1, 0), # West - image on left side of obstacle
            270: (0, -1)  # South - image on bottom side of obstacle
        }
        
        dx, dy = directions[self.image_side]
        
        # Calculate image point (15cm from obstacle edge)
        edge_offset = self.size / 2
        image_x = center_x + dx * (edge_offset + image_distance)
        image_y = center_y + dy * (edge_offset + image_distance)
        
        # Calculate backoff point (30cm from obstacle edge) 
        backoff_x = center_x + dx * (edge_offset + backoff_distance)
        backoff_y = center_y + dy * (edge_offset + backoff_distance)
        
        # Robot orientation when at these points
        # Image point: robot faces toward obstacle center
        # Backoff point: robot faces away from obstacle center
        image_orientation = (self.image_side + 180) % 360  # Face toward obstacle
        # backoff_orientation = self.image_side  # Face away from obstacle
        backoff_orientation = (self.image_side + 180) % 360  # Face away from obstacle
        
        self.image_point = {
            'x': image_x,
            'y': image_y,
            'orientation': image_orientation
        }
        
        self.backoff_point = {
            'x': backoff_x,
            'y': backoff_y,
            'orientation': backoff_orientation
        }
    
    def get_bounds(self, padding=0):
        """Get bounding box of obstacle with optional padding"""
        return {
            'x_min': self.x - padding,
            'x_max': self.x + self.size + padding,
            'y_min': self.y - padding,
            'y_max': self.y + self.size + padding
        }
    
    def get_image_side_name(self):
        """Get human-readable name for image side"""
        names = {0: 'East', 90: 'North', 180: 'West', 270: 'South'}
        return names[self.image_side]
    
    def get_image_point(self):
        return Position(self.image_point['x'], self.image_point['y'], self.image_point['orientation'])
    
    def get_backoff_point(self):
        return Position(self.backoff_point['x'], self.backoff_point['y'], self.backoff_point['orientation'])
    
    def generate_coordinate_array_between_image_and_backoff(self, step=1.0):
        coordinates = []
        start_x = self.image_point['x']
        start_y = self.image_point['y']
        end_x = self.backoff_point['x']
        end_y = self.backoff_point['y']

        dx = end_x - start_x
        dy = end_y - start_y
        segment_length = math.sqrt(dx**2 + dy**2)

        if segment_length == 0:
            return [[start_x, start_y]]

        num_steps = max(int(segment_length / step), 1)

        for i in range(num_steps + 1):
            progress = i / num_steps if num_steps > 0 else 0
            
            x = start_x + progress * dx
            y = start_y + progress * dy
            
            coordinates.append([x, y])

        return coordinates


class Grid:
    """Grid representation with obstacles and spatial constraints"""
    def __init__(
        self, 
        grid_size=200, 
        image_distance=15, 
        left_turning_radius=25,
        right_turning_radius=25,
        robot_padding = 13, 
        grid_padding = 0,
        robot_start = (15,15),
        start_zone = (0, 0, 40, 40)
    ):
        # Grid parameters
        self.grid_size = grid_size
        self.robot_size = 30  # cm

        self.image_distance = image_distance
        self.backoff_distance = image_distance + DISTANCE_BETWEEN_IMAGE_POINT_AND_BACKOFF_POINT
        self.left_turning_radius = left_turning_radius
        self.right_turning_radius = right_turning_radius
        self.robot_padding = robot_padding
        self.grid_padding = grid_padding
        self.robot_start = robot_start
        
        # Robot start configuration
        self.start_zone = {
            'x_min': 0, 'x_max': 40,
            'y_min': 0, 'y_max': 40
        }
        
        # Obstacle storage
        self.obstacles = []
        self._obstacle_counter = 0
    
    def add_obstacle(self, x, y, size, image_side):
        """Add an obstacle to the grid"""
        self._obstacle_counter += 1
        obstacle = Obstacle(self._obstacle_counter, x, y, size, image_side)
        
        # Calculate image and backoff points
        obstacle.calculate_points(self.image_distance, self.backoff_distance)
        
        self.obstacles.append(obstacle)
        return obstacle
    
    def remove_obstacle(self, obstacle_id):
        """Remove obstacle by ID"""
        self.obstacles = [obs for obs in self.obstacles if obs.id != obstacle_id]
    
    def validate_obstacle_placement(self, x, y, size):
        """Validate if an obstacle can be placed at given position"""
        # Check if obstacle would be in START zone
        obstacle_bounds = {
            'x_min': x,
            'x_max': x + size,
            'y_min': y,
            'y_max': y + size
        }
        
        if (obstacle_bounds['x_min'] < self.start_zone['x_max'] and 
            obstacle_bounds['x_max'] > self.start_zone['x_min'] and
            obstacle_bounds['y_min'] < self.start_zone['y_max'] and
            obstacle_bounds['y_max'] > self.start_zone['y_min']):
            return False, "Obstacle overlaps with START zone"
        
        # Check distance from robot start position
        center_x, center_y = x + size/2, y + size/2
        robot_distance = math.sqrt((center_x - self.robot_start[0])**2 + 
                                 (center_y - self.robot_start[1])**2)
        if robot_distance < 40:
            return False, f"Obstacle too close to robot start position ({robot_distance:.1f} < 40)"
        
        for existing in self.obstacles:
            # This was checking for overlap with backoff and padding. but it is causing unwanted errors. 

            # existing_bounds = existing.get_bounds(self.backoff_distance + 5)
            # new_bounds = {
            #     'x_min': x - self.backoff_distance - 5,
            #     'x_max': x + size + self.backoff_distance + 5,
            #     'y_min': y - self.backoff_distance - 5,
            #     'y_max': y + size + self.backoff_distance + 5
            # }
            
            # if (new_bounds['x_min'] < existing_bounds['x_max'] and 
            #     new_bounds['x_max'] > existing_bounds['x_min'] and
            #     new_bounds['y_min'] < existing_bounds['y_max'] and
            #     new_bounds['y_max'] > existing_bounds['y_min']):
            #     return False, f"Obstacle would overlap with existing obstacle {existing.id}"

            if (existing.x < x + size and existing.x + existing.size > x and
                existing.y < y + size and existing.y + existing.size > y):
                return False, f"Obstacle would overlap with existing obstacle {existing.id}"
        
        return True, "Valid placement"
    
    def is_point_in_bounds(self, x, y, include_padding=True):
        """Check if point is within grid bounds"""
        if include_padding:
            return (self.grid_padding <= x <= self.grid_size - self.grid_padding and
                    self.grid_padding <= y <= self.grid_size - self.grid_padding)
        else:
            return 0 <= x <= self.grid_size and 0 <= y <= self.grid_size
    
    def is_point_collision_free(self, x, y, include_padding=True):
        """Check if point is collision-free"""
        if not self.is_point_in_bounds(x, y, include_padding):
            return False
        
        # Check collision with obstacles
        for obstacle in self.obstacles:
            bounds = obstacle.get_bounds(self.robot_padding if include_padding else 0)
            if (bounds['x_min'] <= x <= bounds['x_max'] and
                bounds['y_min'] <= y <= bounds['y_max']):
                return False
        
        return True
    
    def check_path_collision(self, path_coordinates, check_padding=True):
        """Check if a path collides with obstacles"""
        collision_info = {
            'has_collision': False,
            'collision_points': [],
            'colliding_obstacles': []
        }
        
        for i, point in enumerate(path_coordinates):
            x, y = point[0], point[1]
            
            if not self.is_point_collision_free(x, y, check_padding):
                collision_info['has_collision'] = True
                collision_info['collision_points'].append({
                    'index': i,
                    'x': x,
                    'y': y
                })
                
                # Find which obstacles this point collides with
                for obstacle in self.obstacles:
                    bounds = obstacle.get_bounds(self.robot_padding if check_padding else 0)
                    if (bounds['x_min'] <= x <= bounds['x_max'] and
                        bounds['y_min'] <= y <= bounds['y_max']):
                        if obstacle.id not in collision_info['colliding_obstacles']:
                            collision_info['colliding_obstacles'].append(obstacle.id)
        
        return collision_info
    
    def get_all_target_points(self):
        """Get all image and backoff points from obstacles"""
        points = []
        for obstacle in self.obstacles:
            if obstacle.image_point:
                points.append(obstacle.image_point)
            if obstacle.backoff_point:
                points.append(obstacle.backoff_point)
        return points
    
    def to_dict(self):
        """Convert grid to dictionary representation"""
        return {
            'grid_size': self.grid_size,
            'robot_start': self.robot_start,
            'obstacles': [
                {
                    'id': obs.id,
                    'x': obs.x,
                    'y': obs.y,
                    'size': obs.size,
                    'image_side': obs.image_side,
                    'image_point': obs.image_point,
                    'backoff_point': obs.backoff_point
                }
                for obs in self.obstacles
            ]
        }


class LineSegment:
    def __init__(self, x1, y1, x2, y2):
        self.x1 = x1
        self.y1 = y1
        self.x2 = x2
        self.y2 = y2

class PathSegment:
    """Base class for path segments"""
    def __init__(self):
        self.length = 0.0
        self.start_point = None
        self.end_point = None
    
    def get_length(self):
        return self.length

class ArcSegment(PathSegment):
    """Arc segment on a turning circle"""
    def __init__(self, circle, start_angle, end_angle, turn_direction, radius):
        super().__init__()
        self.circle = circle
        self.start_angle = start_angle
        self.end_angle = end_angle
        self.turn_direction = turn_direction
        self.radius = radius
        self._calculate_length()
        self._calculate_endpoints()
    
    def _calculate_length(self):
        """Calculate arc length"""
        angle_diff = self.end_angle - self.start_angle
        
        # Normalize to [-�, �]
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        if self.turn_direction == "L":  # Left turn (counterclockwise)
            if angle_diff <= 0:
                angle_diff += 2 * math.pi
        else:  # Right turn (clockwise)
            if angle_diff >= 0:
                angle_diff -= 2 * math.pi
            angle_diff = abs(angle_diff)
        
        self.length = self.radius * angle_diff
    
    def _calculate_endpoints(self):
        """Calculate start and end points of the arc"""
        self.start_point = Position(
            self.circle.x + self.radius * math.cos(self.start_angle),
            self.circle.y + self.radius * math.sin(self.start_angle),
            self.start_angle + (math.pi/2 if self.turn_direction == "L" else -math.pi/2)
        )
        self.end_point = Position(
            self.circle.x + self.radius * math.cos(self.end_angle),
            self.circle.y + self.radius * math.sin(self.end_angle),
            self.end_angle + (math.pi/2 if self.turn_direction == "L" else -math.pi/2)
        )

class StraightSegment(PathSegment):
    """Straight line segment"""
    def __init__(self, start_x, start_y, end_x, end_y):
        super().__init__()
        self.start_point = Position(start_x, start_y, math.atan2(end_y - start_y, end_x - start_x))
        self.end_point = Position(end_x, end_y, math.atan2(end_y - start_y, end_x - start_x))
        self.length = math.sqrt((end_x - start_x)**2 + (end_y - start_y)**2)