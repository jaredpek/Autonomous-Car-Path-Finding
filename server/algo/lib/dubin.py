import math
from abc import ABC, abstractmethod
from algo.lib.data_structures import Position, Grid
from typing import List
from algo.lib import constants

class PathSegment(ABC):
    """Abstract base class for Dubins path segments"""
    
    def __init__(self, start_position: Position, end_position: Position):
        self.start_position = start_position
        self.end_position = end_position
        
        # Required attributes
        self.x_start = start_position.x
        self.y_start = start_position.y
        self.x_end = end_position.x
        self.y_end = end_position.y
        
        # Calculate direction vector
        dx = self.x_end - self.x_start
        dy = self.y_end - self.y_start
        self.direction = math.atan2(dy, dx)
        
        # Calculate distance
        self.distance = math.sqrt(dx**2 + dy**2)
        
        # String representation
        self.string_value = self._get_string_value()
        
        # Value (to be implemented by subclasses)
        self.value = self._calculate_value()
        
        # Coordinates will be set by trace method
        self.coordinates = []

        self.is_instructable = True
    
    @abstractmethod
    def _get_string_value(self) -> str:
        """Return string representation of the path segment type"""
        pass
    
    @abstractmethod
    def _calculate_value(self) -> float:
        """Calculate the value/measure of this path segment"""
        pass
    
    @abstractmethod
    def trace(self, step_size: float = 0.01) -> list:
        """Trace coordinates along the path segment"""
        pass

class StraightLine(PathSegment):
    def __init__(self, start_position: Position, end_position: Position, go_back: bool = False, is_instructable: bool = True):
        super().__init__(start_position, end_position)
        self.length = self.distance  # For backward compatibility
        self.go_back = go_back
        self.is_instructable = is_instructable
        self.trace()
    
    def _get_string_value(self) -> str:
        return f"GO {self.distance}"
    
    def _calculate_value(self) -> float:
        return self.distance  # Length of straight line
    
    def trace(self, step_size=0.01):
        """Trace coordinates along the straight line segment"""
        self.coordinates = []
        
        # Calculate number of steps
        num_steps = int(self.distance / step_size)
        if num_steps == 0:
            num_steps = 1
        
        for i in range(num_steps + 1):
            t = i / num_steps
            x = self.x_start + t * (self.x_end - self.x_start)
            y = self.y_start + t * (self.y_end - self.y_start)
            orientation = self.start_position.orientation
            self.coordinates.append((x, y, orientation))
        
        return self.coordinates

class LeftTurn(PathSegment):
    def __init__(self, start_position: Position, end_position: Position, turning_radius: float, center: tuple):
        self.turning_radius = turning_radius
        self.center = center
        
        # Calculate turn amount based on orientation change (both in degrees)
        self.turn_amount_deg = end_position.orientation - start_position.orientation
        
        # Normalize to [0, 360) for left turn
        while self.turn_amount_deg < 0:
            self.turn_amount_deg += 360
        while self.turn_amount_deg >= 360:
            self.turn_amount_deg -= 360
            
        self.angle_to_turn = self.turn_amount_deg
        self.turn_amount_rad = math.radians(self.turn_amount_deg)
        self.arc_length = self.turning_radius * self.turn_amount_rad
        
        # Call parent constructor
        super().__init__(start_position, end_position)
        
        # Override distance with arc length for turns
        self.distance = self.arc_length
        
        self.trace()
    
    def _get_string_value(self) -> str:
        return f"LEFT {self.angle_to_turn}"
    
    def _calculate_value(self) -> float:
        return self.angle_to_turn
    
    def trace(self, step_size=0.01):
        """Trace coordinates along the left turn arc"""
        self.coordinates = []
        
        # Calculate number of steps based on arc length
        num_steps = int(self.distance / step_size)
        if num_steps == 0:
            num_steps = 1
        
        cx, cy = self.center
        start_orientation_rad = math.radians(self.start_position.orientation)
        
        for i in range(num_steps + 1):
            t = i / num_steps
            # Current orientation after turning (in radians for calculations)
            current_orientation_rad = start_orientation_rad + t * self.turn_amount_rad
            
            # Position on the circle
            # Robot is at distance r from center, perpendicular to its heading
            x = cx + self.turning_radius * math.sin(current_orientation_rad)
            y = cy - self.turning_radius * math.cos(current_orientation_rad)
            
            # Convert back to degrees for coordinate storage
            current_orientation_deg = math.degrees(current_orientation_rad)
            self.coordinates.append((x, y, current_orientation_deg))
        
        return self.coordinates

class RightTurn(PathSegment):
    def __init__(self, start_position: Position, end_position: Position, turning_radius: float, center: tuple):
        self.turning_radius = turning_radius
        self.center = center
        
        # Calculate turn amount based on orientation change (both in degrees)
        self.turn_amount_deg = start_position.orientation - end_position.orientation
        
        # Normalize to [0, 360) for right turn
        while self.turn_amount_deg < 0:
            self.turn_amount_deg += 360
        while self.turn_amount_deg >= 360:
            self.turn_amount_deg -= 360
            
        self.angle_to_turn = self.turn_amount_deg
        self.turn_amount_rad = math.radians(self.turn_amount_deg)
        self.arc_length = self.turning_radius * self.turn_amount_rad
        
        # Call parent constructor
        super().__init__(start_position, end_position)
        
        # Override distance with arc length for turns
        self.distance = self.arc_length
        
        self.trace()
    
    def _get_string_value(self) -> str:
        return f"RIGHT {self.angle_to_turn}"
    
    def _calculate_value(self) -> float:
        return self.angle_to_turn
    
    def trace(self, step_size=0.01):
        """Trace coordinates along the right turn arc"""
        self.coordinates = []
        
        # Calculate number of steps based on arc length
        num_steps = int(self.distance / step_size)
        if num_steps == 0:
            num_steps = 1
        
        cx, cy = self.center
        start_orientation_rad = math.radians(self.start_position.orientation)
        
        for i in range(num_steps + 1):
            t = i / num_steps
            # Current orientation after turning (decreasing for right turn, in radians)
            current_orientation_rad = start_orientation_rad - t * self.turn_amount_rad
            
            # Position on the circle
            # Robot is at distance r from center, perpendicular to its heading
            x = cx - self.turning_radius * math.sin(current_orientation_rad)
            y = cy + self.turning_radius * math.cos(current_orientation_rad)
            
            # Convert back to degrees for coordinate storage
            current_orientation_deg = math.degrees(current_orientation_rad)
            self.coordinates.append((x, y, current_orientation_deg))
        
        return self.coordinates

class OverallPath():
    def __init__(self, segments: List[PathSegment]):
        self.segments = segments

        self.all_coordinates = []
        for segment in segments:
            for coord in segment.coordinates:
                self.all_coordinates.append(coord)

        self.total_distance = 0
        for segment in segments:
            self.total_distance += segment.distance

        self.clean_segments()
        self.adjusted_distance = self.calculate_adjusted_distance()
    
    def get_all_coordinates(self):
        return self.all_coordinates
    
    def get_all_segments(self):
        return self.segments

    def clean_segments(self):
        new_segments = []
        for segment in self.segments:
            if segment.value > 0:
                new_segments.append(segment)
        self.segments = new_segments

    def calculate_adjusted_distance(self):
        num_circles = 0
        for segment in self.segments:
            if isinstance(segment, LeftTurn) or isinstance(segment, RightTurn):
                num_circles += 1

        # if all circles, increase distance
        if num_circles == len(self.segments):
            self.total_distance = self.total_distance * constants.DISTANCE_TO_INCREASE_IF_ALL_CIRCLES
        
        # if any of the angles is less than 25 then increase the distance
        for segment in self.segments:
            if isinstance(segment, LeftTurn) or isinstance(segment, RightTurn):
                if segment.value < 25 or segment.value > 335:
                    self.total_distance = self.total_distance * constants.DISTANCE_TO_INCREASE_IF_PROBLEMATIC_ANGLE

        return self.total_distance

    def get_instructions(self):
        instructions = []
        for segment in self.segments:
            if isinstance(segment, LeftTurn):
                if segment.is_instructable:
                    if segment.angle_to_turn > 270:
                        instructions.append(f"tn -{segment.angle_to_turn - 8}")
                    elif segment.angle_to_turn > 180:
                        instructions.append(f"tn -{segment.angle_to_turn - 5}")
                    elif segment.angle_to_turn > 70:
                        instructions.append(f"tn -{segment.angle_to_turn - 3}")
                    else:
                        instructions.append(f"tn -{segment.angle_to_turn}")

                    if 120 <= segment.angle_to_turn <= 240:
                        # instructions.append(f"go -10")
                        instructions.append(f"go -{8}")
                    elif 240 <= segment.angle_to_turn <= 360:
                        # instructions.append(f"go -13")
                        instructions.append(f"go -{11}")
                    else:
                        # instructions.append(f"go -6")
                        instructions.append(f"go -5")
            elif isinstance(segment, RightTurn):
                if segment.is_instructable:
                    instructions.append(f"tn {segment.angle_to_turn}")
            elif isinstance(segment, StraightLine):
                if segment.is_instructable:
                    if segment.go_back:
                        instructions.append(f"go -{segment.distance}")
                    else:
                        instructions.append(f"go {segment.distance}")
        return instructions

def calculate_lsl_path(start_position, end_position, left_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Calculate circle centers for left turns
    p1x = x1 - left_turning_radius * math.sin(o1)
    p1y = y1 + left_turning_radius * math.cos(o1)
    
    p2x = x2 - left_turning_radius * math.sin(o2)
    p2y = y2 + left_turning_radius * math.cos(o2)
    
    # Distance between circle centers
    l = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)
    
    if l < 2 * left_turning_radius:
        return None
    
    # Vector from p1 to p2
    V1x = (p2x - p1x) / l
    V1y = (p2y - p1y) / l
    
    # Perpendicular vector (rotated 90 degrees counter-clockwise)
    V2x = V1y
    V2y = -V1x
    
    # Tangent points
    pt1x = p1x + left_turning_radius * V2x
    pt1y = p1y + left_turning_radius * V2y
    
    pt2x = p2x + left_turning_radius * V2x
    pt2y = p2y + left_turning_radius * V2y
    
    # Orientation at tangent points (direction of the tangent line)
    pt1_orientation = math.degrees(math.atan2(V1y, V1x))
    pt2_orientation = math.degrees(math.atan2(V1y, V1x))
    
    # Create Position objects for tangent points
    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)
    
    # Create the three path segments
    left_turn_1 = LeftTurn(start_position, pt1, left_turning_radius, (p1x, p1y))
    straight_line = StraightLine(pt1, pt2)
    left_turn_2 = LeftTurn(pt2, end_position, left_turning_radius, (p2x, p2y))
    
    return OverallPath([left_turn_1, straight_line, left_turn_2])

def calculate_rsr_path(start_position, end_position, right_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Calculate circle centers for right turns
    p1x = x1 + right_turning_radius * math.sin(o1)
    p1y = y1 - right_turning_radius * math.cos(o1)
    
    p2x = x2 + right_turning_radius * math.sin(o2)
    p2y = y2 - right_turning_radius * math.cos(o2)
    
    # Distance between circle centers
    l = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)
    
    if l < 2 * right_turning_radius:
        return None
    
    # Vector from p1 to p2
    V1x = (p2x - p1x) / l
    V1y = (p2y - p1y) / l
    
    # Perpendicular vector (rotated 90 degrees counter-clockwise)
    V2x = -V1y
    V2y = V1x
    
    # Tangent points
    pt1x = p1x + right_turning_radius * V2x
    pt1y = p1y + right_turning_radius * V2y
    
    pt2x = p2x + right_turning_radius * V2x
    pt2y = p2y + right_turning_radius * V2y
    
    # Orientation at tangent points (direction of the tangent line)
    pt1_orientation = math.degrees(math.atan2(V1y, V1x))
    pt2_orientation = math.degrees(math.atan2(V1y, V1x))
    
    # Create Position objects for tangent points
    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)
    
    # Create the three path segments
    right_turn_1 = RightTurn(start_position, pt1, right_turning_radius, (p1x, p1y))
    straight_line = StraightLine(pt1, pt2)
    right_turn_2 = RightTurn(pt2, end_position, right_turning_radius, (p2x, p2y))

    return OverallPath([right_turn_1, straight_line, right_turn_2])

def calculate_rsl_path(start_position, end_position, right_turning_radius, left_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Right turn circle center at start
    p1x = x1 + right_turning_radius * math.sin(o1)
    p1y = y1 - right_turning_radius * math.cos(o1)
    
    # Left turn circle center at end
    p2x = x2 - left_turning_radius * math.sin(o2)
    p2y = y2 + left_turning_radius * math.cos(o2)
    
    # Distance between circle centers
    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)
    
    # Check if RSL path is possible
    if d <= right_turning_radius + left_turning_radius:
        return None
    
    # Calculate the angle for the external tangent
    delta = math.acos((right_turning_radius + left_turning_radius) / d)
    
    # Vector from p1 to p2
    V1x = p2x - p1x
    V1y = p2y - p1y
    
    # Rotate by delta to get tangent direction
    V2x = V1x * math.cos(delta) - V1y * math.sin(delta)
    V2y = V1x * math.sin(delta) + V1y * math.cos(delta)
    
    # Normalize V2
    V2_mag = math.sqrt(V2x**2 + V2y**2)
    V2x = V2x / V2_mag
    V2y = V2y / V2_mag
    
    # Tangent points
    pt1x = p1x + right_turning_radius * V2x
    pt1y = p1y + right_turning_radius * V2y
    
    pt2x = p2x - left_turning_radius * V2x
    pt2y = p2y - left_turning_radius * V2y
    
    dirx = pt2x - pt1x
    diry = pt2y - pt1y
    dir_orientation = math.degrees(math.atan2(diry, dirx))
    
    # Create Position objects for tangent points
    pt1 = Position(pt1x, pt1y, dir_orientation)
    pt2 = Position(pt2x, pt2y, dir_orientation)
    
    # Create the three path segments
    right_turn_1 = RightTurn(start_position, pt1, right_turning_radius, (p1x, p1y))
    straight_line = StraightLine(pt1, pt2)
    left_turn_2 = LeftTurn(pt2, end_position, left_turning_radius, (p2x, p2y))
    
    return OverallPath([right_turn_1, straight_line, left_turn_2])

def calculate_lsr_path(start_position, end_position, right_turning_radius, left_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Left turn circle center at start
    p1x = x1 - left_turning_radius * math.sin(o1)
    p1y = y1 + left_turning_radius * math.cos(o1)
    
    # Right turn circle center at end
    p2x = x2 + right_turning_radius * math.sin(o2)
    p2y = y2 - right_turning_radius * math.cos(o2)
    
    # Distance between circle centers
    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)
    
    # Check if LSR path is possible
    if d <= left_turning_radius + right_turning_radius:
        return None
    
    # Calculate the angle for the external tangent
    delta = math.acos((left_turning_radius + right_turning_radius) / d)
    
    # Vector from p1 to p2
    V1x = p2x - p1x
    V1y = p2y - p1y
    
    # Rotate by -delta (clockwise) to get tangent direction
    V2x = V1x * math.cos(-delta) - V1y * math.sin(-delta)
    V2y = V1x * math.sin(-delta) + V1y * math.cos(-delta)
    
    # Normalize V2
    V2_mag = math.sqrt(V2x**2 + V2y**2)
    V2x = V2x / V2_mag
    V2y = V2y / V2_mag
    
    # Tangent points
    pt1x = p1x + left_turning_radius * V2x
    pt1y = p1y + left_turning_radius * V2y
    
    pt2x = p2x - right_turning_radius * V2x
    pt2y = p2y - right_turning_radius * V2y
    
    # Calculate tangent direction
    dirx = pt2x - pt1x
    diry = pt2y - pt1y
    dir_orientation = math.degrees(math.atan2(diry, dirx))
    
    # Create Position objects for tangent points
    pt1 = Position(pt1x, pt1y, dir_orientation)
    pt2 = Position(pt2x, pt2y, dir_orientation)
    
    # Create the three path segments
    left_turn_1 = LeftTurn(start_position, pt1, left_turning_radius, (p1x, p1y))
    straight_line = StraightLine(pt1, pt2)
    right_turn_2 = RightTurn(pt2, end_position, right_turning_radius, (p2x, p2y))
    
    return OverallPath([left_turn_1, straight_line, right_turn_2])

def calculate_rlr_path_clockwise(start_position, end_position, right_turning_radius, left_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Right turn circle center at start
    p1x = x1 + right_turning_radius * math.sin(o1)
    p1y = y1 - right_turning_radius * math.cos(o1)

    p2x = x2 + right_turning_radius * math.sin(o2)
    p2y = y2 - right_turning_radius * math.cos(o2)

    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)

    if (right_turning_radius + left_turning_radius)**2 < (d / 2)**2:
        return None

    qx = (p1x + p2x) / 2
    qy = (p1y + p2y) / 2

    v1x = p2x - p1x
    v1y = p2y - p1y

    v2x = v1y
    v2y = -v1x

    d1 = math.sqrt((right_turning_radius + left_turning_radius)**2 - (d / 2)**2)

    v2_mag = math.sqrt(v2x**2 + v2y**2)
    v2x = v2x / v2_mag
    v2y = v2y / v2_mag

    p3x = qx + d1 * v2x
    p3y = qy + d1 * v2y

    # Vector u1 is from p1 to p3
    u1x = p3x - p1x
    u1y = p3y - p1y

    u1_mag = math.sqrt(u1x**2 + u1y**2)
    u1x_norm = u1x / u1_mag
    u1y_norm = u1y / u1_mag

    pt1x = p1x + right_turning_radius * u1x_norm
    pt1y = p1y + right_turning_radius * u1y_norm

    # Vector u2 is from p3 to p2 (direction from middle circle to second circle)
    u2x = p2x - p3x  # Changed: was p3x - p2x
    u2y = p2y - p3y  # Changed: was p3y - p2y
    u2_mag = math.sqrt(u2x**2 + u2y**2)
    u2x_norm = u2x / u2_mag
    u2y_norm = u2y / u2_mag
    pt2x = p3x + left_turning_radius * u2x_norm  # Changed: start from p3, use left_turning_radius
    pt2y = p3y + left_turning_radius * u2y_norm  # Changed: start from p3, use left_turning_radius
    
    pt1_orientation = math.degrees(math.atan2(u1y_norm, u1x_norm) - math.pi/2)
    pt2_orientation = math.degrees(math.atan2(u2y_norm, u2x_norm) + math.pi/2)

    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)

    # Create the three path segments
    right_turn_1 = RightTurn(start_position, pt1, right_turning_radius, (p1x, p1y))
    left_turn = LeftTurn(pt1, pt2, left_turning_radius, (p3x, p3y))
    right_turn_2 = RightTurn(pt2, end_position, right_turning_radius, (p2x, p2y))

    return OverallPath([right_turn_1, left_turn, right_turn_2])

def calculate_rlr_path_counterclockwise(start_position, end_position, right_turning_radius, left_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Right turn circle center at start
    p1x = x1 + right_turning_radius * math.sin(o1)
    p1y = y1 - right_turning_radius * math.cos(o1)

    p2x = x2 + right_turning_radius * math.sin(o2)
    p2y = y2 - right_turning_radius * math.cos(o2)

    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)

    if (right_turning_radius + left_turning_radius)**2 < (d / 2)**2:
        return None

    qx = (p1x + p2x) / 2
    qy = (p1y + p2y) / 2

    v1x = p2x - p1x
    v1y = p2y - p1y

    v2x = -v1y
    v2y = v1x

    d1 = math.sqrt((right_turning_radius + left_turning_radius)**2 - (d / 2)**2)

    v2_mag = math.sqrt(v2x**2 + v2y**2)
    v2x = v2x / v2_mag
    v2y = v2y / v2_mag

    p3x = qx + d1 * v2x
    p3y = qy + d1 * v2y

    # Vector u1 is from p1 to p3
    u1x = p3x - p1x
    u1y = p3y - p1y

    u1_mag = math.sqrt(u1x**2 + u1y**2)
    u1x_norm = u1x / u1_mag
    u1y_norm = u1y / u1_mag

    pt1x = p1x + right_turning_radius * u1x_norm
    pt1y = p1y + right_turning_radius * u1y_norm

    # Vector u2 is from p3 to p2 (direction from middle circle to second circle)
    u2x = p2x - p3x  # Changed: was p3x - p2x
    u2y = p2y - p3y  # Changed: was p3y - p2y
    u2_mag = math.sqrt(u2x**2 + u2y**2)
    u2x_norm = u2x / u2_mag
    u2y_norm = u2y / u2_mag
    pt2x = p3x + left_turning_radius * u2x_norm  # Changed: start from p3, use left_turning_radius
    pt2y = p3y + left_turning_radius * u2y_norm  # Changed: start from p3, use left_turning_radius
    
    pt1_orientation = math.degrees(math.atan2(u1y_norm, u1x_norm) - math.pi/2)
    pt2_orientation = math.degrees(math.atan2(u2y_norm, u2x_norm) + math.pi/2)

    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)

    # Create the three path segments
    right_turn_1 = RightTurn(start_position, pt1, right_turning_radius, (p1x, p1y))
    left_turn = LeftTurn(pt1, pt2, left_turning_radius, (p3x, p3y))
    right_turn_2 = RightTurn(pt2, end_position, right_turning_radius, (p2x, p2y))

    return OverallPath([right_turn_1, left_turn, right_turn_2])

def calculate_lrl_path_clockwise(start_position, end_position, left_turning_radius, right_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Left turn circle center at start
    p1x = x1 - left_turning_radius * math.sin(o1)
    p1y = y1 + left_turning_radius * math.cos(o1)

    p2x = x2 - left_turning_radius * math.sin(o2)
    p2y = y2 + left_turning_radius * math.cos(o2)

    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)

    if (left_turning_radius + right_turning_radius)**2 < (d / 2)**2:
        return None

    qx = (p1x + p2x) / 2
    qy = (p1y + p2y) / 2

    v1x = p2x - p1x
    v1y = p2y - p1y

    v2x = -v1y
    v2y = v1x

    d1 = math.sqrt((left_turning_radius + right_turning_radius)**2 - (d / 2)**2)

    v2_mag = math.sqrt(v2x**2 + v2y**2)
    v2x = v2x / v2_mag
    v2y = v2y / v2_mag

    p3x = qx + d1 * v2x
    p3y = qy + d1 * v2y

    # Vector u1 is from p1 to p3
    u1x = p3x - p1x
    u1y = p3y - p1y

    u1_mag = math.sqrt(u1x**2 + u1y**2)
    u1x_norm = u1x / u1_mag
    u1y_norm = u1y / u1_mag

    pt1x = p1x + left_turning_radius * u1x_norm
    pt1y = p1y + left_turning_radius * u1y_norm

    # Vector u2 is from p3 to p2
    u2x = p2x - p3x
    u2y = p2y - p3y
    u2_mag = math.sqrt(u2x**2 + u2y**2)
    u2x_norm = u2x / u2_mag
    u2y_norm = u2y / u2_mag
    pt2x = p3x + right_turning_radius * u2x_norm
    pt2y = p3y + right_turning_radius * u2y_norm
    
    pt1_orientation = math.degrees(math.atan2(u1y_norm, u1x_norm) + math.pi/2)
    pt2_orientation = math.degrees(math.atan2(u2y_norm, u2x_norm) - math.pi/2)

    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)

    # Create the three path segments
    left_turn_1 = LeftTurn(start_position, pt1, left_turning_radius, (p1x, p1y))
    right_turn = RightTurn(pt1, pt2, right_turning_radius, (p3x, p3y))
    left_turn_2 = LeftTurn(pt2, end_position, left_turning_radius, (p2x, p2y))

    return OverallPath([left_turn_1, right_turn, left_turn_2])

def calculate_lrl_path_counterclockwise(start_position, end_position, left_turning_radius, right_turning_radius):
    x1 = start_position.x
    y1 = start_position.y
    x2 = end_position.x
    y2 = end_position.y
    o1 = math.radians(start_position.orientation)
    o2 = math.radians(end_position.orientation)
    
    # Left turn circle center at start
    p1x = x1 - left_turning_radius * math.sin(o1)
    p1y = y1 + left_turning_radius * math.cos(o1)

    p2x = x2 - left_turning_radius * math.sin(o2)
    p2y = y2 + left_turning_radius * math.cos(o2)

    d = math.sqrt((p2x - p1x)**2 + (p2y - p1y)**2)

    if (left_turning_radius + right_turning_radius)**2 < (d / 2)**2:
        return None

    qx = (p1x + p2x) / 2
    qy = (p1y + p2y) / 2

    v1x = p2x - p1x
    v1y = p2y - p1y

    v2x = v1y
    v2y = -v1x

    d1 = math.sqrt((left_turning_radius + right_turning_radius)**2 - (d / 2)**2)

    v2_mag = math.sqrt(v2x**2 + v2y**2)
    v2x = v2x / v2_mag
    v2y = v2y / v2_mag

    p3x = qx + d1 * v2x
    p3y = qy + d1 * v2y

    # Vector u1 is from p1 to p3
    u1x = p3x - p1x
    u1y = p3y - p1y

    u1_mag = math.sqrt(u1x**2 + u1y**2)
    u1x_norm = u1x / u1_mag
    u1y_norm = u1y / u1_mag

    pt1x = p1x + left_turning_radius * u1x_norm
    pt1y = p1y + left_turning_radius * u1y_norm

    # Vector u2 is from p3 to p2
    u2x = p2x - p3x
    u2y = p2y - p3y
    u2_mag = math.sqrt(u2x**2 + u2y**2)
    u2x_norm = u2x / u2_mag
    u2y_norm = u2y / u2_mag
    pt2x = p3x + right_turning_radius * u2x_norm
    pt2y = p3y + right_turning_radius * u2y_norm
    
    pt1_orientation = math.degrees(math.atan2(u1y_norm, u1x_norm) + math.pi/2)
    pt2_orientation = math.degrees(math.atan2(u2y_norm, u2x_norm) - math.pi/2)

    pt1 = Position(pt1x, pt1y, pt1_orientation)
    pt2 = Position(pt2x, pt2y, pt2_orientation)

    # Create the three path segments
    left_turn_1 = LeftTurn(start_position, pt1, left_turning_radius, (p1x, p1y))
    right_turn = RightTurn(pt1, pt2, right_turning_radius, (p3x, p3y))
    left_turn_2 = LeftTurn(pt2, end_position, left_turning_radius, (p2x, p2y))

    return OverallPath([left_turn_1, right_turn, left_turn_2])

def calculate_all_paths(start_position, end_position, right_turning_radius, left_turning_radius):
    return {
        "rsr": calculate_rsr_path(start_position, end_position, right_turning_radius),
        "lsl": calculate_lsl_path(start_position, end_position, left_turning_radius),
        "lsr": calculate_lsr_path(start_position, end_position, right_turning_radius, left_turning_radius),
        "rsl": calculate_rsl_path(start_position, end_position, right_turning_radius, left_turning_radius),
        "rlr_cw": calculate_rlr_path_clockwise(start_position, end_position, right_turning_radius, left_turning_radius),
        "rlr_ccw": calculate_rlr_path_counterclockwise(start_position, end_position, right_turning_radius, left_turning_radius),
        "lrl_cw": calculate_lrl_path_clockwise(start_position, end_position, right_turning_radius, left_turning_radius),
        "lrl_ccw": calculate_lrl_path_counterclockwise(start_position, end_position, right_turning_radius, left_turning_radius)
    }

def go_straight_extra_distance(position: Position, extra_distance: float):
    return Position(position.x + extra_distance * math.cos(math.radians(position.orientation)), position.y + extra_distance * math.sin(math.radians(position.orientation)), position.orientation)

def generate_overall_path_with_extra_straight_distance(path: OverallPath):
    new_path_segments = []
    for segment in path.get_all_segments():
        if isinstance(segment, StraightLine):
            new_path_segments.append(StraightLine(segment.start_position, segment.end_position))
        elif isinstance(segment, LeftTurn):
            new_path_segments.append(LeftTurn(segment.start_position, segment.end_position, segment.turning_radius, segment.center))
            extra_distance_point = go_straight_extra_distance(segment.end_position, constants.EXTRA_LEFT_TURN_STRAIGHT_DISTANCE)
            new_path_segments.append(StraightLine(segment.end_position, extra_distance_point, is_instructable=False))
            new_path_segments.append(StraightLine(extra_distance_point, segment.end_position, go_back=True))
        elif isinstance(segment, RightTurn):
            new_path_segments.append(RightTurn(segment.start_position, segment.end_position, segment.turning_radius, segment.center))
            extra_distance_point = go_straight_extra_distance(segment.end_position, constants.EXTRA_RIGHT_TURN_STRAIGHT_DISTANCE)
            new_path_segments.append(StraightLine(segment.end_position, extra_distance_point, is_instructable=False))
            new_path_segments.append(StraightLine(extra_distance_point, segment.end_position, go_back=True))
    return OverallPath(new_path_segments)

def calculate_shortest_viable_path_with_extra_straight_distance(start_position, end_position, right_turning_radius, left_turning_radius, grid:Grid):
    paths = calculate_all_paths(start_position, end_position, right_turning_radius, left_turning_radius)
    shortest_path = None
    shortest_path_distance = float('inf')
    for path, path_object in paths.items():
        if path_object is not None:
            extra_distance_path = generate_overall_path_with_extra_straight_distance(path_object)
            collision_info = grid.check_path_collision(extra_distance_path.get_all_coordinates(), check_padding=True)
            if not collision_info['has_collision']:
                if extra_distance_path.adjusted_distance < shortest_path_distance:
                    shortest_path = extra_distance_path
                    shortest_path_distance = extra_distance_path.adjusted_distance
    return shortest_path