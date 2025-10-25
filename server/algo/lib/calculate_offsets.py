import math

from algo.lib.constants import IMAGE_CENTRE_X, POSITION_OFFSET_RATIO, DISTANCE_BETWEEN_IMAGE_POINT_AND_BACKOFF_POINT


def calculate_horizontal_offset(x1, x2):
    centre_x = (x1 + x2) // 2
    offset_pixels = centre_x - IMAGE_CENTRE_X

    # if < 0, actual position is left of expected position
    calculated_offset_distance = - (offset_pixels / POSITION_OFFSET_RATIO)
    print(f"Calculated Distance Offset: {calculated_offset_distance} cm")

    return calculated_offset_distance


def calculate_angle_offset(x1, x2, distance):
    centre_x = (x1 + x2) // 2
    offset_pixels = centre_x - IMAGE_CENTRE_X

    # if < 0, actual heading is clockwise of expected heading
    calculated_offset_angle = math.acos(DISTANCE_BETWEEN_IMAGE_POINT_AND_BACKOFF_POINT / distance) * (-1 if offset_pixels < 0 else 1)
    print(f"Calculated Angle Offset: {calculated_offset_angle} radians")

    return calculated_offset_angle
