from algo.lib.data_structures import Grid, Position
from algo.lib.display_grid import GridDisplay
from algo.lib.path_matrix import PathMatrix
from typing import List, Tuple
import math
import requests
from algo.lib import constants
# from lib.command_executor import process_instructions

def build_hardcoded_grid() -> Grid:
    """
    Create a grid with pre-defined parameters and obstacles.
    Adjust these values to match your scene.
    """
    grid = Grid(
        grid_size=200,
        image_distance=35,
        left_turning_radius=8,
        right_turning_radius=15,
        robot_padding=5,
        robot_start=(10, 10),
    )

    # Hardcoded obstacles: (x, y, size, image_side_degrees)
    # image_side_degrees: east=0, north=90, west=180, south=270
    obstacles: List[Tuple[int, int, int, int]] = [
        # (40, 50, 10, 90),
        # (80, 80, 10, 0),
        # (60, 130, 10, 180),
        # (40, 180, 10, 0),
        # (150, 100, 10, 270),
        # (130, 160, 10, 0),
        # (120, 10, 10, 90),
        # (10, 100, 10, 0),

        (60, 30, 10, 90),
        (80, 160, 10, 0),
        (170, 100, 10, 180),
        (20, 100, 10, 0),
        (90, 40, 10, 0),
        (60, 140, 10, 270),
        (10, 180, 10, 0),
        (110, 130, 10, 0),
        (90, 110, 10, 270),
        (40, 130, 10, 90),
    ]

    for x, y, size, side_deg in obstacles:
        grid.add_obstacle(x, y, size, side_deg)

    return grid

def run():
    display_grid = True
    
    grid = build_hardcoded_grid()

    if display_grid:
        display = GridDisplay(grid)

    path_matrix = PathMatrix(grid)
    # hamiltonian_path = path_matrix.calculate_hamiltonian_path()

    best_path = path_matrix.get_best_path()
    
    additional_path = None
    if (len(best_path['path']) - 1) < len(path_matrix.grid.obstacles):
        obstacles_remaining = [ob.id for ob in path_matrix.grid.obstacles if ob.id not in best_path['path']]
        last_x, last_y, last_d = path_matrix.get_position_to_api(*best_path['path_sequence'][-1].all_coordinates[-1])
        additional_path = requests.post('http://127.0.0.1:5000/path', json={
            'obstacles': path_matrix.get_obstacles_to_api(),
            'retrying': False,
            'robot_dir': last_d,
            'robot_x': last_x,
            'robot_y': last_y,
            'targets': obstacles_remaining,
        }).json()['data']

    additional_commands = []
    additional_overall_path = None
    if additional_path:
        additional_commands = path_matrix.get_commands_from_api(additional_path["parsed_commands"])
        additional_overall_path = path_matrix.get_overall_path_from_api(additional_path["path"])
    instructions = []

    # for path in hamiltonian_path['path_sequence']:
    for path in best_path['path_sequence']:
        if display_grid:
            display.add_path_coordinates(path.get_all_coordinates(), "blue")

        instructions.extend(path.get_instructions())
        instructions.append(f"UVBACK {grid.image_distance - 12}")
        instructions.append(f"TAKEIMAGE")
        instructions.append(f"UVBACK {grid.backoff_distance - 12}")

    if display_grid and additional_overall_path:
        display.add_path_coordinates(additional_overall_path.get_all_coordinates(), "blue")

    instructions += additional_commands
    print(instructions)

    if display_grid:
        display.save("grid_visualization.png")

    # Optionally still visualize
    # display.display()

    # Execute instructions over STM serial with interactive prompts and UVBACK handling
    # process_instructions(instructions)
