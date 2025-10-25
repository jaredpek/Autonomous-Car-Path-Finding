#!/usr/bin/env python3
"""
Grid visualization for Dubins path planning
Shows the grid with obstacles, image points, backoff points, and start area
"""

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch
import numpy as np
from algo.lib.data_structures import Grid, Position
import math

class GridDisplay:
    def __init__(self, grid: Grid):
        self.grid = grid
        self.fig, self.ax = plt.subplots(1, 1, figsize=(12, 12))
        self.setup_plot()
        self.path_coordinates = []
    
    def setup_plot(self):
        """Setup the plot with proper scaling and labels"""
        self.ax.set_xlim(0, self.grid.grid_size)
        self.ax.set_ylim(0, self.grid.grid_size)
        self.ax.set_aspect('equal')
        self.ax.grid(True, alpha=0.3)
        self.ax.set_xlabel('X (cm)', fontsize=12)
        self.ax.set_ylabel('Y (cm)', fontsize=12)
        self.ax.set_title('Dubins Path Planning Grid', fontsize=14, fontweight='bold')
        
        # Set grid lines every 10cm (20x20 grid)
        self.ax.set_xticks(np.arange(0, self.grid.grid_size + 1, 10))
        self.ax.set_yticks(np.arange(0, self.grid.grid_size + 1, 10))
        self.ax.grid(True, alpha=0.5, linewidth=0.5)
    
    def draw_start_area(self):
        """Draw the start area"""
        start_zone = self.grid.start_zone
        width = start_zone['x_max'] - start_zone['x_min']
        height = start_zone['y_max'] - start_zone['y_min']
        
        # Draw start zone rectangle
        start_rect = Rectangle(
            (start_zone['x_min'], start_zone['y_min']), 
            width, height,
            linewidth=2, edgecolor='green', facecolor='lightgreen', alpha=0.3
        )
        self.ax.add_patch(start_rect)
        
        # Draw robot start position
        robot_x, robot_y = self.grid.robot_start
        robot_circle = Circle(
            (robot_x, robot_y), 
            self.grid.robot_size/2,
            linewidth=2, edgecolor='darkgreen', facecolor='green', alpha=0.7
        )
        self.ax.add_patch(robot_circle)
        
        # Add labels
        self.ax.text(start_zone['x_min'] + width/2, start_zone['y_min'] + height/2, 
                    'START ZONE', ha='center', va='center', fontweight='bold', color='darkgreen')
        self.ax.text(robot_x, robot_y, 'ROBOT', ha='center', va='center', 
                    fontweight='bold', color='white', fontsize=8)
    
    def draw_obstacles(self):
        """Draw all obstacles"""
        for obstacle in self.grid.obstacles:
            # Draw obstacle rectangle
            obstacle_rect = Rectangle(
                (obstacle.x, obstacle.y), 
                obstacle.size, obstacle.size,
                linewidth=2, edgecolor='red', facecolor='lightcoral', alpha=0.7
            )
            self.ax.add_patch(obstacle_rect)
            
            # Add obstacle ID
            center_x = obstacle.x + obstacle.size/2
            center_y = obstacle.y + obstacle.size/2
            self.ax.text(center_x, center_y, f'O{obstacle.id}', 
                        ha='center', va='center', fontweight='bold', color='darkred')
            
            # Draw image side indicator
            self.draw_image_side_indicator(obstacle)
    
    def draw_image_side_indicator(self, obstacle):
        """Draw indicator showing which side is the image side"""
        center_x, center_y = obstacle.center
        
        # Direction vectors for each side
        directions = {
            0: (1, 0),    # East
            90: (0, 1),   # North  
            180: (-1, 0), # West
            270: (0, -1)  # South
        }
        
        dx, dy = directions[obstacle.image_side]
        
        # Draw arrow pointing to image side
        arrow_length = obstacle.size * 0.3
        arrow_x = center_x + dx * arrow_length
        arrow_y = center_y + dy * arrow_length
        
        self.ax.annotate('', xy=(arrow_x, arrow_y), xytext=(center_x, center_y),
                        arrowprops=dict(arrowstyle='->', color='blue', lw=2))
        
        # Add side label
        side_names = {0: 'E', 90: 'N', 180: 'W', 270: 'S'}
        label_x = center_x + dx * (obstacle.size/2 + 5)
        label_y = center_y + dy * (obstacle.size/2 + 5)
        self.ax.text(label_x, label_y, side_names[obstacle.image_side], 
                    ha='center', va='center', fontweight='bold', color='blue', fontsize=10)
    
    def draw_image_points(self):
        """Draw image points"""
        for obstacle in self.grid.obstacles:
            if obstacle.image_point:
                img_x = obstacle.image_point['x']
                img_y = obstacle.image_point['y']
                
                # Draw image point
                img_circle = Circle(
                    (img_x, img_y), 3,
                    linewidth=2, edgecolor='blue', facecolor='lightblue', alpha=0.8
                )
                self.ax.add_patch(img_circle)
                
                # Draw orientation arrow
                orientation = obstacle.image_point['orientation']
                arrow_length = 8
                end_x = img_x + arrow_length * math.cos(math.radians(orientation))
                end_y = img_y + arrow_length * math.sin(math.radians(orientation))
                
                self.ax.annotate('', xy=(end_x, end_y), xytext=(img_x, img_y),
                                arrowprops=dict(arrowstyle='->', color='blue', lw=1.5))
                
                # Add label
                self.ax.text(img_x, img_y - 8, f'I{obstacle.id}', 
                            ha='center', va='center', fontweight='bold', color='blue', fontsize=8)
    
    def draw_backoff_points(self):
        """Draw backoff points"""
        for obstacle in self.grid.obstacles:
            if obstacle.backoff_point:
                back_x = obstacle.backoff_point['x']
                back_y = obstacle.backoff_point['y']
                
                # Draw backoff point
                back_circle = Circle(
                    (back_x, back_y), 3,
                    linewidth=2, edgecolor='orange', facecolor='lightyellow', alpha=0.8
                )
                self.ax.add_patch(back_circle)
                
                # Draw orientation arrow
                orientation = obstacle.backoff_point['orientation']
                arrow_length = 8
                end_x = back_x + arrow_length * math.cos(math.radians(orientation))
                end_y = back_y + arrow_length * math.sin(math.radians(orientation))
                
                self.ax.annotate('', xy=(end_x, end_y), xytext=(back_x, back_y),
                                arrowprops=dict(arrowstyle='->', color='orange', lw=1.5))
                
                # Add label
                self.ax.text(back_x, back_y - 8, f'B{obstacle.id}', 
                            ha='center', va='center', fontweight='bold', color='orange', fontsize=8)
    
    def draw_grid_overlay(self):
        """Draw the 20x20 grid overlay"""
        # Draw vertical lines every 10cm
        for x in np.arange(0, self.grid.grid_size + 1, 10):
            self.ax.axvline(x, color='gray', alpha=0.3, linewidth=0.5)
        
        # Draw horizontal lines every 10cm
        for y in np.arange(0, self.grid.grid_size + 1, 10):
            self.ax.axhline(y, color='gray', alpha=0.3, linewidth=0.5)
        
        # Add grid coordinates every 50cm
        for x in np.arange(0, self.grid.grid_size + 1, 50):
            self.ax.text(x, -5, f'{int(x)}', ha='center', va='top', fontsize=8, color='gray')
        
        for y in np.arange(0, self.grid.grid_size + 1, 50):
            self.ax.text(-5, y, f'{int(y)}', ha='right', va='center', fontsize=8, color='gray')
    
    def add_legend(self):
        """Add legend to the plot"""
        legend_elements = [
            patches.Patch(color='lightgreen', alpha=0.3, label='Start Zone'),
            patches.Patch(color='green', alpha=0.7, label='Robot'),
            patches.Patch(color='lightcoral', alpha=0.7, label='Obstacles'),
            patches.Patch(color='lightblue', alpha=0.8, label='Image Points'),
            patches.Patch(color='lightyellow', alpha=0.8, label='Backoff Points'),
            patches.Patch(color='blue', alpha=0.5, label='Image Side Direction'),
            patches.Patch(color='orange', alpha=0.5, label='Backoff Direction')
        ]
        
        self.ax.legend(handles=legend_elements, loc='upper right', bbox_to_anchor=(1, 1))

    def draw_path_coordinates(self):
        """Draw path coordinates"""
        for path in self.path_coordinates:
            coords = path['coordinates']
            if len(coords) > 0:
                # Extract x and y coordinates
                x_coords = [coord[0] for coord in coords]
                y_coords = [coord[1] for coord in coords]
                self.ax.plot(x_coords, y_coords, color=path['color'], linewidth=2, alpha=0.8)
    
    def display(self):
        """Display the complete grid visualization"""
        # Draw all components
        self.draw_grid_overlay()
        self.draw_start_area()
        self.draw_obstacles()
        self.draw_image_points()
        self.draw_backoff_points()
        self.draw_path_coordinates()
        self.add_legend()
        
        # Show the plot
        plt.tight_layout()
        plt.show()

    def add_path_coordinates(self, coordinates, color):
        self.path_coordinates.append({"coordinates": coordinates, "color": color})

    
    def save(self, filename='grid_visualization.png'):
        """Save the visualization to a file"""
        self.draw_grid_overlay()
        self.draw_start_area()
        self.draw_obstacles()
        self.draw_image_points()
        self.draw_backoff_points()
        self.add_legend()
        self.draw_path_coordinates()
        
        plt.tight_layout()
        plt.savefig(filename, dpi=300, bbox_inches='tight')
        print(f"Grid visualization saved as {filename}")


def create_sample_grid():
    """Create a sample grid with obstacles for demonstration"""
    grid = Grid(
        grid_size=200,
        image_distance=15,
        backoff_distance=40,
        left_turning_radius=25,
        right_turning_radius=25,
        robot_padding=13,
        grid_padding=10,
        robot_start=(15, 15),
        start_zone=(0, 0, 40, 40)
    )
    
    # Add some sample obstacles
    grid.add_obstacle(60, 60, 20, 0)    # East side imaging
    grid.add_obstacle(100, 80, 25, 90)  # North side imaging
    grid.add_obstacle(140, 120, 20, 180) # West side imaging
    grid.add_obstacle(80, 150, 25, 270)  # South side imaging
    grid.add_obstacle(160, 60, 20, 0)   # Another East side
    
    return grid


if __name__ == "__main__":
    # Create sample grid
    sample_grid = create_sample_grid()
    
    # Create and display visualization
    display = GridDisplay(sample_grid)
    display.display()
    
    # Optionally save to file
    # display.save('sample_grid.png')
