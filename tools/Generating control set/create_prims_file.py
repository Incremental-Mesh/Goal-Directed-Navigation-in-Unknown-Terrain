"""
This module contains functions for saving generated primitives to a file.
The resulting file can be loaded by the C++ planner (via ControlSet::load_primitives)
and used for search.

It also handles the generation of symmetrical primitives (rotations by 90 degrees).
"""

from typing import List, Tuple, Optional
from fractions import Fraction
from pathlib import Path
import copy  # copy.deepcopy allows deep copying of class instances including internal structures
import math
import matplotlib
import sys
import numpy as np

# Adjust path to point to tools/common/
sys.path.append(str(Path(__file__).resolve().parents[1] / "common"))
from KC_structs import *
from KC_graphics import *

def _sample_primitive(traj: ShortTrajectory, ds: float = 0.1) -> List[Tuple[float, float]]:
    # The optimizer stops within a tolerance. The lattice transition itself
    # starts at the origin and ends at the exact serialized grid pose.
    start = (0.0, 0.0)
    goal = (int(traj.goal.x), int(traj.goal.y))
    points = list(zip(traj.sample_x(ds=ds), traj.sample_y(ds=ds)))
    if len(points) < 2:
        return [start, goal]
    points[0], points[-1] = start, goal
    return points


def _collision_trace(points: List[Tuple[float, float]]) -> List[Tuple[int, int]]:
    """Walk the serialized polyline in order through integer-centered grid cells."""
    # Shift the grid so floor() gives the cell index. Exact crossing times
    # distinguish a diagonal corner crossing from a short visit to a side cell.
    half = Fraction(1, 2)
    grid_points = [(Fraction(x) + half, Fraction(y) + half) for x, y in points]
    cells = [(math.floor(grid_points[0][1]), math.floor(grid_points[0][0]))]
    for (x0, y0), (x1, y1) in zip(grid_points, grid_points[1:]):
        if (x0, y0) == (x1, y1):
            continue
        times = {0, 1}
        for start, end in ((x0, x1), (y0, y1)):
            low, high = sorted((start, end))
            for boundary in range(math.floor(low) + 1, math.ceil(high)):
                times.add((boundary - start) / (end - start))

        # Each open interval between crossings lies in one cell. Coincident
        # crossings advance diagonally, as allowed by the mesh step table.
        ordered = sorted(times)
        for enter, leave in zip(ordered, ordered[1:]):
            t = (enter + leave) * half
            cell = (math.floor(y0 + t * (y1 - y0)), math.floor(x0 + t * (x1 - x0)))
            if cell != cells[-1]:
                cells.append(cell)
    return cells


def get_prim_collision(traj: ShortTrajectory) -> List[Tuple[int, int]]:
    return _collision_trace(_sample_primitive(traj))

def save_primitive(file: str, prim: ShortTrajectory, theta_discrete: Theta) -> None: 
    """
    Appends a single primitive to a text file in the specific format required by the planner.
    """
    points = _sample_primitive(prim)
    length = max(math.fsum(math.dist(a, b) for a, b in zip(points, points[1:])),
                 math.dist(points[0], points[-1]))  # Guard against roundoff on straight paths.
    
    # Initialize static counter if it doesn't exist
    if not hasattr(save_primitive, "prim_id"):
        save_primitive.prim_id = 0
    else:
        save_primitive.prim_id += 1
    
    # Open in APPEND mode ('a') to avoid overwriting previous primitives
    with open(file, "a") as f:  
        f.write(f"===== prim description: =====\n")

        # 1. Start Heading (Discrete index)
        # We don't write coordinates because ControlSet primitives always start at (0,0).
        f.write(f"start heading (number): {theta_discrete.num_angle(prim.start.theta)}\n") 
        
        # 2. Goal State (Discrete indices)
        # Convert continuous coordinates to grid indices (i, j). 
        # Note: i corresponds to y (row), j corresponds to x (col).
        f.write(f"goal state (i, j, heading num): {int(prim.goal.y)} {int(prim.goal.x)} {theta_discrete.num_angle(prim.goal.theta)}\n")

        # 3. Metrics
        f.write(f"length is: {length}\n")
        f.write(f"turning on: {theta_discrete.dist(prim.start.theta, prim.goal.theta)}\n") # Discrete heading difference
        f.write(f"total heading change: {prim.total_heading_change()}\n")
        f.write(f"prim ID is: {save_primitive.prim_id}\n")
        
        # 4. Trajectory geometry (x, y)
        # Used for visualization or drawing. Sampled at a coarser step (e.g., 0.1).
        f.write(f"trajectory is:\n")  
        for x, y in points:
            f.write(f"{x} {y}\n")  
        f.write(f"---\n")

        # 5. Collision footprint (i, j)
        f.write(f"collision is:\n")
        for i, j in _collision_trace(points):
            f.write(f"{i} {j}\n")
        f.write(f"---\n")

        f.write("prim end\n")
        
        
def save_and_show(file: str, prim: ShortTrajectory, theta_discrete: Theta, 
                  central_sym: bool = True, show: bool = True, ax: Optional[matplotlib.axes.Axes] = None):
    """
    Wrapper function to save a primitive and optionally its symmetrical variations.
    Can also visualize the primitives on a plot.

    Args:
        file: Output file path.
        prim: The base primitive (ShortTrajectory).
        theta_discrete: Discretization logic.
        central_sym: If True, generates and saves 3 additional versions rotated by 
                     +90, +180, and +270 degrees (rotational symmetry).
        show: If True, plots the primitives using KC_graphics.
        ax: Matplotlib axes for plotting.
        
    Note: If show=True and central_sym=True, 4 primitives will be drawn in 
    Red (base), Green (+90), Blue (+180), Yellow (+270).
    """
    
    # Cache goal parameters
    x, y, theta, k = prim.goal.x, prim.goal.y, prim.goal.theta, prim.goal.k
    
    # Work with a deep copy to preserve the original object
    current_prim = copy.deepcopy(prim)
    
    # 1. Save Base Primitive (0 degrees)
    save_primitive(file, current_prim, theta_discrete)
    if show: show_trajectory(current_prim, col="r", ax=ax)
        
    if central_sym:
        # 2. Rotate +90 degrees (Red -> Green)
        # Rotate start heading
        current_prim.start.theta += np.pi/2
        # Rotate goal state: (x, y) -> (-y, x)
        current_prim.goal = State(-y, x, theta+np.pi/2, k)
        
        # Note: Internal parameters (length, curvature profile) do not change with rotation.
        # Only start/goal states change. The sample_x/sample_y functions will respect the new start angle.
        save_primitive(file, current_prim, theta_discrete)
        if show: show_trajectory(current_prim, col="g", ax=ax)
            
        # 3. Rotate +180 degrees (Green -> Blue)
        current_prim.start.theta += np.pi/2 
        current_prim.goal = State(-x, -y, theta+2*np.pi/2, k) # (x, y) -> (-x, -y)
        save_primitive(file, current_prim, theta_discrete)
        if show: show_trajectory(current_prim, col="b", ax=ax)
            
        # 4. Rotate +270 degrees (Blue -> Yellow)
        current_prim.start.theta += np.pi/2
        current_prim.goal = State(y, -x, theta+3*np.pi/2, k) # (x, y) -> (y, -x)
        save_primitive(file, current_prim, theta_discrete)
        if show: show_trajectory(current_prim, col="y", ax=ax)
