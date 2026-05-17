"""
heuristic.py — A* heuristic for pipe-route-solver

Manhattan (taxi cab) distance is the correct heuristic for orthogonal grid
movement. It never overestimates the true cost because the solver can only
move in axis-aligned steps — there is no shorter path than the sum of
absolute differences in each axis. A heuristic that never overestimates is
called admissible, and admissibility guarantees A* finds the optimal route.
"""


def taxi_cab(
    a: tuple[float, float, float],
    b: tuple[float, float, float],
    resolution_mm: float,
) -> float:
    """Return the Manhattan distance between two world coordinate positions
    expressed in voxel steps.

    Dividing by resolution_mm converts mm distance to voxel steps, keeping
    the heuristic on the same scale as the g cost (which increments by 1.0
    per step by default).

    Args:
        a:             start position in world coordinates (mm).
        b:             end position in world coordinates (mm).
        resolution_mm: voxel size in mm.

    Returns:
        Estimated number of voxel steps between a and b.
    """
    return (abs(b[0] - a[0]) + abs(b[1] - a[1]) + abs(b[2] - a[2])) / resolution_mm
