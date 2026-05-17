"""
cost.py — step cost calculation for pipe-route-solver

Cost has three components:
  1. Base step cost — paid on every move
  2. Bend penalty — paid when heading changes (a 90-degree fitting is needed)
  3. Open space penalty — paid when the new voxel has no occupied face-adjacent
     neighbours. Encourages routes to hug walls and ceiling without needing to
     know explicitly which voxels are walls.

Out-of-bounds neighbours count as structure — a voxel at the grid boundary
is treated as near structure and does not attract the open space penalty.
"""

from pipe_route_solver.models import CostConfig

ALL_DIRECTIONS: tuple[tuple[int, int, int], ...] = (
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
)


def step_cost(
    new_position: tuple[float, float, float],
    new_heading: tuple[int, int, int],
    current_heading: tuple[int, int, int],
    grid,
    config: CostConfig,
    resolution_mm: float,
) -> float:
    """Calculate the cost of moving to new_position with new_heading.

    Args:
        new_position:    world coordinates (mm) of the voxel being moved into.
        new_heading:     direction of travel after this move.
        current_heading: direction of travel before this move.
        grid:            VoxelGrid — is_occupied() raises ValueError if out of bounds.
        config:          CostConfig controlling penalty magnitudes.
        resolution_mm:   voxel size in mm (used to compute neighbour positions).

    Returns:
        Cost of this single move.
    """
    cost = config.step_cost

    if new_heading != current_heading:
        cost += config.bend_penalty

    if _is_open_space(new_position, grid, resolution_mm):
        cost += config.open_space_penalty

    return cost


def _is_open_space(
    position: tuple[float, float, float],
    grid,
    resolution_mm: float,
) -> bool:
    """Return True if none of the 6 face-adjacent neighbours are occupied or out of bounds.

    A voxel is considered near structure if at least one neighbour is occupied.
    Out-of-bounds neighbours also count as structure — a voxel at the grid
    boundary has the grid edge behind it and should not be penalised as floating
    in open space.
    """
    for direction in ALL_DIRECTIONS:
        neighbour = (
            position[0] + direction[0] * resolution_mm,
            position[1] + direction[1] * resolution_mm,
            position[2] + direction[2] * resolution_mm,
        )
        try:
            if grid.is_occupied(*neighbour):
                return False
        except ValueError:
            return False  # out of bounds counts as structure

    return True
