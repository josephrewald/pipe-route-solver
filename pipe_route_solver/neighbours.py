"""
neighbours.py — valid move generation for pipe-route-solver

From any state (position, heading), a pipe can:
  1. Continue straight — same heading, no bend
  2. Turn to any of the 4 perpendicular directions — bend applies
  3. Cannot reverse — the opposite of current heading is excluded

The excluded parameter is used only for the very first move to prevent
the solver stepping back into flange A's position.
"""

ALL_DIRECTIONS: tuple[tuple[int, int, int], ...] = (
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
)


def get_neighbours(
    position: tuple[float, float, float],
    heading: tuple[int, int, int],
    grid,
    resolution_mm: float,
    excluded: tuple[float, float, float] | None = None,
) -> list[tuple[tuple[float, float, float], tuple[int, int, int]]]:
    """Return valid (position, heading) pairs reachable from the current state.

    Args:
        position:      current voxel world coordinates (mm).
        heading:       current direction of travel.
        grid:          VoxelGrid — is_occupied() raises ValueError if out of bounds.
        resolution_mm: voxel size in mm.
        excluded:      if not None, skip the candidate whose new position equals
                       this coordinate. Used only on the first move to block
                       stepping back into flange A.

    Returns:
        List of (new_position, new_heading) tuples for all valid moves.
    """
    reverse = (-heading[0], -heading[1], -heading[2])
    results = []

    for direction in ALL_DIRECTIONS:
        if direction == reverse:
            continue

        new_position = (
            position[0] + direction[0] * resolution_mm,
            position[1] + direction[1] * resolution_mm,
            position[2] + direction[2] * resolution_mm,
        )

        if excluded is not None and new_position == excluded:
            continue

        try:
            occupied = grid.is_occupied(*new_position)
        except ValueError:
            continue  # out of bounds — skip

        if occupied:
            continue

        results.append((new_position, direction))

    return results
