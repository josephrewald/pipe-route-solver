"""
models.py — data models for pipe-route-solver

Plain Python dataclasses. No Pydantic — all models are internal to the solver.
All coordinates are in mm (world space).
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Flange:
    """
    A pipe connection point defined by its world position and face direction.

    position: world coordinates (mm) of the flange face centre.
    normal:   unit direction vector pointing away from the flange into free space,
              one of the 6 orthogonal directions e.g. (1,0,0), (0,0,-1).
    """

    position: tuple[float, float, float]
    normal: tuple[int, int, int]


@dataclass
class Segment:
    """
    A straight run of pipe between two points.

    start:     world coordinates (mm) of the segment start.
    end:       world coordinates (mm) of the segment end.
    heading:   unit direction vector of travel, e.g. (1,0,0).
    length_mm: length of this segment in mm.
    """

    start: tuple[float, float, float]
    end: tuple[float, float, float]
    heading: tuple[int, int, int]
    length_mm: float


@dataclass
class Fitting:
    """
    A bend fitting where the pipe changes direction.

    position:     world coordinates (mm) of the bend centre.
    angle_deg:    bend angle in degrees (90 for now).
    from_heading: direction of travel arriving at the bend.
    to_heading:   direction of travel leaving the bend.
    """

    position: tuple[float, float, float]
    angle_deg: int
    from_heading: tuple[int, int, int]
    to_heading: tuple[int, int, int]


@dataclass
class Route:
    """
    A complete pipe route between two flanges.

    segments:        ordered list of straight pipe runs.
    fittings:        ordered list of bends between segments.
    total_cost:      A* cost of this route (lower is better).
    total_length_mm: sum of all segment lengths in mm.
    bend_count:      number of 90-degree bends.
    """

    segments: list[Segment] = field(default_factory=list)
    fittings: list[Fitting] = field(default_factory=list)
    total_cost: float = 0.0
    total_length_mm: float = 0.0
    bend_count: int = 0


@dataclass
class SolverNode:
    """
    A node on the A* open list.

    State is (position, heading) — not just position. Two nodes at the same
    position but different headings are different states because a bend penalty
    applies when the heading changes.

    position: world coordinates (mm) of the current voxel.
    heading:  current direction of travel.
    g:        actual cost from the start node to this node.
    h:        estimated cost from this node to the goal (heuristic).
    parent:   the node this was reached from, for path reconstruction.
    """

    position: tuple[float, float, float]
    heading: tuple[int, int, int]
    g: float
    h: float
    parent: SolverNode | None = field(default=None, compare=False)

    @property
    def f(self) -> float:
        """Total estimated cost through this node."""
        return self.g + self.h

    def __lt__(self, other: SolverNode) -> bool:
        """heapq requires ordering — compare by f score."""
        return self.f < other.f


@dataclass
class CostConfig:
    """
    Soft cost penalties used by the solver.

    step_cost:          base cost per voxel moved (default 1.0).
    bend_penalty:       extra cost per 90-degree bend (default 10.0).
    open_space_penalty: extra cost per voxel with no occupied face-adjacent
                        neighbours (default 2.0). Encourages routes to hug
                        walls and ceiling rather than float through open space.
    """

    step_cost: float = 1.0
    bend_penalty: float = 10.0
    open_space_penalty: float = 2.0
