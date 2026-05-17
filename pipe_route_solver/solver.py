"""
solver.py — A* pipe route solver

Public interface: solve()

State is (position, heading) — not just position. Two nodes at the same
position but different headings are different states because a bend penalty
applies when heading changes.

heapq is used as the priority queue, ordered by f = g + h.
"""

from __future__ import annotations

import heapq
import sys

from pipe_route_solver.cost import step_cost
from pipe_route_solver.heuristic import taxi_cab
from pipe_route_solver.models import CostConfig, Fitting, Flange, Route, Segment, SolverNode
from pipe_route_solver.neighbours import get_neighbours


def solve(
    flange_a: Flange,
    flange_b: Flange,
    grid,
    rules,
    config: CostConfig | None = None,
    resolution_mm: float = 100.0,
) -> Route | None:
    """Find the lowest-cost valid pipe route between two flanges.

    The solver starts one voxel out from flange A in its normal direction and
    terminates when it reaches one voxel out from flange B in its normal
    direction.

    Args:
        flange_a:      source flange (position + normal).
        flange_b:      destination flange (position + normal).
        grid:          VoxelGrid from voxel-clash-map.
        rules:         RuleSet from mep-rules-engine (reserved for future use).
        config:        cost penalties — defaults to CostConfig() if None.
        resolution_mm: voxel size in mm (default 100 mm).

    Returns:
        Route if a path is found, None otherwise.
    """
    if config is None:
        config = CostConfig()

    start = _offset(flange_a.position, flange_a.normal, resolution_mm)
    end   = _offset(flange_b.position, flange_b.normal, resolution_mm)

    h0 = taxi_cab(start, end, resolution_mm)
    start_node = SolverNode(
        position=start,
        heading=flange_a.normal,
        g=0.0,
        h=h0,
        parent=None,
    )

    # open list — heap of SolverNodes ordered by f score
    open_heap: list[SolverNode] = []
    heapq.heappush(open_heap, start_node)

    # best g score seen for each (position, heading) state
    best_g: dict[tuple, float] = {(start, flange_a.normal): 0.0}

    nodes_explored = 0

    while open_heap:
        node = heapq.heappop(open_heap)

        state = (node.position, node.heading)

        # stale entry — a cheaper path to this state was already found
        if node.g > best_g.get(state, float("inf")):
            continue

        nodes_explored += 1

        if node.position == end:
            print(
                f"[solver] path found — nodes explored: {nodes_explored}",
                file=sys.stderr,
            )
            return _build_route(node, resolution_mm, node.g)

        # excluded is only used on the very first move to block stepping back
        # into flange A
        excluded = flange_a.position if node.parent is None else None

        neighbours = get_neighbours(
            position=node.position,
            heading=node.heading,
            grid=grid,
            resolution_mm=resolution_mm,
            excluded=excluded,
        )

        for new_position, new_heading in neighbours:
            move_cost = step_cost(
                new_position=new_position,
                new_heading=new_heading,
                current_heading=node.heading,
                grid=grid,
                config=config,
                resolution_mm=resolution_mm,
            )
            new_g = node.g + move_cost
            new_state = (new_position, new_heading)

            if new_g < best_g.get(new_state, float("inf")):
                best_g[new_state] = new_g
                new_h = taxi_cab(new_position, end, resolution_mm)
                new_node = SolverNode(
                    position=new_position,
                    heading=new_heading,
                    g=new_g,
                    h=new_h,
                    parent=node,
                )
                heapq.heappush(open_heap, new_node)

    print(
        f"[solver] no path found — nodes explored: {nodes_explored}",
        file=sys.stderr,
    )
    return None


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _offset(
    position: tuple[float, float, float],
    normal: tuple[int, int, int],
    resolution_mm: float,
) -> tuple[float, float, float]:
    """Return position shifted one voxel in the normal direction."""
    return (
        position[0] + normal[0] * resolution_mm,
        position[1] + normal[1] * resolution_mm,
        position[2] + normal[2] * resolution_mm,
    )


def _build_route(
    goal_node: SolverNode,
    resolution_mm: float,
    total_cost: float,
) -> Route:
    """Reconstruct a Route from the goal node by walking the parent chain.

    Consecutive nodes with the same heading are grouped into Segments.
    Heading changes become Fittings.
    """
    # walk parent chain and reverse to get start -> end order
    nodes: list[SolverNode] = []
    node: SolverNode | None = goal_node
    while node is not None:
        nodes.append(node)
        node = node.parent
    nodes.reverse()

    segments: list[Segment] = []
    fittings: list[Fitting] = []
    total_length_mm = 0.0
    bend_count = 0

    # group consecutive nodes by heading
    group_start_idx = 0
    for i in range(1, len(nodes) + 1):
        # flush group when heading changes or we reach the end of the list
        if i == len(nodes) or nodes[i].heading != nodes[group_start_idx].heading:
            group = nodes[group_start_idx:i]
            seg_length = (len(group) - 1) * resolution_mm
            segments.append(Segment(
                start=group[0].position,
                end=group[-1].position,
                heading=group[0].heading,
                length_mm=seg_length,
            ))
            total_length_mm += seg_length

            # add fitting at the boundary between this group and the next
            if i < len(nodes):
                fittings.append(Fitting(
                    position=group[-1].position,
                    angle_deg=90,
                    from_heading=group[-1].heading,
                    to_heading=nodes[i].heading,
                ))
                bend_count += 1

            group_start_idx = i

    return Route(
        segments=segments,
        fittings=fittings,
        total_cost=total_cost,
        total_length_mm=total_length_mm,
        bend_count=bend_count,
    )
