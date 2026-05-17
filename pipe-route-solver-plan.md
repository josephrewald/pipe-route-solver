# pipe-route-solver — Module Plan

*Owner: Joseph | Status: Not started | Last updated: May 2026*

---

## Context — where this fits

Third module built in the MEP pipe routing pipeline. Takes a voxel
occupancy grid, a rule set, and two flange positions, and finds a
valid pipe route between them using A* pathfinding.

This is the algorithmic core of the whole system. Everything else
is input/output plumbing around this module.

Dependencies:
- `voxel-clash-map` — provides the VoxelGrid
- `mep-rules-engine` — provides the RuleSet

This module does not depend on `ifc-flange-registry` — flanges are
passed in as simple position + normal vectors. For testing, these
can be hardcoded.

---

## What this module does

Finds the lowest-cost valid pipe route between two flange positions
through free voxel space, respecting hard constraints from the rules
engine and soft cost penalties that reflect good MEP routing practice.

---

## What this module does NOT do

- Does not read IFC files
- Does not produce geometry or CAD output (that is cq-pipe-builder)
- Does not handle 45 degree bends — 90 degrees only for now
- Does not enforce fall/gradient — deferred (sewer etc)
- Does not enforce minimum leg length — deferred
- Does not handle arrival heading constraint — reaching the target
  voxel is sufficient for now
- Does not handle multiple simultaneous routes

---

## Deferred (TODO)

- 45 degree bends
- Fall/gradient enforcement for gravity systems (sewer, drainage)
- Minimum leg length between bends
- Arrival heading constraint (pipe must arrive at flange B in the
  correct direction)
- Multi-route optimisation (routing all pipes simultaneously,
  aware of each other)
- Performance optimisation for large grids

---

## How A* works (brief)

A* finds the shortest path through a grid by maintaining an open
list of positions to explore and a closed list of positions already
explored. At each step it picks the most promising position based
on a score:

```
f = g + h
```

Where:
- `g` = actual cost to reach this position from the start
- `h` = estimated cost to reach the destination (the heuristic)
- `f` = total estimated route cost through this position

The heuristic must never overestimate the true cost — if it does,
A* may not find the optimal route. Taxi cab (Manhattan) distance
is the correct heuristic for orthogonal grid movement:

```
h = |x2-x1| + |y2-y1| + |z2-z1|
```

A* always explores the position with the lowest `f` score next,
naturally focusing search toward the destination.

---

## Inputs

### Flange positions

Two flanges, each defined by:
- `position: tuple[float, float, float]` — world coordinates in mm
- `normal: tuple[int, int, int]` — unit direction vector, one of
  the 6 orthogonal directions e.g. (1,0,0), (0,0,-1)

```python
@dataclass
class Flange:
    position: tuple[float, float, float]
    normal: tuple[int, int, int]
```

This is a minimal flange representation for the solver only. The
full flange registry output has more fields — the solver ignores them.

### Start and end positions

Derived from flanges before solving:

```python
start = flange_a.position + flange_a.normal * resolution_mm
end   = flange_b.position + flange_b.normal * resolution_mm
excluded_start = flange_a.position  # solver cannot step back into flange A
```

The solver starts one voxel out from flange A in the normal direction.
From the start position, all 5 non-reverse neighbours are valid first
moves (the excluded direction is back toward flange_a.position).

The solver terminates when it reaches the end position.

### VoxelGrid

From `voxel-clash-map`. The solver calls `grid.is_occupied(x, y, z)`
to check each candidate move.

### RuleSet

From `mep-rules-engine`. For the solver, the relevant fields are:
- `elbow_angles_deg` — only [90] for now
- `min_leg_mm` — ignored for now
- `min_diameter_mm` — used to check pipe fits through free space
  (future — for now treat pipe as infinitely thin)

### Cost config

A simple config controlling soft cost penalties:

```python
@dataclass
class CostConfig:
    step_cost: float = 1.0          # base cost per voxel moved
    bend_penalty: float = 10.0      # added cost per 90 degree bend
    open_space_penalty: float = 2.0 # extra cost per voxel in open space
                                    # (not adjacent to wall or ceiling)
```

Default values are a starting point — tune against real projects.

---

## Outputs

### Route

```python
@dataclass
class Segment:
    start: tuple[float, float, float]
    end: tuple[float, float, float]
    heading: tuple[int, int, int]
    length_mm: float

@dataclass
class Fitting:
    position: tuple[float, float, float]
    angle_deg: int   # 90 for now
    from_heading: tuple[int, int, int]
    to_heading: tuple[int, int, int]

@dataclass
class Route:
    segments: list[Segment]
    fittings: list[Fitting]
    total_cost: float
    total_length_mm: float
    bend_count: int
```

The route is expressed as straight segments and fittings (bends).
This is what the geometry builder needs to produce CadQuery output.

If no route is found, the solver returns `None` with a reason string.

---

## Solver state

Each node on the A* open list is:

```python
@dataclass
class SolverNode:
    position: tuple[float, float, float]  # current voxel world coords
    heading: tuple[int, int, int]         # current direction of travel
    g: float                              # cost from start to here
    h: float                              # estimated cost to end
    parent: SolverNode | None             # for path reconstruction
```

State is (position, heading) — not just position. Two nodes at the
same position but different headings are different states, because
a bend penalty applies when heading changes.

---

## Movement rules

From any state (position, heading), valid next moves are:

1. Continue straight — new position is position + heading, same heading,
   no bend penalty
2. Turn to any of 4 perpendicular directions — new heading is one of
   the 4 directions orthogonal to current heading, bend penalty applied
3. Cannot reverse — heading * -1 is always excluded

For each candidate move:
- Check new position is within grid bounds
- Check new position is not occupied (grid.is_occupied())
- Calculate step cost (base + open space penalty if applicable)
- Calculate bend penalty if heading changed
- Calculate new g score
- Calculate h score (taxi cab distance to end)

---

## Open space penalty

A voxel is considered "open space" if none of its 6 face-adjacent
neighbours are occupied. If at least one neighbour is occupied (wall,
slab, existing service), the voxel is considered "near structure" and
no penalty applies.

This naturally pushes routes toward walls and ceiling without
explicitly knowing which voxels are walls.

---

## Module structure

```
pipe-route-solver/
    pipe_route_solver/
        __init__.py
        models.py       # Flange, Route, Segment, Fitting, SolverNode,
                        # CostConfig — all Pydantic models
        heuristic.py    # taxi cab distance function
        neighbours.py   # valid move generation from a given state
        cost.py         # step cost and bend penalty calculation
        solver.py       # A* implementation, public solve() function
    tests/
        test_solver.py
    README.md
    pyproject.toml
```

---

## Step 1 — Data models

*Checkpoint: read models.py (~5 min)*

Claude Code creates `models.py` with plain Python dataclasses:
Flange, Segment, Fitting, Route, SolverNode, CostConfig.
No Pydantic here — all models are internal to the solver.
Easy to migrate to Pydantic later if serialisation is needed.

No logic. Data shapes only.

**Instructions for Claude Code:**
> Create models.py in pipe_route_solver/. Plain Python dataclasses (not Pydantic):
> Flange (position, normal), Segment (start, end, heading, length_mm),
> Fitting (position, angle_deg, from_heading, to_heading), Route
> (segments, fittings, total_cost, total_length_mm, bend_count),
> SolverNode (position, heading, g, h, parent as optional SolverNode),
> CostConfig (step_cost=1.0, bend_penalty=10.0, open_space_penalty=2.0).
> Include docstrings. No logic.

---

## Step 2 — Heuristic

*Checkpoint: read heuristic.py (~2 min)*

Claude Code creates `heuristic.py` with one function:

```python
def taxi_cab(a: tuple, b: tuple, resolution_mm: float) -> float:
    """Manhattan distance between two world coordinate positions."""
```

Simple arithmetic. Include a docstring explaining why taxi cab is
the correct heuristic for orthogonal grid movement (never
overestimates, consistent with actual movement cost).

**Instructions for Claude Code:**
> Create heuristic.py in pipe_route_solver/. One function: taxi_cab().
> Manhattan distance: sum of absolute differences in x, y, z divided
> by resolution_mm to get distance in voxel steps. Include docstring
> explaining why this is correct for orthogonal movement.

---

## Step 3 — Neighbour generation

*Checkpoint: read neighbours.py (~5 min)*

Claude Code creates `neighbours.py` with one function:

```python
def get_neighbours(
    position: tuple,
    heading: tuple,
    grid: VoxelGrid,
    resolution_mm: float,
    excluded: tuple | None = None
) -> list[tuple[tuple, tuple]]:
    """Return valid (position, heading) pairs from current state.
    
    excluded is only used for the very first move to block stepping
    back into flange A. Pass None for all subsequent calls.
    """
```

Logic:
1. Generate all 6 orthogonal directions
2. Exclude the reverse of current heading
3. If excluded is not None, exclude that position (first move only —
   blocks stepping back into flange A)
4. For each remaining direction, compute new position
5. Check bounds and occupancy
6. Return valid (new_position, new_heading) pairs

**Instructions for Claude Code:**
> Create neighbours.py in pipe_route_solver/. One function:
> get_neighbours(). excluded is tuple | None, default None — only
> passed as flange_a.position for the very first move, None for all
> subsequent calls. Generate candidate moves, exclude reverse of
> current heading, exclude the excluded position if not None.
> For each: compute new position, check grid bounds, check not
> occupied via grid.is_occupied(). Return list of valid
> (new_position, new_heading) tuples.

---

## Step 4 — Cost function

*Checkpoint: read cost.py (~5 min)*

Claude Code creates `cost.py` with one function:

```python
def step_cost(
    new_position: tuple,
    new_heading: tuple,
    current_heading: tuple,
    grid: VoxelGrid,
    config: CostConfig
) -> float:
    """Calculate cost of moving to new_position with new_heading."""
```

Logic:
1. Start with base step_cost
2. If heading changed, add bend_penalty
3. Check if new_position is open space (no occupied face-adjacent
   neighbours) — if so, add open_space_penalty
4. Return total

**Instructions for Claude Code:**
> Create cost.py in pipe_route_solver/. One function: step_cost().
> Base cost plus bend penalty if heading changed, plus open space
> penalty if new position has no occupied face-adjacent neighbours.
> Open space check: test all 6 face-adjacent voxels via
> grid.is_occupied(), if none are occupied add open_space_penalty.

---

## Step 5 — A* solver

*Checkpoint: read solver.py (~10 min — the meaty one)*

Claude Code creates `solver.py` with one public function:

```python
def solve(
    flange_a: Flange,
    flange_b: Flange,
    grid: VoxelGrid,
    rules: RuleSet,
    config: CostConfig | None = None,
    resolution_mm: float = 100.0
) -> Route | None:
    """Find lowest-cost valid pipe route between two flanges.
    Returns None if no route exists."""
```

A* implementation:
1. Compute start and end positions from flanges
2. Initialise open list (priority queue ordered by f score)
3. Add start node to open list
4. Loop:
   a. Pop lowest f node from open list
   b. If position == end, reconstruct and return Route
   c. Add to closed set
   d. Get neighbours
   e. For each neighbour:
      - Skip if in closed set
      - Calculate g, h, f
      - Add to open list if not already there with lower cost
5. If open list empty, return None

Use Python's `heapq` for the priority queue.

After finding the path, convert the list of SolverNodes into a
Route — group consecutive nodes with the same heading into Segments,
and mark heading changes as Fittings.

**Instructions for Claude Code:**
> Create solver.py in pipe_route_solver/. One public function: solve().
> Full A* implementation using heapq as priority queue. State is
> (position, heading). Use get_neighbours() from neighbours.py,
> step_cost() from cost.py, taxi_cab() from heuristic.py. After path
> found, convert node list to Route: consecutive same-heading nodes
> become one Segment, heading changes become Fittings. Return None
> if open list exhausted with no path found. Log progress to stderr
> (nodes explored, path length) so user can see it working.

---

## Step 6 — Tests

*Checkpoint: read test_solver.py (~10 min)*

Claude Code creates `tests/test_solver.py`.

Tests use synthetic VoxelGrids — no IFC file needed. Build grids
programmatically with known occupied voxels.

Scenarios to test:

```python
@pytest.mark.parametrize("scenario, expected", [
    ("straight_line",    "found"),    # no obstacles, direct path
    ("single_bend",      "found"),    # one obstacle forcing one turn
    ("two_bends",        "found"),    # L-shape route
    ("fully_blocked",    None),       # no valid path exists
    ("prefers_walls",    "found"),    # two valid paths, check solver
                                     # picks the one near walls
])
```

For each scenario, build a minimal VoxelGrid with known geometry,
define two flange positions, run the solver, assert the result.

**Instructions for Claude Code:**
> Create tests/test_solver.py. Build synthetic VoxelGrid objects
> programmatically (no IFC needed — directly populate the occupied
> set). Write parametrized pytest tests for: straight line route,
> single bend, two bends, fully blocked (expect None), and a case
> with two valid paths where the wall-adjacent one should win.
> Assert route is found or None as expected. For found routes,
> assert bend_count matches expected.

---

## Step 7 — README and packaging

*Checkpoint: read README.md (~2 min)*

Claude Code creates README.md and pyproject.toml.

**Instructions for Claude Code:**
> Create README.md and pyproject.toml. Package name pipe-route-solver,
> Python 3.11+, dependencies: voxel-clash-map, mep-rules-engine.
> No Pydantic dependency — all models are plain dataclasses. README usage example: create two Flanges, load
> a VoxelGrid and RuleSet, call solve(), print the route summary
> (segment count, bend count, total length).

---

## Future work

- 45 degree bends
- Fall/gradient for gravity systems
- Minimum leg length enforcement
- Arrival heading constraint
- Pipe diameter and clearance — treat pipe as occupying multiple voxels
  based on its outer diameter plus required clearance. Cross-service
  separation is then handled automatically by the occupancy check —
  no special clearance logic needed. Coordinate with voxel-clash-map
  clearance inflation TODO.
- Multi-route solver (route all pipes simultaneously)
- Performance profiling on large grids
- Bidirectional A* (search from both ends simultaneously — faster
  for long routes)

---

## Notes and decisions

- State is (position, heading) — not just position. Bend penalty
  requires knowing when heading changes.
- Taxi cab heuristic — correct for orthogonal movement, never
  overestimates, consistent with actual move cost.
- 5 valid moves per state — no reversal allowed.
- Start is one voxel out from flange A in normal direction.
- End is one voxel out from flange B in normal direction.
- Arrival heading not enforced for now — reaching end voxel is enough.
- Open space penalty implemented via neighbour occupancy check —
  no explicit wall/ceiling detection needed.
- heapq used for priority queue — standard Python, no extra dependency.
- Give each step to Claude Code independently.
- Read output at every checkpoint before proceeding.
- 15 minutes per checkpoint maximum (Step 5 and 6 may need more time).
