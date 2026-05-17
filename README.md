# pipe-route-solver

A* pathfinding solver for MEP pipe routing. Takes a voxel occupancy grid, a
rule set, and two flange positions, and finds the lowest-cost valid pipe route
between them.

Part of the MEP pipe routing pipeline:

```
voxel-clash-map  ──┐
                   ├──▶  pipe-route-solver  ──▶  cq-pipe-builder
mep-rules-engine  ──┘
```

## Usage

```python
from voxel_clash_map.models import VoxelGrid
from pipe_route_solver.models import CostConfig, Flange
from pipe_route_solver.solver import solve

flange_a = Flange(position=(0.0, 0.0, 0.0), normal=(1, 0, 0))
flange_b = Flange(position=(1000.0, 500.0, 0.0), normal=(-1, 0, 0))

# grid and rules loaded from their respective modules
route = solve(flange_a, flange_b, grid, rules, resolution_mm=100.0)

if route is None:
    print("No route found")
else:
    print(f"segments: {len(route.segments)}")
    print(f"bends:    {route.bend_count}")
    print(f"length:   {route.total_length_mm} mm")
```

## Cost tuning

```python
config = CostConfig(
    step_cost=1.0,           # base cost per voxel
    bend_penalty=10.0,       # cost per 90-degree bend
    open_space_penalty=2.0,  # cost per voxel away from walls/ceiling
)
route = solve(flange_a, flange_b, grid, rules, config=config)
```

## Deferred

- Arrival heading enforcement
- 45-degree bends
- Minimum leg length between bends
- Fall/gradient for gravity systems
- Multi-route solver
