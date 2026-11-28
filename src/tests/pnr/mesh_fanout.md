# mesh_fanout

Route a 240-cell register tree through incremental placement and routing.
Run with `ctest -R '^pnr\.mesh_fanout$'`.
The fixture uses a synthetic 20 by 20 grid and one register per Tile.
Each Crossbar has eight parallel jumps in each cardinal direction.

## Geometry

- Each SRC and DST ID encodes its jump's displacement and lane.
- Every jump has a matching resolved landing for the adjacent Tile.
- The 239 edges form a tree with up to three children per driver.

## Incremental routing

- Admit 30 cells in each of eight PnR runs.
- Complete one Basic trunk per admitted driver before routing its Fanouts.
- Retain completed cells and routes between runs.
- Keep Net objects at stable addresses as new endpoints become eligible.

## Checks

- Require all eight runs to complete.
- Require 240 completed cells and exactly 239 route bindings.
- A wrong angle order can exhaust the stage on a reachable connection.

## History

2026-11-26 — encoded the mesh IDs so angle-guided routing sees each physical direction.
