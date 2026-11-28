# mesh

Run a 240-cell register chain through incremental placement and routing.
Run with `ctest -R '^pnr\.mesh$'`.
The test uses a synthetic 20 by 20 Tile grid with one register per Tile.
Each Crossbar exposes eight parallel one-Tile routes in each cardinal direction.
The SRC and DST indices encode the physical direction and lane used by the angle order.

## Runs

- Admit 30 cells per run and freeze completed placements and routes.
- Preserve Net storage addresses across all eight runs.
- Route every admitted connection whose endpoints are present.
- Preserve earlier bindings while adding connections in later runs.

## Routing coverage

- Use the same direction encoding as the production Crossbar.
- Encode all four directions so the forward trace aims at the sink.
- Finish the admitted connections before allowing the next run.
- Retain the leases and storage of earlier runs.

## Checks

- Require a successful return from the complete PnR flow.
- Check that all 240 cells finish in eight runs.
- Check that the chain retains all 239 route bindings.

## History

2026-11-26 — covered the false failure after Moving completed its last trunks.
Encoded the mesh jump indices for the current angle-guided search.
