# routing_gap_failure_boundaries

Exercise the production failure reporter on an unresolved routing GAP.
The arena uses numbered Crossbar nodes in a 24 × 10 Tile grid.

## Fixture

The retained route reaches the driver-side DST at (4,4).
The GAP ends at a DST on (18,4), away from the recorded failure location.
Three cases make the sink-side DST foreign-owned, same-source, or free.
Each case runs failure reporting against the actual route and live leases.

## Checks

- Report each GAP boundary and the owner of its DST.
- Keep the recorded failure location at (4,4).
- Center the main PNG on the GAP midpoint at (11,4).
- Draw 100 Tiles and write a readable 5120 × 5120 PNG.
- Preserve the affected route, all leases, and the Tile route indexes.
- Run the congestion audit after the failure report.

## Run

`ctest --test-dir build -R '^fpga.routing_gap_failure_boundaries$' --output-on-failure`

## History

The ownership fixture originally checked a boundary beyond the failure Tile.
Example 1 exposed a GAP whose two sides needed a wider, centered picture.
