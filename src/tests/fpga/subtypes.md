# subtypes

Verify physical Crossbar subtype connectivity against the device database.
Run with `ctest -R '^fpga.subtypes$'`.
Use the configured routing Tile grid and fixed wire connections.

## Fixture

- Load base Crossbar types, placement Tile types and the device grid.
- Resolve cross-Tile jumps using the physical wire graph.
- Keep local relays, ordinary jumps and programmable breaks distinct.
- Build the backward incoming index for representative targets.
- Load deferred Crossbar types and check the affected paths again.

## Checks

- Confirm that the primary and secondary register Takeoffs use distinct DQ and DMUX pins.
- Confirm that every generated subtype has a physical Tile.
- Check each resolved jump against its original fixed wire connections.
- Check that same-Tile continuity connects both roles of one physical wire.
- Confirm that both endpoints of a row-shifted jump encode both offset components.
- Confirm that the same alias still resolves to the intended DST.
- Check that structurally equal tables share storage where applicable.
- Bound the subtype count and verify the loader's reported counts.

## Scope

The numeric ID stores the nominal offset used by angle-guided ordering.
The resolved landing records the actual displacement through the grid.

## History

Added row-shifted nominal-offset checks on November 26 and separate register Takeoff checks on November 28.
