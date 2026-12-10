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
- Compare `src_by_dst` with every resolved forward JUMP before and after deferred Crossbar activation.
- Verify loaded inverse Crossbar masks, arrival directions, and reverse typed LOCAL links.
- Check that two SRCs with the same offset remain distinct in a reverse JUMP mask.
- Check that two Tiles with identical outgoing links can have different incoming links.
- Check that same-Tile continuity connects both roles of one physical wire.
- Confirm that both endpoints of a row-shifted jump encode both offset components.
- Confirm that the same alias still resolves to the intended DST.
- Check that structurally equal tables share storage where applicable.
- Bound the original subtype count and verify the total including incoming JUMP variants.

## Scope

The numeric ID stores the nominal offset used by angle-guided ordering.
The resolved landing records the actual displacement through the grid.

## History

Added row-shifted nominal-offset checks on November 26 and separate register Takeoff checks on November 28.
