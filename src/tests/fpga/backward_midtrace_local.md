# backward_midtrace_local

Check two-LOCAL transit in backward FastSearch and fixed-driver Takeoff.
The sink is seven Tiles from the driver.
The first reverse hop reaches a DST two Tiles from the driver.
Connecting that DST to the driver requires a two-LOCAL relay.

## Fast trace

Run the backward trace without a fixed-driver output mapping.
The free sink ingress starts the trace.
The middle SRC connects to its predecessor DST through two relay LOCALs.
The bridged phase reaches the driver on the third Tile expansion.
Verify that the emitted route includes the typed arc between the LOCALs.

## Fixed driver

Supply the driver's mapped output LOCAL and rerun the same fixture.
A direct forward Takeoff can reach the sink DST seven Tiles away.
One occupied relay LOCAL must block the join and retain its lease.
With both LOCALs free, Takeoff reaches the exact DST already in the suffix.
The backward trace still expands only two Tiles.
The connection records the separate forward Takeoff expansions as well.
The joined path starts at the driver and ends at the sink's input pin.
Search preserves every live lease before route commit.
Commit leases the shared boundary and the sink pin in one complete path.

## History

Updated the original fast-transit limit check for recursive typed bridges.
The five-Tile distance now triggers the direction change.
A fixed Takeoff can reach more distant DSTs within the normal overshoot limit.
