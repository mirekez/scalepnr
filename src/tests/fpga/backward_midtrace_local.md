# backward_midtrace_local

Check the difference between a backward fast hop and fixed-driver Docking.
The sink is seven Tiles from the driver.
The first reverse hop reaches a DST two Tiles from the driver.
Connecting that DST to the driver requires a two-LOCAL relay.

## Fast trace

Run the backward trace without a fixed-driver output mapping.
The free sink ingress starts the trace.
The middle SRC has no direct arc from a predecessor DST.
Neither relay LOCAL alone connects the SRC to the predecessor DST.
The trace stops after its second Tile expansion with an empty route.

## Fixed driver

Supply the driver's mapped output LOCAL and rerun the same fixture.
A separate call targeting the sink Tile directly must use zero expansions.
One occupied relay LOCAL must block Docking and retain its lease.
With both LOCALs free, Docking reaches the exact DST already in the suffix.
The backward trace still expands only two Tiles.
The shared allowance records the Docking expansions as well.
The joined path starts at the driver and ends at the sink's input pin.
Search preserves every live lease before route commit.
Commit leases the shared boundary and the sink pin in one complete path.

## History

The two-LOCAL chain first exercised the fast-transit limit.
The fixed-driver control now checks the bounded forward Takeoff path.
