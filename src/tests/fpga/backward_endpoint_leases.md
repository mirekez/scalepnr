# Backward endpoint leases

Check the Crossbar occupancy seen by a recursive backward search.
Run with `ctest -R '^fpga.backward_endpoint_leases$'`.

## Compact path

Use a driver, a transit Tile and a sink.
The sink path uses a DST, a JOINT and the input LOCAL.
The transit path uses a DST, two JOINTs and a SRC.
The driver probe must see every resource as busy.
An unrelated JOINT and the retained driver DST start busy.

## Backtracking

Accept, reject and cancel the probe in separate searches.
After each return, compare the four busy masks with their starting values.
Repeat with a caller-supplied transit Crossbar state.
Only the supplied state should change while that branch is active.

## Tile revisits

Route out of a Tile and return to a different node in the same Tile.
The Takeoff and Landing cannot both use the same JOINT.
Preemption cannot take that JOINT from the branch being built.
Adding another JOINT makes the route possible.
A separate cycle uses a LOCAL and a JOINT with the same numeric ID.
Check that both leases coexist for compact and wide Crossbars.

## History

Added when reverse endpoint routing started using Crossbar leases directly.
