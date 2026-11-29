# gap_source_completion_policy

Repair can bridge the recorded GAP in a retained route.
The fixture uses numeric Crossbar corridors 72 and 96 Tiles long.
Each route has a leased Takeoff and a source-connected starting DST.
The missing continuation ends at the mapped sink LOCAL.

The open cases leave the source-reachable Grounding entry free.
The closed cases put a separate completed route on that entry.
A free terminal entry on an isolated Tile cannot reach the prefix.

An immediately cancelled call must preserve all routes and leases.
Its stateful cancellation callback must be polled exactly once.
The open cases must connect the complete physical corridor.
The first hop and selected Grounding must form one continuous route.
The closed cases must preserve the conflicting transit owner's route.
Even a preview of a foreign cut would violate the GAP policy.

The profiling check expects zero source searches in all four cases.
This detects a second trace starting at the driver's output.
Every occupied routing resource must still have a registered owner.
The fixture audits leases after the committed and refused attempts.

The profiling regression reuses both lengths and both lease states.
Profiling must agree with the two open and two blocked routes.

## History

The earlier test covered a source restart after a blocked GAP.
The retained-GAP policy keeps the prefix and tests its own continuation.
