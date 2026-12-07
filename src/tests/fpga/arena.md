# arena

Exercise the routing scheduler and owner checks on a synthetic CB arena.
The fixture uses numeric LOCAL, SRC and DST roles and lane groups.

## Fixture

Install a protected output Takeoff and a decoy owner of the same SRC number.
Let a foreign transit occupy the requesting driver's exact SRC.
Give the requester a free exit from that landing to its own sink.
Add a bypass reachable exclusively from the victim's retained DST.
Keep a separate arena under a reproducible reference occupancy.
Use several source and fanout tasks to exercise normal route dispatch.
Include a task with downstream congestion beyond its last committed hop.

## Checks

Require the exact requested SRC to change ownership.
Keep the protected owner and the decoy's route intact.
Verify the victim's exact replacement JUMP with either route representation.
Keep the victim's Takeoff and Grounding endpoints unchanged.
Keep the cut binding out of deferred routing work.
Check failure coordinates report the downstream congestion.
Verify that later Fanouts reuse closer landings on completed sibling routes.
Check that the first exit to (3,4) fails Grounding before routing through (3,3).
Route reference-load tasks through the ordinary scheduler.

## History

Use blocking repair to check exact SRC preemption ownership.
Give the victim a short bypass that only it can reach.
Isolate the blocked endpoint and alternate corridor inside the original search allowance.
