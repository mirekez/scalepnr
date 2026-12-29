# fpga.backward_active_route_overlap

Move a register whose Q output has only one path to its input load.
The register must move to (1,0) and keep its control input routable.
The sink at (0,0) has only one available Landing.

## Retained path

The active binding owns the interior JUMP from (1,2) to (0,2).
It connects DST 3301 through SRC 3302 to DST 3303.
Backward search must retrace this JUMP to reach the only driver site.
Preemption is disabled. No alternative route can mask a failure.

## Checks

Use the same physical fabric for two encodings of the retained path.
The compact JUMP carries an explicit lease on its destination.
The typed variant starts with an edge that owns its input DST.
There is no previous JUMP to account for that input.
Check all three leases and audit congestion before Moving.
Require the driver to reach (1,0) and complete the original binding.
The completed route must contain the interior JUMP exactly once.
Recheck all three leases and audit ownership across the device.
Require zero successful preemptions in both cases.

## History

December 2026. The original regression covered the compact JUMP.
The typed variant stopped after four states until the temporary
Backward view included the first edge's exclusively owned input.
