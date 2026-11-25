# immediate_docking

Verify that Basic can complete a five-hop connection by immediate Grounding.
The source sits exactly on the Grounding window boundary.

## Fixture

Use a single eastward corridor through five consecutive CB jumps.
Connect the output LOCAL to the first SRC of that corridor.
Connect the final arrival DST to the mapped input LOCAL.
Use the same numeric index for a LOCAL and a separately occupied DST.
Start with the unrelated source-side DST lease already set.
Keep the number of alternatives within the Docking allowance.

## Checks

Dispatch the connection through the normal Generic task entry point.
Require one direction-driven root expansion.
Require zero direction-driven edge trials.
Check that bounded Docking completes the binding.
Verify the route reaches the mapped resource pin.
Verify Takeoff leases its actual SRC.
Verify the unrelated source-side DST lease remains intact.
Keep single and multiple occupied transit JOINTs intact.
Only a free bypass can complete the later Docking corridor.
Keep the radius boundary independent of incidental search budget use.

## History

Isolate the immediate Grounding case from the dense arena.
