# source_boundary_growing_input

Verify blocking repair during Source Moving with a growing control frontier.
The data route must finish at the CE-compatible source location.

## Fixture

Install independently owned transit paths across the reverse boundary.
Give each transit a bypass into its original sink DST.
Connect the valid source position to one occupied boundary landing.
Let each boundary contribute an additional CE predecessor.
Keep the competing CE component disconnected from the control driver.
Use numeric CB nodes and ordinary resource pin mappings.

## Checks

Run the production Source Moving task.
Verify the register moves to the CE-compatible bank.
Complete its data path and its control connection.
Require a real preemption instead of inferring one from placement.
Find repaired victims by their distinct bypass SRCs.
Check that every victim route is complete when the task returns.
Verify the released transit SRC is free and the retained Takeoff still owned.
Audit the moved route against its physical source and sink.
Audit all remaining lease and binding registrations.

## History

Check completed bypasses once repair became blocking.
