# basic_detour_failure_capture

Capture diagnostic evidence for the actual failed Basic routing task.
Use the numeric free-fabric snapshot from the Basic detour fixture.
The fixed endpoints are (66,21)/LOCAL142 and (15,12)/LOCAL106.
Real registered routes supply the fixture's occupied resources.

## Required checks

Clear the name filter so the failed task supplies both endpoints.
Trigger a deliberate routing failure with the original endpoints.
Keep the original failure reason and both fixed placements.
Keep binding and route storage empty throughout the diagnostic.
The failure report names the exact endpoint pair and its ownership.
The bounded angle trace logs visited nodes and the edges it inspected.
Independently confirm reachability using the same physical endpoints.
The witness starts at the source LOCAL and reaches the requested sink LOCAL.

## Scope

The angle replay and the reachability audit answer different questions.
The replay shows the choices available in the search's label budget.
The reachability witness shows a free physical route through the fixture.
Successful reachability must never install a route or apply a cut.
Use the separate Basic detour cases to check routing success within a budget.

## History

The capture case originally asserted completion by the bounded replay.
It now verifies the diagnostic frontier and the independent route witness.
