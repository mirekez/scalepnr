# moving_gap_source_aliases

Exercise exact GAP Repair on replicas of a physical source route.
Use both a live source alias and an independent driver's helper.
Check how each identity affects retained boundary ownership.

## Fixture

Build four Tiles with distinct Crossbar types and a linear connection.
Install one physical route with its own source and Grounding.
Add a second logical binding to the same sink and physical fragments.
Give the second binding the helper's output identity.
Connect the helper to the true source only in the alias control.
Cut the shared transit SRC in both replicas.
Keep the connected prefix and sink island installed.

## Checks

Call raw Repair on the existing GAP with the same allowance in both cases.
Require both same-source replicas to finish through the repaired bridge.
Require the foreign helper control to retain both cut paths.
Normalize only the requesting binding and check the exact leases of both drivers.
Audit the intentional foreign conflict separately from orphaned resources.
Unroute the fixture and verify that every private lease is released.
Run the same two identity controls from the aggregate Moving test.

## History

Added for helper identities left by source legalization.
Updated to focus on boundaries of an existing GAP.
