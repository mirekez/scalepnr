# route_region_replay

Check that bounded repair leaves a captured region unchanged when its
recorded replacement crosses a foreign transit hop.

## Fixture

- Load the abstract region with 4,020 CBs and 8,959 route bindings.
- Keep the recorded endpoints, occupancies, and physical connectivity.
- Verify every physical arc of the captured replacement.
- The path crosses an occupied SRC at (37,12) and DST at (37,14).
- The receiving cell is at (38,14), so those nodes are ordinary transit.
- Find the actual binding that owns both transit nodes.

## Checks

- Audit live leases against the registered routes before attempting repair.
- An expired stage must leave the gap with zero search expansion.
- Retry with the original allowance of 131,072 search states.
- Preserve the requesting gap and every existing binding.
- Keep both cells in place and leave the pending queue empty.
- Require zero cuts and verify the search respects its budget.
- Audit the entire region after the attempt.

The retained sink LOCAL is the third busy node along the recorded path.

## History

The captured path formerly depended on cutting a mid-route jump.
It now checks that an occupied transit leaves route ownership intact.
