# fanout_source_priority_blocked

Reject the captured Fanout route after removing its terminal connection.

## Fixture

Example 1 interrupted the route from `(136,96)/LOCAL150` to `(11,19)/LOCAL119`.
The GAP starts at `(57,35)/DST3810` and ends at `(49,30)/DST3539`.
The captured suffix contains eleven Tile hops.
The frontier file contains 62,258 distinct physical arcs.
Rows record source and target Tile coordinates, node kind, and node number.
The route file contains the 36-fragment interrupted binding.
Remove the terminal arc from JOINT5 to the input LOCAL.

## Checks

Require the physical reachability audit to reject the disconnected terminal.
Cancel exact GAP Repair and compare the retained binding byte for byte.
Reject the exact GAP while preserving its live endpoint fragments.
Preserve the bound fragments after the exhausted GAP attempt.
Compare the saved binding before and after the search.
Keep the search within the standard 16,384-state allowance.
Keep both fixed endpoints and the 200-hop ceiling.
Audit owned leases and registrations before and after the negative check.

## History

Departure-based priority starved a free jump from `(136,84)/SRC3073`.
Its landing is ten Tiles closer, at `(126,84)/DST3078`.
The original replay exhausted 32,768 states without expanding the landing.
The blocked control preserves the captured fragments for its history check.
