# fanout_source_priority_control

Run the captured Fanout frontier with its larger state allowance.

## Fixture

Example 1 interrupted the route from `(136,96)/LOCAL150` to `(11,19)/LOCAL119`.
The GAP starts at `(57,35)/DST3810` and ends at `(49,30)/DST3539`.
The captured suffix contains eleven Tile hops.
The frontier file contains 62,258 distinct physical arcs.
Rows record source and target Tile coordinates, node kind, and node number.
The route file contains the 36-fragment interrupted binding.
The reduced replay keeps the bound route’s leases and omits unrelated owners.

## Checks

Audit the captured source-to-sink reachability.
Cancel exact GAP Repair and compare the retained binding byte for byte.
Reject the exact GAP while preserving its live endpoint fragments.
Release the captured binding before attempting ordinary source routing.
Complete the resulting vacant binding within 32,768 states.
Use the same geometry as the primary 16,384-state case.
Keep both fixed endpoints and the 200-hop ceiling.
Audit owned leases and registrations before and after teardown.

## History

Departure-based priority starved a free jump from `(136,84)/SRC3073`.
Its landing is ten Tiles closer, at `(126,84)/DST3078`.
The original replay exhausted 32,768 states without expanding the landing.
The replay now exercises that source frontier through ordinary routing.
