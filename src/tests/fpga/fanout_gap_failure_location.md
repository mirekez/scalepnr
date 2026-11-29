# fanout_gap_failure_location

Report the starting DST of a GAP when the Fanouts stage deadline has expired.

## Fixture

- Start from the retained route in the GAP budget fixture.
- The recorded cut begins at (16,8)/DST19.
- An independent Takeoff owns the cut SRC and original landing.
- Keep the original suffix and mapped sink LOCAL in the input route.
- Set the Fanouts deadline before invoking managed Repair.

## Checks

- The managed attempt reports an expired stage and returns failure.
- The failure location names the starting DST of the unresolved GAP.
- Preserve the live GAP and affected route for terminal stage diagnostics.
- The stopped stage receives no new ordinary routing tasks.
- The foreign Takeoff retains its route and occupied nodes.
- Audit the remaining leases and registrations.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_failure_location$' --output-on-failure`

## History

Documented the deadline control and its preserved GAP for diagnostics.

Connectivity and names are vendor-agnostic.
