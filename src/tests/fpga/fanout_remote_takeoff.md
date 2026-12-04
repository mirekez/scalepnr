# fanout_remote_takeoff

Keep a distant occupied Takeoff outside an exact GAP repair.

## Fixture

- A retained prefix no longer reaches its sink-side island.
- The independent source alternative starts at the old driver LOCAL.
- The alternative has a resolved six-hop path and an intermediate LOCAL.
- The first jump of that alternative already belongs to another driver.
- A separate fixed-trace fixture places its sink outside the Docking window.
- Its unrelated dead leaf is also outside the sink's window.

## Checks

- The fixed trace leaves the occupied first jump and its owner untouched.
- Its free control can reach the window after the fixture removes the owner.
- The captured raw GAP search leaves the retained route unchanged.
- Fanouts preserves the connected source prefix and queues only the failed binding.
- Neither the existing Takeoff nor the distant transit is cut by Repair.
- Validate the remaining physical routing and its owner registrations.

## Run

`ctest --test-dir build -R '^fpga.fanout_remote_takeoff$' --output-on-failure`

## History

Separated the fixed-trace control from the retained GAP policy check.

Connectivity and names are vendor-agnostic.
