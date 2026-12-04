# fanout_long_grounding

Preserve foreign transit when a captured long Grounding lies outside the GAP.

## Fixture

- Keep the requester fragments and the exact cut near its Takeoff.
- Another source owns the cut SRC through a completed Takeoff.
- The remote terminal approach uses a four-JOINT Grounding chain.
- The source restart behind that approach needs foreign transit.
- Keep the victim route and its own recorded GAPs in the fixture.

## Checks

- The independent reachability audit cannot use the foreign transit.
- A failed raw GAP attempt preserves the retained binding and leases.
- Run the production wrapper with endpoint preemption enabled.
- Fanouts preserves the connected source prefix and queues only the failed binding.
- The wrapper performs zero preemptions for the unavailable GAP.
- The protected Takeoff and foreign transit stay exactly as installed.

## Run

`ctest --test-dir build -R '^fpga.fanout_long_grounding$' --output-on-failure`

## History

Kept the captured terminal geometry while enforcing GAP-only Repair.

Connectivity and names are vendor-agnostic.
