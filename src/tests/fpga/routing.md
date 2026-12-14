# routing

Purpose: Numeric routing and physical lease admission.
Run: ctest --test-dir build -R "^fpga.routing$" --output-on-failure.

Fixture:
The fork oracle independently checks node validity and occupancy.
The tests use abstract numeric routing-node identities.

Focused checks:
SRC and DST deadends must not change the physical leasing result.
Physical occupancy remains independent of persistent search deadends.
A failed attempt must release only its own newly acquired leases.
Unrelated occupied resources must remain unchanged.
Repeated attempts must not inherit a rejected placement decision.
An unrouted Tile releases all of its CB leases for the affected route.
A preceding Tile retains its SRC and describes the now-unleased landing.

Directional contract:
Forward routing reads SRC deadends.
Reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.
A jump may finish at its eligible endpoint without another outgoing jump.
Completed-path ownership checks do not recheck search deadends.

Failure evidence:
Lost valid completion indicates a wrong direction or endpoint filter.
Changed unrelated masks indicate an incorrect lease restoration.

History: updated for symmetric persistent SRC and DST deadends.
History: full Docking remains a reader of both directional masks.
History: aligned backstep and cut checks with whole-Tile unrouting.
Packing diagnostics retain candidate decisions after the automatic 1 MiB detail limit.
Explicit detail mode still records slot checks and Crossbar masks beyond that limit.
