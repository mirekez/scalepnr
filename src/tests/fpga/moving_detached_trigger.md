# moving_detached_trigger

Check that Destination Moving never borrows a disconnected private tail.
A different connection occupies the cut route's original hop.

## Fixture

Install a complete route from a stationary driver to a placed sink.
Cut the two CBs needed by the competing route.
Keep the earlier physical departure and the disconnected tail.
Register the competitor's Takeoff, DST and terminal LOCAL.
Provide a separate reachable departure in the positive control.
Give the detached tail an apparent Grounding at a packable position.

## Checks

Require success only when the connected bypass exists.
Require success to build a continuous route to the new location.
Avoid accepting a path containing the old GAP.
Release the detached island's private leases after successful relocation.
Preserve the existing partial route and placement on failure.
Keep the cut anchor CB unleased when it has no surviving live path.
Preserve the competing route and both of its needed CBs.
Audit every remaining lease against its registering owner.
Remove both connections and audit the fully cleared mesh.

## History

Model the competing hop as a cut of both occupied CBs.
The failed relocation preserves the detached tail for explicit wire repair.
