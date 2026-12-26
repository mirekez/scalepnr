## 3.12. Crossbar search

Local search follows directed arcs inside a Crossbar. Forward transit
starts at a DST or output LOCAL and looks for a SRC. Reverse transit starts
at a SRC or input LOCAL and looks for a DST. LOCAL and JOINT traversal
uses connectivity and live leases. The fast search supplies the angle
order of the exits and the remaining STEP depth.

A path callback runs before the search leaves the current Crossbar.
The callback may immediately enter a neighboring Tile. A rejection
returns control to the same local search. The engine consumes each
offered transit exit before calling the continuation. A nested search
has its own masks and cannot consume the parent's remaining choices.

Compact Landing uses the same convention. For each selected DST,
`visitCompactLandingEntries()` tries the direct path and then the available JOINT paths
to the pin. The caller checks each path against current leases. Acceptance
ends both searches and cancellation prevents further callbacks.

### Choosing a local search

Use a visitor when the caller may reject one path and try another.
Use a finder when the first eligible path is enough.

| Operation | Function |
|---|---|
| Visit only the immediate neighbors in one direction | `visitAdjacentLocalNodes()` |
| Walk a component with the full parent path available | `traverseLocalArcs()` |
| Walk a component with just the current node type and ID | `traverseLocalNodes()` |
| Try JOINT and LOCAL successors after direct SRCs fail | `visitForwardRelays()` |
| Visit indirect SRCs from a forward arrival | `visitBridgedSources()` |
| Try the path from an SRC back to one angle-selected DST | `visitBridgedDestination()` |
| Look backward from an SRC through at least one LOCAL | `visitTakeoffPathsViaLocal()` |
| Try paths from a mapped pin to any SRC or DST | `searchMappedPin()` |
| Search for a specified endpoint using the supplied occupancy checks | `searchLocalEndpoint()` |
| Follow typed paths with live callbacks and sibling input assignments | `searchLocalPaths()` |
| Find a local extension from a retained branch to an input | `findLocalInputPath()` |
| Find a constant input path without JUMPs | `findConstantInputPath()` |
| Check whether a LOCAL has a free resolved Takeoff | `hasFreeTakeoff()` |

### Compact paths

| Operation | Function |
|---|---|
| Visit alternatives between a pin and one JUMP node | `visitLocalPinPaths()` |
| Return the first eligible pin path | `findLocalPinPath()` |
| Offer each Landing entry for one DST to the upstream search | `visitCompactLandingEntries()` |
| Find a DST-to-SRC path around blocked JOINTs | `findCompactTransitPath()` |
| Find a path from a specified start node to an SRC | `findCompactPathToSrc()` |
| Prefer a free Takeoff path before considering preemption | `selectTakeoffPath()` |

### Regression coverage

`fpga.angle_priority` checks nested headings, order and cancellation.
`3.2_landing_via_local_relay` checks live mask changes and backtracking.
