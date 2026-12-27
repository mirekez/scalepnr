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

The request specifies which choices the caller needs. `LocalPinWalk`
offers each path to a callback and can backtrack over sibling input
assignments. `MappedPinSearch` visits endpoints in increasing depth.
`ForwardRelays` and `BackwardRelays` use the Crossbar masks for transit.
The forward engine supplies a selector for reachable SRCs. The backward
engine supplies a selected DST. Both retain the path during the callback.
`CompactPinSearch` checks a direct or short pin connection.
`LocalReachability` visits a component using the caller's termination rule.

### Dedicated LOCAL links

Each local engine stays in one Crossbar. It accepts no search radius or
device connectivity index. Its two node masks distinguish LOCAL and JOINT
numbers from SRC and DST numbers. Each bank has 256 or 1024 bits as
selected by the CBType.

`followDedicatedOutputs()` and `followDedicatedInputs()` call the corresponding
local engine once per Crossbar. After the local arcs fail, the callback
in `FastSearchDevice.cpp` checks dedicated links. Forward search looks up
the target of the current LOCAL. Backward search finds the source LOCALs
of links ending at the current node. Each link keeps the parent path,
remaining depth, state budget and timer while the next Crossbar is searched.
Returning to a Tile reuses its masks. A same-Tile link consumes no extra
Tile visit.

In regression 8.118 the path from (3,5)/LOCAL_74 to the input at (3,4)
starts with a dedicated link to (3,4)/LOCAL_74. The two LOCALs share a
number but belong to different Crossbars. Isolated local search stops
before the link. The forward trace records the link and both following
arcs. Backward search can reach (3,5)/DST_66 only when the incoming
link lies inside its radius and the relay has a source.

### Choosing a local search

Use a visitor when the caller may reject one path and try another.
Use a finder when the first eligible path is enough.

| Operation | Function |
|---|---|
| Visit only the immediate neighbors in one direction | `visitAdjacentLocalNodes()` |
| Walk a component with the full parent path available | `traverseLocalArcs()` |
| Walk a component with just the current node type and ID | `traverseLocalNodes()` |
| Try JOINT and LOCAL successors after direct SRCs fail | `visitForwardRelays()` |
| Visit indirect SRCs from a forward arrival | `localForwardSearch()` |
| Try the path from an SRC back to one angle-selected DST | `localBackwardSearch()` |
| Look backward from an SRC through at least one LOCAL | `localBackwardSearch()` |
| Try paths from a mapped pin to any SRC or DST | `searchMappedPin()` |
| Search for a specified endpoint using the supplied occupancy checks | `searchLocalEndpoint()` |
| Follow typed paths with live callbacks and sibling input assignments | `localForwardSearch()` and `localBackwardSearch()` |
| Follow dedicated links between Crossbars | `followDedicatedOutputs()` and `followDedicatedInputs()` |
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
