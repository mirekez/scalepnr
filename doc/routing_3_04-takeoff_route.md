## 3.4. Takeoff route (test family 4)

Takeoff connects a physical driver output to the routing network. It starts
at an output LOCAL of the mapped routing Crossbar, reaches an outgoing SRC
and follows a physical JUMP to its arrival DST.

The router can select the departure from the driver or resolve it from an
SRC reached by Backward tracing. For a fixed driver, it can also search
Forward from the mapped outputs to an exact DST on the backward route.

These operations answer different questions. An available output does not
identify a physical JUMP. A usable JUMP does not establish that the route
can reach the required destination.

### 3.4.1. Selecting the driver output

**Problem.** The logical driver port does not by itself identify the
routing Tile and output LOCAL from which the connection can start.

**Solution.** Resolve the physical output for the driver's placement and
port. Use its mapping to obtain the routing Tile and candidate output LOCAL
nodes. When the mapping exposes outputs on several Tiles, keep the LOCAL
nodes associated with their respective Crossbars.

For each routing Tile, combine its mapped output nodes with the placement
output candidates according to the Tile coordinates and supported LOCAL
nodes. Test ownership on that Tile. A LOCAL owned by a different endpoint
cannot serve as the driver's output.

When testing several outputs of a proposed placement, also exclude LOCAL
nodes already reserved by an earlier output of that placement.

The router distinguishes two checks:

- A routable output has a directed connection to an SRC with a physical
  destination. If the compact output lookup does not establish this,
  the router can traverse the typed local connections.
- The free Takeoff check examines direct exits and exits through available
  JOINTs. It excludes busy and deadend SRCs and requires a nonempty
  destination list for the selected SRC.

The free check stops when it finds a suitable exit or exhausts its search
allowance. It does not reserve that exit, select an arrival Tile or check
whether the route can continue from the arrival DST.

**Locations.** `RouteDesign.cpp`: `RouteDesign::routePlacedConnection()`,
`anyFreeRoutableOutputCandidate()` and
`sourceLocalOwnedByDifferentEndpoint()`.
`RouteMoving.cpp`: `routeOutTry()`.
`LocalSearch.cpp`: `isRoutableOutputLocal()` and `hasFreeTakeoff()`.

### 3.4.2. Compact Takeoff paths

**Problem.** Several local connections can lead from the same output
LOCAL to the requested SRC. The shortest connection may use a JOINT
which is busy or reserved.

**Solution.** Find a path to the particular SRC, rather than selecting
a JOINT independently of the exit. The compact representation supports
three forms:

- `LOCAL → SRC`
- `LOCAL → JOINT → SRC`
- `LOCAL → JOINT → JOINT → SRC`

The selected path records the intermediate nodes in `joint` and `joint2`.
An unused position is `-1`. A direct connection needs neither JOINT.

The compact search prefers shorter paths under the supplied exclusions.
It first excludes both busy and explicitly rejected JOINTs. If the
preferred connection is unavailable, another eligible connection to the
same SRC can still be used.

A caller checking a possible replacement can permit occupied JOINTs.
Only when the free search fails does the selector repeat the lookup
without excluding all busy JOINTs. Explicit exclusions remain in force.

The Takeoff source visitor initializes those exclusions with the reserved
JOINTs. If the caller rejects an occupied path, the visitor adds its busy
JOINTs to the exclusions for the remaining source scan. It does not reject
a free JOINT merely because the route beyond the departure failed.

**Locations.** `LocalSearch.cpp`: `findCompactPathToSrc()`,
`selectTakeoffPath()` and `selectJointToSrc()`.
`FastForwardSearch.cpp`: `visitTakeoffSources()`.

### 3.4.3. Typed Takeoff paths

**Problem.** An output can reach an SRC through another LOCAL or through
a chain which cannot be described by two JOINT numbers. Discarding the
intermediate nodes would lose both the physical connections and their
resource requirements.

**Solution.** Follow the directed local connections with their node types.
For example, the path

`LOCAL → LOCAL → JOINT → SRC`

contains an intermediate LOCAL as well as a JOINT. The two nodes require
separate occupancy checks even when their numeric identifiers coincide.

During blocking local search the visitor examines the candidate while
the path is still active. If the visitor does not accept it, the traversal
can return to an earlier node and try another eligible connection.

For a proposed driver placement, the mapped pin search checks intermediate
LOCAL nodes against occupancy, pin leases and input and output reservations.
It checks JOINTs against occupancy and packed input reservations. The SRC
must be available and have a physical destination. For the required output
it must also be the exact SRC requested by Backward tracing.

After selecting the path, the placement probe marks its nodes in the
candidate Crossbar state. Subsequent outputs of the same placement cannot
reuse those resources.

A backward driver choice can carry the individual local connections in
`local_edges`. When this list is nonempty, the router preserves the edges
in departure order and represents the following physical JUMP as a
separate `SRC → DST` route edge. The first local edge identifies the
driver output.

The depth check reserves one step for the physical JUMP. For a compact
path it also counts each selected JOINT. For a typed path containing
`n` local edges it counts `n - 1` intermediate nodes. The example above
therefore needs two intermediate steps in addition to the JUMP.

**Locations.** `LocalSearch.cpp`: `localForwardSearch()` and
`localBackwardSearch()`.
`RouteMoving.cpp`: `routeOutTry()`.
`RouteEndpoints.h`: `BackwardTakeoffChoice`.
`FastBackwardSearch.cpp`: `takeoffFits()`.
`TraceRouteBackward.cpp`: `TraceRouteBackward::prependTakeoff()`.

### 3.4.4. Selecting the first physical JUMP

**Problem.** An SRC identifies an exit from a Crossbar, but it can have
several physical destinations. One destination can be unusable while
another provides a valid continuation.

**Solution.** Obtain the SRCs connected to the selected departure node.
For a required SRC, check that it belongs to the connectivity list and
has not been excluded. Otherwise visit the eligible SRCs in angle order
toward the requested destination.

For each SRC, select its local path and resolve the physical JUMPs of
that SRC. Ignore targets without a usable Tile, Crossbar or DST. Apply
the requested overshoot bounds. A departure from a retained DST must not
jump directly back to the same DST on the same Tile.

Construct the candidate with the departure and arrival coordinates, the
output LOCAL, the selected JOINTs, the SRC, the physical JUMP identifier
and the arrival DST. Preserve the corresponding wire names when available.

The visitor checks the candidate under the caller's occupancy, reservation
and deadend rules. The source and target scans distinguish three
decisions:

- `skip` continues with another physical target of the SRC.
- `reject` ends the target scan for this SRC and records any rejected
  occupied JOINTs before considering another SRC.
- `accept` ends the Takeoff search successfully.

Reaching the first DST only supplies the starting point for the remaining
route unless that DST is itself the requested anchor.

**Locations.** `FastForwardSearch.cpp`: `visitTakeoffSources()`,
`tryTakeoff()` and `TraceRouteForward::fastForwardSearch()`.
`LocalSearch.cpp`: `selectTakeoffPath()`.

### 3.4.5. Leasing the active Takeoff path

**Problem.** A nested routing or placement callback can examine the same
Crossbar while the router is testing a departure. It must not use the
temporary path as free routing space or mistake it for a committed route.

**Solution.** Hold the resources of the active path for the duration of
the search which depends on them. For a compact occupied departure the
first-hop leases cover the output LOCAL, the SRC and the selected JOINTs.
The Forward continuation starts at the physical arrival DST.

Each lease preserves the previous occupancy of its node. Releasing a
temporary lease must not clear a busy bit belonging to an incumbent route.

A driver placement probe can supply a saved Crossbar state for a Tile.
Endpoint checks using the driver state read this projected state when it
exists and otherwise use the live Tile state. This permits a proposed
placement to be checked without installing it as the current placement.

When the caller must attempt route acceptance against live occupancy,
the router suspends the temporary path leases. If the caller refuses the
route, the search can resume only after recovering the leases. For the
occupied first hop, every leased bit must still have its expected prior
occupancy before any of the bits are restored.

If a callback changed the underlying route and the leases cannot be
recovered, the router stops using that path. It must not continue the
search with the old assumptions about resource availability.

**Locations.** `RouteEndpoints.cpp`: `RouteEndpoints::driverState()`
and `RouteEndpoints::driverStateOverride()`.
`RouteAnchorJoins.cpp`: `fastSearchToTakeoffAnchor()`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::acceptReachedDriver()`.

### 3.4.6. Resolving a driver during Backward tracing

**Problem.** Backward tracing has identified a physical SRC which can
reach the current arrival DST. It has not yet established that the driver
can use that SRC or that the caller will accept the resulting placement.

**Solution.** Check whether the source Tile is eligible for the driver
probe. A fixed retrace with known output Tiles restricts the probe to
those Tiles. A placement search can also impose bounds on the candidate.

The driver probe receives the source Tile and SRC. It selects the output
LOCAL and returns a `BackwardTakeoffChoice` containing the compact JOINTs
or the exact typed local edges. A probe which found no physical placement
candidate can indicate that it should not consume the expensive-probe
allowance.

Check that the selected departure and physical JUMP fit the remaining
depth. Construct the suffix from the already traced edges, then prepend
the Takeoff so that the fragments run from the driver toward the sink.

The resulting route is offered to two distinct checks when supplied:

1. `accept_route` examines the proposed route fragments.
2. `try_reached_driver` examines the reached driver and the complete
   route with the temporary trace leases suspended.

A successful local probe is not a substitute for either check. If a
rejected placement attempt could have moved the driver, the router drops
the previous fixed-driver information unless this is a fixed retrace.

**Locations.** `RouteEndpoints.cpp`: `RouteEndpoints::tryDriver()`.
`RouteEndpoints.h`: `BackwardTakeoffChoice` and `BackwardTakeoffRoute`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::fastBackwardSearch()`,
`mayProbeDriverTile()` and `TraceRouteBackward::acceptReachedDriver()`.
`TraceRouteBackward.cpp`: `TraceRouteBackward::prependTakeoff()`.

### 3.4.7. Forward search to a Takeoff anchor

**Problem.** A fixed driver may be able to reach a DST already reached
by Backward tracing without following the next proposed backward JUMP.
The prefix must end at that exact Tile and DST, not merely near the
backward route.

**Solution.** Use the reached Tile and numeric DST as the Takeoff anchor.
Keep the backward suffix while searching Forward from the mapped driver
outputs.

Before starting a nearby join, check whether the anchor has a possible
physical ingress. A dedicated local ingress can satisfy this check.
Otherwise inspect the incoming JUMPs and their source Tiles. A source
outside the driver Tile must itself have a possible ingress.

The check accounts for the current leases. A free approach cannot use
an occupied SRC. An approach authorized to consider occupied Takeoff
resources can consider such an SRC on the driver Tile, but not on an
arbitrary intermediate Tile.

An incomplete topology index does not prove disconnection. Neither does
an interrupted predecessor traversal. The router keeps an inconclusive
candidate eligible for the actual search.

For a nearby driver, try the unleased mapped output LOCAL nodes with the
exact Tile and DST as the Forward target. A prefix may consist of one
JUMP or several JUMPs within the remaining depth and work allowances.
A driver outside the direction-switch window can still join through a
direct physical JUMP when it appears among the anchor's incoming sources.

The Forward search spends work from the backward attempt. It cannot
start a new unrestricted route for every anchor. When a prefix reaches
the required DST, append the backward edges in routing order and then
the terminal suffix. The caller checks this complete candidate.

**Locations.** `FastBackwardSearch.cpp`: `mayFeedTakeoffSource()`,
`mayFeedTakeoffAnchor()` and `TraceRouteBackward::tryForwardJoin()`.
`RouteAnchorJoins.cpp`: `searchFreeTakeoffAnchor()`,
`fastSearchToDirectTakeoffAnchor()` and `fastSearchToTakeoffAnchor()`.

### 3.4.8. Takeoff from retained branches

**Problem.** An existing routing tree can already carry the driver's
signal to a useful DST. Starting again at the physical driver would
duplicate the retained path and could claim resources already owned by
the same tree.

**Solution.** Use the retained Tile and DST as the departure point for
the new branch. The original Takeoff remains part of the existing route.
The new departure connects the retained DST to an outgoing SRC and
follows a physical JUMP from there.

The compact departure distinguishes the two origins explicitly:

- A driver LOCAL produces a source departure.
- A retained DST produces a fork departure with `owns_dst` cleared.
  The existing tree continues to own the branch point.

A backward search can identify a retained anchor by its Tile and numeric
DST. The associated route offset identifies where the new suffix joins
the retained route. There is no need to resolve another driver output
when the suffix already reaches the retained anchor.

When trimming a compact route to its Takeoff, the router finds the first
Crossbar fragment which contains a JUMP to a different Tile and retains
the route through that fragment. When extending a partial route, it
recovers the open endpoint from the retained tail. A fork fragment must
identify a DST to serve as that endpoint.

When Backward tracing reaches a retained anchor within the permitted
bounds, it constructs the suffix without adding a new driver departure.
For a compact first fragment it sets the fork position and clears
`owns_dst`. For a typed first edge it clears `owns_from` instead.

The router marks the graph arrivals and checks the suffix before offering
the retained route offset and fragments to the caller. The extension owns
its new resources without claiming the retained branch point a second
time.

**Locations.** `FastForwardSearch.cpp`: `tryTakeoff()`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::fastBackwardSearch()`.
`RouteEndpoints.h`: `RouteAnchorOffsets`.
`RouteHelpers.cpp`: `firstTakeoffEnd()` and `partialRouteEndpoint()`.
`RoutePreemption.cpp`: `trimNetRouteToTakeoff()`.

### 3.4.9. Takeoff through occupied resources

**Problem.** A fixed driver may have no free departure even though a
complete route would be possible after releasing an occupied SRC, JOINT
or first-arrival DST. A busy bit alone does not authorize replacement.

**Solution.** Try the free connection first. When the caller permits an
occupied Takeoff, examine the exact first JUMP and its local path. Skip
leased output pins and exclude JOINTs reserved for packed inputs.

Distinguish the two possible first arrivals:

- An intermediate DST can be occupied by another route. Its owner must
  be considered when checking the proposed departure.
- The exact traced anchor already has a lease from the backward suffix.
  That lease is not evidence of a victim requiring preemption.

For an intermediate arrival, exclude a marked deadend SRC and check
whether the arrival can still reach the required anchor. A completed
reverse reachability check can rule out a disconnected arrival. An
incomplete check cannot. The measurement records an occupied first DST
without traversing through its owner.

Offer the exact departure and the traced-anchor indication to the
preemption probe. If the probe authorizes the departure, hold its
temporary leases, subtract the first JUMP and intermediate JOINTs from
the remaining depth and continue ordinary Forward search from the DST.
The authorization does not permit arbitrary occupied transit farther
along the route.

Backward tracing can also offer a blocked physical JUMP to a driver
probe. The returned route records the selected Takeoff and sets
`takeoff_needs_preemption`. A rejected candidate does not retain this
flag or its proposed fragments.

Before authorizing replacement, the preemption code verifies that the
departure belongs to the requesting driver or to its retained tree and
that the proposed local arcs exist. It collects the occupied SRC, JOINTs
and applicable arrival DST. A busy node without an identifiable route
owner is not sufficient grounds for replacement.

Takeoff search establishes the proposed connection. Identifying and
replacing incumbent routes remains the responsibility of preemption.

**Locations.** `RouteAnchorJoins.cpp`: `fastSearchToTakeoffAnchor()`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::tryBlockedTakeoff()`
and `TraceRouteBackward::tryForwardJoin()`.
`RoutePreemption.cpp`: `RouteDesign::preemptTakeoff()`.

### 3.4.10. Takeoff completion and failure

**Problem.** A selected output, an available departure and a complete
accepted route represent different stages of Takeoff. A failed attempt
must not leave a partial candidate installed as a successful connection.

**Solution.** Construct the fragments in physical routing order. A
compact Takeoff carries the output LOCAL, optional JOINTs and physical
JUMP in its first Crossbar fragment. A typed Takeoff places its local
edges before the separate `SRC → DST` edge.

For a backward route, append the traced suffix after the departure. For
a Forward join, retain the complete prefix through the exact anchor and
append the backward continuation. Mark the graph arrivals after assembling
the route.

A saved blocked bridge can be materialized only if it joins the two
search frontiers and has a backward suffix. Check the first fragment
of that suffix against the saved departure Tile, starting node, SRC,
JOINTs and exact arrival. If a Forward prefix exists, its last arrival
must match the start of the bridge. Reject the assembled route if its
Tile visits are invalid.

Respect the ownership of retained nodes and submit the route to the
caller's acceptance checks. On refusal, discard the candidate and try
another eligible alternative while the active search can still continue.

Interpret the result according to what the search established:

- **Accepted.** The requested connection has passed the applicable
  checks. A route requiring preemption still identifies that requirement.
- **Blocked.** A particular departure needs resources which are not
  available or whose replacement was not authorized.
- **Exhausted.** The search has tried the eligible alternatives under
  the current placement, occupancy and search bounds.
- **Interrupted.** A cutoff, cancellation, expired allowance or changed
  lease state prevented the search from completing its examination.

Diagnostic fragments can describe an attempted path even when no route
was accepted. They do not constitute a successful Takeoff. An interrupted
search does not establish that the driver is physically disconnected.

**Locations.** `TraceRouteBackward.cpp`:
`TraceRouteBackward::prependTakeoff()`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::acceptReachedDriver()`
and `TraceRouteBackward::tryForwardJoin()`.
`RouteHelpers.cpp`: `materializeBlockedTakeoff()`.
`RouteEndpoints.h`: `BackwardTakeoffRoute`.
