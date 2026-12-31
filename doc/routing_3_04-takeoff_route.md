## 3.4. Takeoff route (test family 4)

Takeoff supplies the missing departure from the driver. For a new route
it connects a mapped output LOCAL to an outgoing SRC and follows a
physical JUMP to its arrival DST. When the signal already reaches a
retained branch point, the new departure starts at that DST instead.

The caller specifies what is already known and what is still missing:

- Given a mapped output, find a usable local path to an SRC or examine
  the physical arrivals available from that output.
- Given an SRC reached by Backward tracing, find a driver placement and
  an output path that can feed that particular SRC.
- Given a fixed driver and a traced suffix, supply the entire missing
  prefix up to the exact Tile and DST where that suffix starts.

These are requests to the same Takeoff operation, not successive stages
which every route must pass through. A local path does not prove that a
JUMP can reach the required anchor. A prefix reaching the anchor does
not prove that the caller can accept the complete route.

The caller keeps its existing route, resource reservations and search
limits while Takeoff examines alternatives. It decides whether a proposed
departure is sufficient, whether a complete candidate is acceptable and
whether an occupied resource may be replaced.

**Locations.** `RouteEndpoints.h:898–1136` defines the requests
and their common synchronous entrance, `visitTakeoff(request)`.
`takeoff_detail::Contract` selects the resolver for each request.
The request borrows the caller's resources and callbacks for the duration
of the call. The following sections identify the individual contracts.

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
  the router can check general Takeoff paths (§3.4.3).
- The free Takeoff check examines direct exits and exits through available
  JOINTs. It excludes busy and deadend SRCs and requires a nonempty
  destination list for the selected SRC.

The free check stops when it finds a suitable exit or exhausts its search
allowance. It does not reserve that exit, select an arrival Tile or check
whether the route can continue from the arrival DST.

A topology check can deliberately include every valid SRC on a Tile,
even one which the mapped output cannot reach. This gives a conservative
bound on possible destinations. It cannot establish a Takeoff from that
output.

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

A direct connection needs neither JOINT. For each SRC it tries, Takeoff
uses [Local Search (§3.12.9)](routing_3_12-local_search.md#3129-compact-takeoff-and-landing-paths) to select a compact path from the output LOCAL.

Takeoff checks the required SRC for connectivity and exclusions, or
tries eligible SRCs in angle order. It excludes reserved JOINTs from
the start. If the caller rejects a path, only its busy JOINTs are
added to the exclusions for the remaining SRCs.

**Locations.** `RouteEndpoints.h:949–959` defines `TakeoffSources`.
`FastForwardSearch.cpp:175–223,243–249` implements the shared
`visitTakeoffSources()` scan and `takeoff_detail::selectSources()`.
`LocalSearch.cpp:628–661` implements `findCompactPathToSrc()` and
`selectTakeoffPath()`. A compact `LocalPath` stores the intermediate
nodes in `joint` and `joint2`, with `-1` for an unused position.

### 3.4.3. General Takeoff paths

**Problem.** A compact Takeoff path cannot represent a connection
through another LOCAL or more than two JOINTs.

**Solution.** Takeoff uses [Local Search (§3.12.6)](routing_3_12-local_search.md#3126-searching-from-a-mapped-pin)
to find a path from the mapped output LOCAL to an SRC.

**Locations.** `RouteMoving.cpp:11241` requests `TakeoffMappedPath`
in `routeOutTry()`. `FastForwardSearch.cpp:225–231` delegates to
`searchMappedPin()` in the output direction.

### 3.4.4. Selecting the first physical JUMP

**Problem.** An SRC can have several physical destinations. One may be
unusable while another provides a valid continuation. The caller may
need either a list of direct arrivals or a complete first departure.

**Solution.** For direct arrivals from a mapped LOCAL, inspect only free
SRCs directly connected to that LOCAL. Do not introduce a JOINT to reach
another SRC. The caller checks which outputs may be used, which arrivals
are available and which lie inside the permitted corridor.

For example, when collecting possible starts for a connection from a
placed driver, keep each eligible arrival Tile and DST once. An inspection
which only compares two corridors need not construct a route at all.
[Landing (§3.3.7)](routing_3_03-landing_route.md#337-screening-arrivals-for-a-reverse-join)
also uses these direct arrivals to choose which sink approach to
check first. It must still prove the connection to the mapped input.

For a complete first departure, select a compact path as in §3.4.2 and
examine the physical destinations of its SRC. Ignore targets without a
usable Tile, Crossbar or DST. Apply the requested overshoot bounds.
A departure from a retained DST must not jump directly back to that same
DST on the same Tile.

Keep the departure and arrival coordinates, starting node, selected
JOINTs, SRC, physical JUMP identifier, arrival DST and available wire
names together. The caller can then judge this particular departure:

- **Skip the target.** Continue with another physical destination of
  the same SRC.
- **Reject the source.** Stop examining destinations of this SRC and
  exclude any rejected busy JOINTs before trying another SRC.
- **Accept the departure.** End the search successfully.

The source and physical-target scans share one work allowance. Reaching
the first DST supplies a starting point for the remaining route, not
necessarily the exact anchor required by the caller.

**Locations.** `RouteEndpoints.h:938–970` defines
`TakeoffDirectArrivals`, `TakeoffSources` and `TakeoffJump`.
`FastForwardSearch.cpp:233–241,329–350` implements direct enumeration
through `takeoff_detail::visitDirectArrivals()` and `DirectJumps`.
Moving requests direct arrivals in `RouteMoving.cpp:1808, 1863, 4300`.
Landing uses them in `RouteAnchorJoins.cpp:722–779`.
`FastForwardSearch.cpp:251–300` implements
`takeoff_detail::visitFirstJumps()` and the `TakeoffDecision` results
`skip`, `reject` and `accept`. It converts the absolute aim to the
relative angle used by the shared source scan.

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
`RouteAnchorJoins.cpp:1075–1106`: `takeoff_detail::joinNearby()` holds
the first hop with `EndpointNodeLease` and `TracePathLeases`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::acceptReachedDriver()`.

### 3.4.6. Resolving a driver during Backward tracing

**Problem.** Backward tracing has found a physical SRC which can feed
the current arrival DST. It still needs a driver placement whose mapped
output can reach that SRC without invalidating the traced suffix.

**Solution.** Check whether the source Tile is eligible for a driver
placement. A fixed retrace with known output Tiles restricts the choice
to those Tiles. A placement search can impose additional bounds.

The information needed to evaluate the placement depends on the
departure:

- For an ordinary free departure, offer the source Tile and exact SRC.
  The proposed placement supplies its output LOCAL and local path.
- If placement depends on the complete connection, make the proposed
  route available on demand. Keep the traced suffix and update the first
  departure for each proposed output, rather than rebuilding the suffix
  for every alternative.
- If the departure is blocked, identify the exact arrival Tile and DST
  as well. Permission to use one physical JUMP is not permission to use
  every destination of its SRC.

A proposal with no physical placement candidate need not consume the
allowance for expensive placement checks. The enclosing trace accounts
for the probe and verifies the proposed departure before returning a
route.

Prepend the chosen departure to the suffix in routing order. When
requested, first check the complete route fragments, then offer the
reached driver and route with temporary trace leases suspended. A
successful placement alone does not imply acceptance. If a refused
attempt could have moved the driver, discard the previous driver hints
unless this is a fixed retrace.

**Locations.** `RouteEndpoints.h:898–926` defines `TakeoffPlacement`,
`TakeoffPathPlacement` and `TakeoffBlockedPlacement`.
`RouteEndpoints.cpp:221–243` implements their three probe resolvers.
`RouteAnchorJoins.cpp:1239–1337` selects the placement probe and
materializes the proposed route on demand in `routeBackwardToTakeoff()`.
`FastBackwardSearch.cpp` implements `mayProbeDriverTile()`,
`TraceRouteBackward::tryBlockedTakeoff()`, the free placement check in
`TraceRouteBackward::fastBackwardSearch()` and the `accept_route` and
`try_reached_driver` checks in `TraceRouteBackward::acceptReachedDriver()`.

### 3.4.7. Connecting a fixed driver to the exact anchor

**Problem.** A traced suffix already connects an arrival DST to the
sink. The missing prefix must reach that exact Tile and numeric DST.
Reaching another DST on the same Tile leaves a gap in the route.

**Solution.** Keep the suffix and consider the driver's mapped outputs
on each routing Tile. Skip leased output pins. All outputs on a Tile
share the work left for that attempt.

Before undertaking a nearby connection, check whether the anchor has a
possible ingress. A dedicated local ingress can suffice. Otherwise
inspect the incoming JUMPs and their source Tiles. A source outside the
driver Tile must itself have a possible ingress. Respect the active
leases; permission to consider an occupied departure on the driver Tile
does not authorize occupied transit through other Tiles.

Only a conclusive connectivity check can rule out an approach. Missing
topology information or an interrupted examination is not proof of
disconnection.

The required prefix determines which alternatives are eligible:

- **Nearby driver.** Within the five-Tile window, try a free prefix
  under the caller's limits. If it fails and replacement is permitted,
  a separate attempt may consider an occupied first departure as
  described in §3.4.9.
- **Distant driver.** If an incoming JUMP to the anchor comes from the
  driver's routing Tile, require the first free JUMP to reach that
  exact Tile and DST. The output LOCAL can still use local relays to
  reach the SRC. Failure of this direct attempt does not establish
  that a longer route is impossible.
- **Retained trunk reconnection.** Find a free prefix within the caller's
  explicit hop limit. Reuse a previously checked component only while
  its leases remain unchanged. An incomplete check cannot establish that
  splitting the retained tree is safe.

When several exits compete at the start of an exact Forward join,
the search can prefer an SRC with a short physical connection to the
anchor. It considers direct exits and exits through local relays
separately. The preference only changes the order of attempts: it
does not prove that the connection is free or exclude the other SRCs.
If the preferred departure fails, the remaining exits are still
available in angle order.

For a free nearby prefix, Backward tracing first requests a short
approach. It widens the request only if the previous search reached
its depth limit and work remains. A cutoff on a shorter request does
not mean the full allowance was exhausted. Direct and occupied requests
use the caller's full remaining depth from the start.

All attempts share the same work allowance. The five-Tile window
determines when Takeoff must complete the branch; it does not start
an independent search. Backward tracing decides whether another
predecessor can be tried after failure, as described in §3.1.3.1.

When the prefix reaches the exact anchor, append the traced edges in
routing order and then the terminal suffix. Check the complete candidate,
not just the new prefix. Publish the prefix only on success.

**Locations.** `FastBackwardSearch.cpp` implements
`mayFeedTakeoffSource()`, `mayFeedTakeoffAnchor()` and
`TraceRouteBackward::tryForwardJoin()` (lines 267–419).
`RouteEndpoints.h:972–1022` defines the common `TakeoffAnchor` and
`TakeoffNearby`, `TakeoffDirect` and `TakeoffFree` requests.
`RouteAnchorJoins.cpp:868–1118` implements `traceFreeTakeoff()`,
`takeoff_detail::joinFree()`, `joinDirect()` and `joinNearby()`.
`TraceRouteForward.cpp:95–154` starts the exact join.
`FastForwardSearch.cpp:697–706, 1017–1154` checks direct arrivals and
orders exits with `preferred_source()` and `visitForwardTransit()`.
`RoutePreemption.cpp:6045` requests the explicitly bounded free
prefix in `MovedSourceTrunks::planReconnections()`.

### 3.4.8. Takeoff from retained branches

**Problem.** An existing routing tree can already carry the driver's
signal to a useful DST. Starting again at the physical driver would
duplicate the retained path and could claim resources already owned by
the same tree.

**Solution.** Use the retained Tile and DST as the departure point for
the new branch. The original Takeoff remains part of the existing route.
The new departure connects the retained DST to an outgoing SRC and
follows a physical JUMP from there.

A driver LOCAL starts a new source departure. A retained DST starts
a fork instead. The existing tree continues to own the branch point;
the new branch owns only the resources it adds.

A backward search can identify a retained anchor by its Tile and numeric
DST. The associated route offset identifies where the new suffix joins
the retained route. There is no need to resolve another driver output
when the suffix already reaches the retained anchor.

When trimming a compact route to its Takeoff, the router finds the first
Crossbar fragment which contains a JUMP to a different Tile and retains
the route through that fragment. When extending a partial route, it
recovers the open endpoint from the retained tail. A fork fragment must
identify a DST to serve as that endpoint.

When Backward tracing reaches an eligible retained anchor, construct the
suffix without adding a new driver departure. Mark its graph arrivals and
check the suffix before offering the retained route offset and fragments
to the caller.

**Locations.** `FastForwardSearch.cpp:278–293` builds source and fork
departures in `takeoff_detail::visitFirstJumps()`. `RouteFanouts.cpp:1491`
requests `TakeoffJump` for a retained fork.
`FastBackwardSearch.cpp`: `TraceRouteBackward::fastBackwardSearch()`
clears `owns_dst` for a compact fork or `owns_from` for an explicit route edge.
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
temporary leases and complete the connection from the arrival DST.
The authorization does not permit arbitrary occupied transit farther
along the route.

Backward tracing can also offer a blocked physical JUMP to a driver
probe. The returned route records the selected Takeoff and its need for
preemption. A rejected candidate retains neither the proposed fragments
nor that requirement.

Before authorizing replacement, the preemption code verifies that the
departure belongs to the requesting driver or to its retained tree and
that the proposed local arcs exist. It collects the occupied SRC, JOINTs
and applicable arrival DST. A busy node without an identifiable route
owner is not sufficient grounds for replacement.

Takeoff search establishes the proposed connection. Identifying and
replacing incumbent routes remains the responsibility of preemption.

**Locations.** `RouteAnchorJoins.cpp:937–1118` implements the
occupied-only pass of `takeoff_detail::joinNearby()` when the request
supplies `occupied_takeoff`. It delegates first departures to
`visitTakeoff(TakeoffJump{...})` and uses ordinary Forward recursion
after authorization. `FastBackwardSearch.cpp`:
`TraceRouteBackward::tryBlockedTakeoff()` and
`TraceRouteBackward::tryForwardJoin()` record `takeoff_needs_preemption`.
`RoutePreemption.cpp`: `RouteDesign::preemptTakeoff()`.

### 3.4.10. Takeoff completion and failure

**Problem.** A selected output, an available departure and a complete
accepted route represent different stages of Takeoff. A failed attempt
must not leave a partial candidate installed as a successful connection.

**Solution.** Construct the fragments in physical routing order. A
compact Takeoff carries the output LOCAL, optional JOINTs and physical
JUMP in its first Crossbar fragment. A general Takeoff path lists the
local edges before the separate `SRC → DST` edge.

For a driver resolved at a reached SRC, append the traced suffix after
the departure. For a fixed driver, retain the complete prefix through the
exact anchor and append the backward continuation. Mark the graph
arrivals after assembling the route.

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
