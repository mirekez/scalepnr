## 3.4. Takeoff route (test family 4)

Takeoff supplies the departure at the driver end of a route. A new
departure starts at a mapped output LOCAL, reaches an outgoing SRC
and follows a physical JUMP to an arrival DST. If a retained branch
already carries the signal, a new fork can start at its DST instead.

The caller chooses a `visitTakeoff(request)` request according to
what it already knows. The rows below are alternatives, not successive
stages of every route.

| What the caller knows | What Takeoff must establish |
| --- | --- |
| The driver has a mapped output LOCAL (§3.4.1). | Find a usable SRC, inspect direct arrivals or offer a complete first departure. The caller need not request all three. |
| Backward tracing has reached a particular SRC (§3.4.2). | Find a driver placement and output path that can feed **that SRC** without invalidating the traced suffix. |
| The driver is fixed and the traced suffix starts at a particular Tile and DST (§3.4.3). | Supply the entire missing prefix to **that exact arrival**, even if it takes several JUMPs. |
| A retained branch already carries the signal (§3.4.4). | Start a fork at the retained DST or attach a traced suffix there without rebuilding the original departure. |

The caller keeps its route, reservations and search limits while
Takeoff examines alternatives. It decides whether to accept a
complete candidate and whether an occupied departure may be considered.

**Locations.** `RouteEndpoints.h:898–1136` defines the requests,
`takeoff_detail::Contract` and the synchronous `visitTakeoff(request)`
entry point. Requests borrow the caller's resources and callbacks for
the duration of the call.

### 3.4.1. Finding a departure from a mapped output

**Problem.** The driver placement is known. Does the caller need a
usable exit, possible arrival coordinates, or a first JUMP it can
actually try?

**Solution.** Choose the request that supplies the missing information.
A local path ends at an SRC. An arrival identifies where a JUMP can
land. A complete departure ties that arrival to a particular output,
local path and physical JUMP. None of these alone proves that the
route can continue to the sink.

#### 3.4.1.1. Selecting the output and SRC

**Problem.** A driver port can map to several output LOCALs, possibly
on different Tiles. A mapped LOCAL may belong to another endpoint,
and an SRC with physical destinations may be unreachable from the
selected output.

**Solution.** Resolve the physical output for the driver's placement
and port. Use its mapping to obtain the routing Tile and candidate
output LOCALs. When the mapping exposes outputs on several Tiles,
keep the LOCALs associated with their respective Crossbars.

For each routing Tile, combine its mapped output nodes with the placement
output candidates according to the Tile coordinates and supported LOCAL
nodes. Test ownership on that Tile. A LOCAL owned by a different endpoint
cannot serve as the driver's output.

When testing several outputs of a proposed placement, also exclude LOCAL
nodes already reserved by an earlier output of that placement.

A routable output has a directed path to an SRC with a physical
destination. The narrower free-exit check, `hasFreeTakeoff()`, looks
for a direct exit or one through available JOINTs. It excludes busy
and deadend SRCs and requires a nonempty destination list. It stops
on success or exhaustion of its allowance without reserving the exit
or choosing an arrival.

A topology check that includes every valid SRC on the Tile gives
only a bound on possible destinations. It can include SRCs that the
mapped output cannot reach.

For a particular output, Takeoff asks [Local Search](routing_3_12-local_search.md)
for the local connection. The caller chooses which result it needs:

- `TakeoffSources` offers a path to the required SRC or tries eligible
  SRCs in angle order. Each path must fit the
  [compact representation (§3.12.9)](routing_3_12-local_search.md#3129-compact-takeoff-and-landing-paths).
  Reserved JOINTs are excluded from the start. If the caller rejects a
  source, only the busy JOINTs on the rejected path are added to the
  exclusions for the remaining SRCs.
- `TakeoffMappedPath` asks for a
  [mapped output path (§3.12.6)](routing_3_12-local_search.md#3126-searching-from-a-mapped-pin)
  when the caller can use individual route edges. This also covers
  paths through intermediate LOCALs or more than two JOINTs.

**Compact describes how the path is stored.** For example, consider
this first departure:

```text
LOCAL_8 → JOINT_2 → SRC_7 ── JUMP ──→ DST_4
```

A compact departure records the output LOCAL, the JOINT, the SRC and
the physical JUMP to the arrival DST in **one Crossbar fragment**.
The explicit representation records `LOCAL_8 → JOINT_2`,
`JOINT_2 → SRC_7` and `SRC_7 → DST_4` as separate edges. Both describe
the same physical connection and use the same JOINT. Compact storage
has room for zero, one or two JOINT identifiers. It does not mean
that the LOCAL connects directly to the SRC, that the path is free,
or that the departure uses only one search step.

**Locations.** `RouteDesign.cpp`: `RouteDesign::routePlacedConnection()`,
`anyFreeRoutableOutputCandidate()` and `sourceLocalOwnedByDifferentEndpoint()`.
`RouteMoving.cpp`: `routeOutTry()` requests `TakeoffMappedPath` at
line 11253. `RouteEndpoints.h:928–936, 949–959` defines the local
requests. `FastForwardSearch.cpp:175–231, 243–249` implements
`visitTakeoffSources()`, `takeoff_detail::visitMappedPaths()` and
`takeoff_detail::selectSources()`. `LocalSearch.cpp`: `isRoutableOutputLocal()`,
`hasFreeTakeoff()`, `findCompactPathToSrc()` and `selectTakeoffPath()`
(lines 628–661 for the compact helpers). `TraceRouteBackward.cpp`:
`TraceRouteBackward::prependTakeoff()`.

#### 3.4.1.2. Inspecting direct arrivals

**Problem.** The caller may need to compare corridors or prioritize
sink approaches without constructing a departure. Which arrivals can
a free SRC directly connected to the mapped output LOCAL reach?

**Solution.** Use `TakeoffDirectArrivals` to inspect the physical
destinations of free SRCs **directly connected to this output LOCAL**.
This request does not use a JOINT to reach the SRC. The caller checks
which outputs and arrivals are available and which lie inside the
permitted corridor.

For example, when collecting possible starts for a connection from a
placed driver, keep each eligible arrival Tile and DST once. An inspection
which only compares two corridors need not construct a route at all.
[Landing (§3.3.2.4)](routing_3_03-landing_route.md#3324-selecting-promising-arrivals)
also uses these direct arrivals to choose which sink approach to
check first. It must still prove the connection to the mapped input.

**Locations.** `RouteEndpoints.h:938–947` (`TakeoffDirectArrivals`);
`FastForwardSearch.cpp:233–241, 329–350` (`visitDirectArrivals()` and
`DirectJumps`); `RouteMoving.cpp:1808, 1863, 4312` (Moving callers);
`RouteAnchorJoins.cpp:722–779` (Landing arrival preference).

#### 3.4.1.3. Offering a complete first JUMP

**Problem.** An arrival Tile and DST do not identify the output,
local path or physical JUMP that would carry the signal there. The
caller needs a complete departure to decide whether to continue the
route from that arrival.

**Solution.** `TakeoffJump` pairs a compact local path (§3.4.1.1)
with each eligible physical destination of the selected SRC. Unlike the direct-arrival inspection,
the local path may use JOINTs. Ignore targets without a usable Tile,
Crossbar or DST and apply the requested overshoot bounds. A fork from
a retained DST (§3.4.4) must not jump straight back to the same DST
on the same Tile.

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

**Locations.** `RouteEndpoints.h:949–970` (`TakeoffSources` and
`TakeoffJump`); `FastForwardSearch.cpp:251–300`
(`takeoff_detail::visitFirstJumps()`, conversion of the absolute aim
to a relative angle and the `TakeoffDecision` results `skip`, `reject`
and `accept`).

### 3.4.2. Resolving a driver for a reached SRC

**Problem.** Backward tracing has found a physical SRC which can feed
the current arrival DST. It still needs a driver placement whose mapped
output can reach that SRC without invalidating the traced suffix.

**Solution.** Unlike §3.4.1, the exit is already known. Backward
tracing keeps the suffix and asks which driver placement can supply
the missing start of the route.

```text
Driver output ? ── local path ──→ known SRC ── JUMP ──→ DST ── traced suffix
```

Check whether the source Tile is eligible for a driver
placement. A fixed retrace with known output Tiles restricts the choice
to those Tiles. A placement search can impose additional bounds.

A placement probe can supply a saved Crossbar state for a Tile.
Endpoint checks use that projected state when available and otherwise
read the live Tile state. The proposed placement need not be installed
to test its outputs.

The request determines what the placement probe receives:

- `TakeoffPlacement` offers the source Tile and exact SRC for a free
  departure. The proposed placement supplies its output LOCAL and path.
- `TakeoffPathPlacement` makes the proposed route available on demand.
  Keep the suffix and update only the first departure as each output
  is tried.
- `TakeoffBlockedPlacement` also identifies the exact arrival Tile
  and DST of a blocked JUMP. Permission to use that JUMP does not
  authorize every destination of its SRC. The selected departure
  records its need for preemption; rejection discards both the
  proposed fragments and that requirement.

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
materializes the proposed route on demand in `visitBackwardToTakeoff()`.
`FastBackwardSearch.cpp` implements `mayProbeDriverTile()`,
`TraceRouteBackward::tryBlockedTakeoff()`, the free placement check in
`TraceRouteBackward::visitAllFastBackward()` and the `accept_route` and
`try_reached_driver` checks in `TraceRouteBackward::acceptReachedDriver()`.
`RouteEndpoints.cpp`: `RouteEndpoints::driverState()` and
`RouteEndpoints::driverStateOverride()` (projected occupancy).

### 3.4.3. Connecting a fixed driver to the exact anchor

**Problem.** A traced suffix already connects an arrival DST to the
sink. The missing prefix must reach that exact Tile and numeric DST.
Reaching another DST on the same Tile leaves a gap in the route.

**Solution.** Unlike §3.4.2, the driver is known but the departure
may be several JUMPs away from the traced suffix. Unlike §3.4.1,
finding a first JUMP is insufficient unless it reaches the anchor.

```text
Fixed driver ── missing prefix ──→ exact Tile and DST ── traced suffix ──→ sink
```

Keep the suffix and consider the driver's mapped outputs on each
routing Tile. Skip leased output pins. All outputs on a Tile share
the work left for that attempt.

#### 3.4.3.1. Checking possible ingress to the anchor

**Problem.** A nearby anchor can have no usable incoming connection
under the active leases. Searching for a prefix to such an anchor
would waste the remaining work, but an incomplete check must not
exclude a possible route.

**Solution.** Check for a dedicated local ingress before undertaking
the nearby connection. If none is available, inspect the incoming
JUMPs and their source Tiles. A source outside the
driver Tile must itself have a possible ingress. Respect the active
leases; permission to consider an occupied departure on the driver Tile
does not authorize occupied transit through other Tiles.

Only a conclusive connectivity check can rule out an approach. Missing
topology information or an interrupted examination is not proof of
disconnection.

**Locations.** `FastBackwardSearch.cpp`: `mayFeedTakeoffSource()`
and `mayFeedTakeoffAnchor()`.

#### 3.4.3.2. Finding and validating the prefix

**Problem.** A possible ingress does not establish that the fixed
driver can reach the exact anchor within the permitted search depth.
Even a prefix that reaches the anchor may be incompatible with the
traced suffix.

**Solution.** Search for a prefix under the selected request's limits,
then validate it together with the traced suffix. The request determines
which prefixes can complete the join:

- **Nearby driver (`TakeoffNearby`).** Within the five-Tile window,
  try a free prefix under the caller's limits. If that fails and the
  caller permits replacement, a separate attempt can consider an
  occupied first departure (§3.4.3.3).
- **Distant driver (`TakeoffDirect`).** If an incoming JUMP to the
  anchor comes from the driver's routing Tile, require the first
  free JUMP to reach the exact Tile and DST. Here *direct* means
  **one physical JUMP to the anchor**. The LOCAL can still use
  relays to reach the SRC, unlike the direct-arrival inspection
  in §3.4.1.2. Failure does not rule out a longer route.
- **Retained trunk reconnection (`TakeoffFree`).** Find a free
  prefix within the caller's explicit hop limit. Reuse a previously
  checked component only while its leases remain unchanged. An
  incomplete check cannot establish that splitting the tree is safe.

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

**Locations.** `FastBackwardSearch.cpp`: `TraceRouteBackward::tryForwardJoin()`
(lines 267–419).
`RouteEndpoints.h:972–1022` defines the common `TakeoffAnchor` and
`TakeoffNearby`, `TakeoffDirect` and `TakeoffFree` requests.
`RouteAnchorJoins.cpp:868–1118` implements `visitFreeTakeoff()`,
`takeoff_detail::joinFree()`, `joinDirect()` and `joinNearby()`.
`TraceRouteForward.cpp:95–154` starts the exact join.
`FastForwardSearch.cpp:697–706, 1017–1154` checks direct arrivals and
orders exits with `preferred_source()` and `visitAllForwardTransit()`.
`RoutePreemption.cpp:6045` requests the explicitly bounded free
prefix in `MovedSourceTrunks::planReconnections()`.

#### 3.4.3.3. Authorizing an occupied first departure

**Problem.** A fixed driver may have no free departure even though
releasing an occupied SRC, JOINT or first-arrival DST would permit a
connection. A busy bit alone does not authorize replacement.

**Solution.** When the caller permits an occupied attempt, examine
the exact first JUMP and its local path. Skip leased output pins and
exclude JOINTs reserved for packed inputs. Ask the preemption probe
to authorize only this departure.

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
`TraceRouteBackward::tryForwardJoin()` and `tryBlockedTakeoff()`
record `takeoff_needs_preemption`. `RoutePreemption.cpp`:
`RouteDesign::preemptTakeoff()`.

#### 3.4.3.4. Leasing the occupied first departure

**Problem.** While Forward tracing continues from the arrival DST,
a nested callback must not mistake the first departure's resources
for free routing space or the temporary path for a committed route.
Releasing a temporary claim must not clear an incumbent route's busy bit.

**Solution.** Temporarily lease the output LOCAL, SRC and selected
JOINTs of the first departure. Each lease preserves the previous
occupancy of its node so that releasing it restores the original state.

When the caller must attempt route acceptance against live occupancy,
the router suspends the temporary path leases. If the caller refuses the
route, the search can resume only after recovering the leases. For the
occupied first hop, every leased bit must still have its expected prior
occupancy before any of the bits are restored.

If a callback changed the underlying route and the leases cannot be
recovered, the router stops using that path. It must not continue the
search with the old assumptions about resource availability.

**Locations.** `RouteAnchorJoins.cpp:1075–1106`:
`takeoff_detail::joinNearby()` holds the first hop with
`EndpointNodeLease` and `TracePathLeases`.
`FastBackwardSearch.cpp`: `TraceRouteBackward::acceptReachedDriver()`.

### 3.4.4. Takeoff from retained branches

**Problem.** An existing routing tree can already carry the driver's
signal to a useful DST. Starting again at the physical driver would
duplicate the retained path and could claim resources already owned by
the same tree.

**Solution.** Use the retained Tile and DST as the departure point for
the new branch. The original Takeoff remains part of the existing route.
The new departure connects the retained DST to an outgoing SRC and
follows a physical JUMP from there.

The existing tree continues to own the branch point; the new branch
owns only the resources it adds. The first JUMP is offered as in
§3.4.1.3, but it starts at the retained DST rather than a driver LOCAL.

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
`FastBackwardSearch.cpp`: `TraceRouteBackward::visitAllFastBackward()`
clears `owns_dst` for a compact fork or `owns_from` for an explicit route edge.
`RouteEndpoints.h`: `RouteAnchorOffsets`.
`RouteHelpers.cpp`: `firstTakeoffEnd()` and `partialRouteEndpoint()`.
`RoutePreemption.cpp`: `trimNetRouteToTakeoff()`.

### 3.4.5. Takeoff completion and failure

**Problem.** A selected output, an available departure and a complete
accepted route represent different stages of Takeoff. A failed attempt
must not leave a partial candidate installed as a successful connection.

**Solution.** Assemble the fragments in signal order, preserving the
selected path representation (§3.4.1.1) and retained-node ownership
(§3.4.4).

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

Submit the assembled route to the caller's acceptance checks.
On refusal, discard the candidate and try another eligible alternative
only if the active search can still continue.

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
