## 3.1. Backward tracing (test family 1) — to a fixed anchor or moving driver

Backward tracing builds a route from the destination toward the source. It
follows JUMPs from DST to SRC and Crossbar connections from SRC to their
predecessors. The Landing connects the destination ingress to the input LOCAL.
The Takeoff connects the driver's output LOCAL to the route. An anchor is an
existing routing node at which the search can stop.

| Operation | Function |
|---|---|
| Try the compact Landing entries of each angle-ranked DST at the sink | `visitLandingEntriesByAngle()` |
| Follow incoming JUMPs from a DST to upstream SRCs | `visitIncomingJumpsByAngle()` |
| Check a preferred predecessor and then search the upstream Crossbar | `fastBackwardSearch()` |
| Visit the eligible DSTs in heading order | `visitDestinationsByAngle()` |
| Scan a DST row by direction, optionally skipping the direct DSTs | `visitRankedDstRow()` |
| Check reverse reachability across JUMPs and dedicated LOCAL links | `searchBackwardComponent()` |

### 3.1.1. Purpose and search modes

**Problem.** Build a possible route backward from the destination to the source
or an existing route anchor.

**Solution.** Start at the input pin or a supplied ingress. For a JUMP from
`A.SRC` to `B.DST`, look up `A.SRC` from `B.DST`, then find which nodes in Tile
A's Crossbar can feed that SRC. Repeat until the path joins the driver's output
LOCAL or reaches an allowed `(Tile, DST)` anchor. At a dead end, backtrack and
try another predecessor. In moving-driver mode, the search can also search for a
new legal placement with a usable Takeoff in a proposed angle direction.

**Locations.** In `TraceRouteBackward.cpp`, `traceBackwardToTakeoff()` configures
the trace and `TraceRouteBackward::run()` starts it. The callers are
`driverMoving()` in `RouteMoving.cpp` and `MovedSourceTrunks::planReconnections()`
in `RoutePreemption.cpp`. The recursive JUMP engine is `fastBackwardSearch()`
in `FastBackwardSearch.cpp`.

### 3.1.2. Landing and backward search entry

**Problem.** Select a starting ingress and determine how much route depth
remains after the Landing.

**Solution.** Use a supplied retained ingress directly, lease a supplied
ordinary ingress or enumerate Landings. For a fixed driver with a feasible
external Landing and no supplied ingress or retained anchors, try all Landings
at each whole-route depth. Otherwise deepen the search per ingress, optionally
probing a short retained branch first or scanning moving placements by STEP.
Subtract the Landing depth before tracing. An open Takeoff requires at least one
remaining hop. Landing and tracing share the caller's work allowance when
supplied. For a moved input, ordinary routing limits only the first
backward search to four hops. Fanout routing enumerates Landings for
an exact arrival.

**Locations.** In `TraceRouteBackward.cpp`, `run()` checks `hasExternalLanding()`
and calls `visitLeasedIngress()` or `visitBackwardTerminals()` in `RouteLanding.cpp`.
The ingress visitor starts each STEP in `fastBackwardSearch()`. The
STEP helpers are `searchPlacementByStep()` in `TraceRouteCommon.h` and
`iterativeFastSearch()` in `FastSearch.cpp`. The fixed and Fanout callers
are `traceFixedConnection()` and `routeFanoutConnection()`.

### 3.1.3. Backward search state and termination checks

**Problem.** When can backward tracing stop?

**Solution.** Backward tracing succeeds when it connects the destination to a
retained anchor, a fixed driver through a Forward join or a moving driver
through a Takeoff, and the connection is accepted. Reaching the driver's Tile
alone is not enough. At each `(Tile, DST)`, check for a retained anchor first.
A free predecessor DST that would consume the final STEP cannot connect to
a new Takeoff. Both a fixed driver and a movable driver still need one JUMP.
Skip that recursive call and report the depth cutoff for the next STEP.
A retained DST may complete the path immediately, so keep that candidate.
For a fixed driver with an external Landing, prune the branch if the minimum
number of Tile transitions exceeds the remaining hops. A breadth-first walk from
the driver Tiles computes this bound on demand. It calls `visitForwardTileNeighbors()`
to count JUMPs and LOCAL links between Tiles, ignoring internal Crossbar costs.
If the walk runs out of work before establishing the bound, keep the candidate.
Near a fixed driver, switch from incoming JUMPs to a forward join.
`TraceRouteForward::fastForwardSearch()` tries direct SRCs before paths through
JOINTs and LOCALs. For an occupied Takeoff the caller first checks whether
preemption can free the first JUMP. If it can, the forward trace continues
from that JUMP's DST with the remaining STEP depth. When a typed LOCAL or
JOINT edge follows, the first JUMP owns the DST. The continuation must
leave its own `owns_from` clear to avoid leasing that DST twice.
The temporary leases
stay on the stack until the caller accepts or rejects the route.
If the join fails, backtrack from the original DST. Stack, Tile visit and depth limits can also end a branch.
Cancellation or exhaustion of the search budget stops the entire search.

**Locations.** In `TraceRouteBackward.cpp`, `run()` prepares the distance bound
and the ingress visitor selects a STEP. In `FastBackwardSearch.cpp`,
`fastBackwardSearch()` checks the bound, stack space, Tile visits, depth
and remaining work. It tests retained anchors, tries fixed driver joins
and offers candidate placements to Moving.

### 3.1.4. Incoming JUMP selection between Tiles

**Problem.** Find the upstream SRCs that can reach this DST and try each
continuation in the direction of the driver.

**Solution.** The trace calls `visitIncomingJumpsByAngle()` once at a reached DST.
`incomingJumps()` borrows the Tile type's `src_by_dst` row or the fixture's
indexed sources. The search ranks that row once by angle and distance.
It calls `follow(source, transit)` for direct transit across all incoming
JUMPs before trying paths through LOCALs or JOINTs in the same order.

The callback checks the corridor, Tile visits and placement. A rejected
source returns control to the current search. A child may have a different
heading. It cannot advance its parent's order or replace its source.
Acceptance unwinds the active calls. Cancellation prevents the next callback,
including the first callback of the second pass.

**Locations.** `TraceRouteBackward.cpp` defines `incomingJumps()`.
`FastBackwardSearch.cpp` defines `TraceRouteBackward::fastBackwardSearch()` and its `follow()` callback.
`FastSearch.cpp` defines `orderBackwardIncoming()` and the blocking
`visitIncomingJumpsByAngle()` function.
`tryBlockedTakeoff()` uses the current SRC when supplied and otherwise
calls the same incoming search in direct mode.

### 3.1.5. Connecting to retained routing

**Problem.** Reuse the net's existing routing to connect a new destination
or repair a connection by rerouting only the affected fragments.

**Solution.** The caller selects where the new branch may fork from the
retained route and assigns each allowed `(Tile, DST)` an anchor ID. Backward
trace searches from the destination to one of these anchors. On an exact
match within the retained bounds, it builds only the path from the anchor
to the destination (the suffix). The retained route keeps ownership of the
shared connection. The caller can reject a candidate during tracing. For
example, moving routing checks the suffix against the original sink corridor
before claiming the Landing. On acceptance, backward trace returns the
anchor ID and the suffix. In preemption routing, the caller uses the ID to
locate the anchor, inserts a fork there and appends the suffix.

**Locations.** In `FastBackwardSearch.cpp`, `fastBackwardSearch()` matches the
anchor and tests the suffix. In `RouteMoving.cpp`, `traceMovingConnectionImpl()`
provides the anchors and calls `claim_landing()` on acceptance.
`MovedSourceTrunks::planReconnections()` in `RoutePreemption.cpp` also
uses this engine to attach a suffix.

### 3.1.6. Reverse transit inside the upstream Crossbar

**Problem.** Find an available path from a predecessor DST to the selected SRC.

**Solution.** Inside `fastBackwardSearch()`, the `follow()` callback can
try a direct retained predecessor first.
`visitBackwardTransit()` tries direct DSTs in angle order first. For each
indirect DST in angle order, it calls `localBackwardSearch()` with the
remaining STEP depth. That search follows the Crossbar arcs backwards
and calls `visit_predecessor(dst, path)` while the path is still available.
A rejected DST is consumed for this pass.
An occupied retained DST can be a valid endpoint.

**Locations.** `FastSearch.cpp` orders DSTs. `LocalSearch.cpp` implements
`localBackwardSearch()` inside one Crossbar. `FastSearchDevice.cpp` checks
the preferred DST and implements `markJointDstDeadend()`. Its proof follows
dedicated LOCAL links back to their sources before marking a JOINT.
`FastBackwardSearch.cpp` defines the callbacks
that test placement, apply path leases and enter the next Tile.

### 3.1.7. Backward routing between anchors

**Problem.** Find a route between the given anchors by tracing backward
from the destination anchor to the source anchor.

**Solution.** Each reached DST starts one blocking search within the
current STEP. The following calls remain active during the next Tile search.

```text
TraceRouteBackward::fastBackwardSearch(arrival DST)
  visitIncomingJumpsByAngle(incoming JUMPs)
    follow(upstream SRC, transit)
      visitBackwardTransit(upstream Crossbar)
        visitBackwardTransit()
          visitDestinationsByAngle(direct DSTs)
            visitRankedDstRow()
              visit_predecessor(DST, nullptr)
          visitRankedDstRow(indirect DSTs)
            localBackwardSearch()
              visit_predecessor(DST, path)

visit_predecessor(DST, path)
  advance()
    TraceRouteBackward::fastBackwardSearch(predecessor DST)
```

The predecessor callback leases the SRC, DST and intermediate nodes.
On return it restores the previous path and releases those leases.
A refusal allows the parent search to continue with the next eligible choice.
Remote retained searches can prefer one direct predecessor and reserve work
for alternatives. Outside retained search, backward trace marks a DST as a
dead end only after an uninterrupted failure with at least one resolved
usable source Tile and no unmarked eligible DST on any such Tile.

**Locations.** In `FastBackwardSearch.cpp`, `preferredRetainedPredecessor()`
selects the preferred DST. `visit_predecessor()` holds the path while
`follow_bridge()` leases the relays and `advance()` recurses into
`fastBackwardSearch()`. `TraceRouteBackward.cpp` defines `markDeadend()`
and `isDeadend()`.

### 3.1.8. Direction switch and Forward Takeoff

**Problem.** Connect a mapped driver to the exact `(Tile, DST)` reached by
Backward tracing.

**Solution.** Within the direction-switch window, start Forward search at the
driver's output LOCALs and target the current arrival. Outside the window, a
resolved driver SRC permits only a direct free JUMP. Nearby search tries free
resources before eligible occupied resources. An occupied final SRC requires a
paired Landing release or an eligible driver Takeoff. Join the resulting prefix
to the reversed Backward fragments and the Landing.

**Locations.** In `FastBackwardSearch.cpp`, `tryForwardJoin()` defines
`search_from_driver()` and `finish_prefix()`. The Takeoff helpers in
`RouteAnchorJoins.cpp` use `TraceRouteForward::run()` or pass a held
first JUMP directly to `fastForwardSearch()`.

#### 3.1.8.1. Short Takeoff paths

**Problem.** Find a free Takeoff to the target DST in one or two JUMPs.

**Solution.** Try each available mapped output LOCAL. Reject physical ingress
outside the overshoot bounds. A remote direct join allows one JUMP. A nearby
join can probe up to two JUMPs before deeper search if the remaining depth and
join conditions permit.

**Locations.** In `RouteAnchorJoins.cpp`, `fastSearchToDirectTakeoffAnchor()`
and `fastSearchToTakeoffAnchor()` share `searchFreeTakeoffAnchor()`.
`TraceRouteForward::run()` in `TraceRouteForward.cpp` sets the short pass limit.

#### 3.1.8.2. Wider and deeper Takeoff search

**Problem.** Find a longer Takeoff when the short search reaches its depth
limit.

**Solution.** An eligible join first checks the reverse component with a
64-state allowance. With a complete incoming index, the search can count minimum
remaining JUMPs under current leases and overshoot bounds and skip arrivals that
exceed the remaining depth. Wider held-sink searches can use this bound even for
adjacent arrivals. Eligible exact joins probe depths three through six below the
first deeper STEP, sharing at most 200 states and half the remaining work. The
depth limit is `min(max_hops, 10 * STEP)`. Occupied Takeoff stays within the
driver-to-anchor bounds.

**Locations.** In `FastBackwardSearch.cpp`, `tryForwardJoin()` passes the depth
limit and charges work. `TraceRouteForward::run()` in `TraceRouteForward.cpp`
checks reachability with `fastSearchCanReachStart()` and applies the STEP
limits to the Takeoff search. `TraceRouteCommon.h` defines `fixed_trace_budget`.

#### 3.1.8.3. Takeoff work allowances

**Problem.** Limit the work spent on alternative Takeoff paths to the same
arrival.

**Solution.** Each approach gets at most one hop's allowance, capped by
remaining Backward work, shared Takeoff work and the join limit. With one mapped
driver Crossbar, alternate LOCAL and JOINT paths from the same SRC to the same
arrival DST share this allowance. Free and occupied approaches have separate
counters. A move holding both endpoints shares Takeoff work across Landings and
reserves work for eligible occupied attempts.

**Locations.** In `RouteMoving.cpp`, `driverMoving()` sets the work available
for held and occupied Takeoffs. In `FastBackwardSearch.cpp`,
`fastBackwardSearch()` and `tryForwardJoin()` apply those limits.

### 3.1.9. Search completion and failure

**Problem.** Backward tracing collects route fragments from the destination
toward the source. The caller needs them in signal order and must know
whether they form a complete route from the driver or extend an existing
route from a retained anchor. If no candidate is accepted, the caller needs
to distinguish an unsuccessful search from one stopped by a work limit.

**Solution.** The search reverses the order of the collected fragments and
appends the Landing path to the destination. For a route from the driver,
it records the source Tile and SRC and prepends the Forward Takeoff path
if one was needed. For a route from a retained anchor, it sets
`completed_from_anchor`, records `anchor_id` and returns only the new
path from the anchor to the destination. The existing path from the
driver to the anchor is not copied.
The caller can inspect the assembled candidate while the temporary leases
are still held. If the caller rejects it, the search clears `fragments`
and tries another path if one remains. On acceptance, the search sets
`success` and keeps the assembled `fragments` in `BackwardTakeoffRoute`.
As the recursive calls return, they release their leases and remove only
the temporary reverse fragments. The caller can commit the route during
acceptance or use the returned fragments afterward.
If a depth limit excluded longer paths, a length-ordered search can
repeat with a higher limit while work remains. Cancellation or exhaustion
of the search budget stops further attempts. If no route was accepted,
`success` is false. `expansions_used` counts the expansions performed;
`expansion_limit_reached` indicates whether the allowance ran out.
When available, `failure_tile` and `failure_dst` identify the last blocked
reverse hop or, failing that, the deepest point explored. The search can
also return `diagnostic_fragments` showing an attempted path toward the
destination. These fragments hold no leases and cannot be committed as
a complete route.

**Locations.** In `FastBackwardSearch.cpp`, `acceptReachedDriver()` and
`tryForwardJoin()` report the result to `fastBackwardSearch()`. The
ingress visitor passes it to `run()` and `traceBackwardToTakeoff()`
in `TraceRouteBackward.cpp`.

### 3.1.10. Other backward search functions

**Problem.** Construct a route to an anchor, complete a Forward path or check
connectivity without constructing a route.

**Solution.** The endpoint routing functions trace to a specified input or
anchor. Reverse Landing builds only the suffix from a Forward anchor to the
input. Reverse Landing and Takeoff use the same blocking JUMP
and Crossbar searches. `traceFromLanding()` gives the selected ingress, remaining
STEP depth and root budget to `TraceRouteBackward::fastBackwardSearch()`.
The trace calls the endpoint callbacks while the proposed path is still
leased. A Takeoff probe can accept the mapped output. A retained branch
must match the exact Tile and DST. If an occupied DST matches, the prefix
continues to own that DST and only the new suffix is returned.

`fastBackwardSearch()` uses `visitBackwardTransit()` for direct and bridged transit.
`localBackwardSearch()` handles additional paths through a LOCAL
under the same depth limit. A LOCAL with no incoming Crossbar arc cannot
extend a backward transit path. The separate reachability check only tests
connectivity and returns no path.

**Locations.** The anchor and input adapters are in `RouteAnchorJoins.cpp`.
The reachability check `fastSearchCanReachStart()` is in `FastSearchDevice.cpp`.

#### 3.1.10.1. Backward routing to an input or anchor

**Problem.** Connect an input to one of the permitted nodes on a retained route.

**Solution.** `routeBackwardToAnchor()` passes a single anchor to
`routeBackwardToAnchors()`. The latter passes the allowed anchor set to
`routeBackwardToTakeoff()`, which follows predecessors within the resource and
depth limits. `routeBackwardToInput()` calls the same Takeoff search for an
input.

**Locations.** In `RouteAnchorJoins.cpp`, `routeBackwardToInput()` calls
`routeBackwardToTakeoff()`. `routeBackwardToAnchor()` uses
`routeBackwardToAnchors()` to supply retained anchors to the same search.

#### 3.1.10.2. Reverse search to a Forward anchor

**Problem.** Connect the last node of a Forward path to the mapped input LOCAL.

**Solution.** Trace backward from the input LOCAL to the exact Forward anchor,
checking resource availability and Landing limits. Return the suffix in signal
order from the anchor to the input.

To prioritize nearby connections, the ordinary forward trace reports free
sink DSTs through a callback. Reverse Landing checks those entries first.
A physical arrival allows a fresh check of a JOINT whose predecessor was
busy during an earlier search. The check still respects live leases and
reservations and leaves the learned mark in place. Both directions spend
states from the same root budget.

**Locations.** In `RouteAnchorJoins.cpp`, `fastSearchToLandingAnchor()`
prepares the reverse index and calls `reverseFastSearchToAnchor()`.
The callers include `traceFixedConnection()` in `RouteDesign.cpp` and
`traceMovingConnectionImpl()` in `RouteMoving.cpp`.

#### 3.1.10.3. Backward reachability check

**Problem.** Check whether any allowed start can reach the target through free
resources.

**Solution.** Walk incoming arcs from each target and compare visited
`(Tile, node, type)` states with the allowed starts. Apply resource and corridor
restrictions. Return false only after exhausting the reverse component with
complete topology. Reaching a start, incomplete topology, cancellation or
insufficient work returns true. Fanout and preemption routing use a
false result to rule out unreachable targets. A true result does not
supply a route.

**Locations.** In `FastSearchDevice.cpp`, `searchBackwardComponent()` supplies
the start, visited-node callback and bounds to `fastBackwardSearch()`.
The engine uses `localBackwardSearch()` in each Crossbar and recurses at
every admitted link. Each sibling inherits the parent’s link status.
The callers of `fastSearchCanReachStart()` are `TraceRouteForward::run()`,
`RouteDesign::routeFanoutConnection()` and `MovedSourceTrunks::planReconnections()`.


Preemption uses the same component traversal with projected node leases.
The callback receives the number of JUMPs from the target. LOCAL and JOINT
arcs leave that count unchanged. A completed four-JUMP check can exclude
a Forward arrival with insufficient remaining depth. An interrupted check
provides no such bound.

The placed-input check in `traceMovingConnectionImpl()` uses this same
reverse component traversal. Its callbacks recognize a retained arrival,
check each new physical link against the endpoint bounds and record
possible preemption points. Each child gets its own copy of the dedicated
LOCAL link status. Rejecting the child leaves the parent and its remaining
JUMP choices unchanged.
