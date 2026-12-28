## 3.1. Backward tracing (test family 1) — to a fixed anchor or moving driver

Backward tracing connects a destination to a driver or to an anchor on an
existing route. The search works against the signal direction. From the
current DST, it follows an incoming JUMP back to its SRC. If the route
cannot end there, the search continues through the upstream Crossbar to a
predecessor DST.

The shared searches are blocking. `fastBackwardSearch()` follows JUMPs and
`localBackwardSearch()` searches within a Crossbar. They call visitors while the
current source or path is available. A visitor can accept a connection, reject
it or start another search before returning. The routing algorithm does not
collect lists of nodes to process later.

| Operation | Function |
|---|---|
| Try Landing entries in DST angle order | `visitLandingEntriesByAngle()` |
| Follow incoming JUMPs to upstream SRCs | `visitIncomingJumpsByAngle()` |
| Trace backward from an arrival DST | `fastBackwardSearch()` |
| Visit eligible DSTs in heading order | `visitDestinationsByAngle()` |
| Scan a DST row, optionally skipping direct DSTs | `visitRankedDstRow()` |
| Check reverse reachability across Tiles | `searchBackwardComponent()` |

### 3.1.1. Purpose and search modes

**Problem.** Build a possible route backward from the destination to the source
or an existing route anchor.

**Solution.** `traceBackwardToTakeoff()` sets up the endpoint callbacks.
`TraceRouteBackward::run()` starts with a supplied ingress or asks the Landing
search to visit each eligible ingress. At each reached DST,
`TraceRouteBackward::fastBackwardSearch()` can accept a retained anchor, request
a Forward join to a fixed driver or ask the incoming JUMP search to call
`follow()` for each upstream SRC. For a moving driver, `follow()` can probe
placement and a Takeoff at the current source Tile. If the route cannot end
there, the callback can continue through that Tile's Crossbar. Moving and
preemption routing supply their own conditions for accepting a connection.

**Locations.** In `TraceRouteBackward.cpp`, `traceBackwardToTakeoff()`
configures the trace and `TraceRouteBackward::run()` starts it. The callers are
`driverMoving()` in `RouteMoving.cpp` and
`MovedSourceTrunks::planReconnections()` in `RoutePreemption.cpp`. The recursive
JUMP engine is `fastBackwardSearch()` in `FastBackwardSearch.cpp`.

### 3.1.2. Landing and backward search entry

**Problem.** Select a starting ingress and determine how much route depth
remains after the Landing.

**Solution.** `run()` uses a supplied retained ingress directly, calls
`visitLeasedIngress()` for an ordinary supplied ingress or asks
`visitBackwardTerminals()` to offer Landings. The ingress visitor deducts the
Landing depth before starting `fastBackwardSearch()`. An open Takeoff needs at
least one remaining hop. Landing and tracing share the caller's work allowance
when supplied. For a fixed driver with a feasible external Landing and no
supplied ingress or retained anchors, `run()` tries all Landings at each
whole-route depth. Otherwise the visitor can deepen per ingress, probe a short
retained branch first or scan moving placements by STEP. Ordinary routing limits
only the initial moved-input probe to four hops. Fanout routing uses its own
Landing visitor for an exact arrival.

**Locations.** In `TraceRouteBackward.cpp`, `run()` checks
`hasExternalLanding()` and calls `visitLeasedIngress()` or
`visitBackwardTerminals()` in `RouteLanding.cpp`. The ingress visitor starts
each STEP in `fastBackwardSearch()`. The STEP helpers are
`searchPlacementByStep()` in `TraceRouteCommon.h` and `iterativeFastSearch()` in
`FastSearch.cpp`. The fixed and Fanout callers are `traceFixedConnection()` and
`routeFanoutConnection()`.

### 3.1.3. Backward search state and termination checks

**Problem.** When can backward tracing stop?

**Solution.** At each `(Tile, DST)`, `TraceRouteBackward::fastBackwardSearch()`
checks the search limits and tests for an exact retained anchor. Reaching the
driver's Tile alone does not complete a route. A free predecessor DST that would
consume the final STEP still needs a JUMP to a fixed or moving driver's Takeoff.
Skip that recursive call and report a depth cutoff for the next STEP. A retained
DST can complete the path immediately, so keep that candidate. For a fixed
driver with an external Landing, prune the branch if the minimum number of Tile
transitions exceeds the remaining hops. An on-demand breadth-first walk from the
driver Tiles calls `visitForwardTileNeighbors()` to count inter-Tile JUMPs and
LOCAL links, ignoring internal Crossbar costs. An inconclusive bound does not
exclude the branch. Near a fixed driver, try a Forward join to the current DST.
A failed join returns control to the enclosing search. Stack, Tile visit and
depth limits can end a branch. Cancellation or exhausted work stops the search
without implying acceptance.

**Locations.** In `TraceRouteBackward.cpp`, `run()` prepares the distance bound
and the ingress visitor selects a STEP. In `FastBackwardSearch.cpp`,
`fastBackwardSearch()` checks the bound, stack space, Tile visits, depth and
remaining work. It tests retained anchors, tries fixed driver joins and offers
candidate placements to Moving.

### 3.1.4. Incoming JUMP selection between Tiles

**Problem.** Which upstream SRCs can drive the current DST, and in what order
should the trace try them?

**Solution.** For an arrival `B.DST`, `incomingJumps()` borrows the Tile type's
`src_by_dst` row or the fixture's indexed sources. `visitIncomingJumpsByAngle()`
ranks the incoming JUMPs once by angle and distance. It calls `follow(source,
transit)` for each upstream `A.SRC` in direct mode, then repeats the same order
in bridged mode. Direct and bridged describe the path inside A, not two kinds of
JUMP. `follow()` checks the corridor, Tile visits and placement constraints. It
can probe a driver or start Crossbar transit for that SRC. A nested search can
use a different heading without changing the parent's source or order. A refusal
lets the scan continue unless stopped. Cancellation prevents the next callback,
including the first callback of the second pass.

**Locations.** `TraceRouteBackward.cpp` defines `incomingJumps()`.
`FastBackwardSearch.cpp` defines `TraceRouteBackward::fastBackwardSearch()` and
its `follow()` callback. `FastSearch.cpp` defines `orderBackwardIncoming()` and
the blocking `visitIncomingJumpsByAngle()` function. `tryBlockedTakeoff()` uses
the current SRC when supplied and otherwise calls the same incoming search in
direct mode.

### 3.1.5. Connecting to retained routing

**Problem.** Reuse the net's existing routing to connect a new destination or
repair a connection by rerouting only the affected fragments.

**Solution.** The caller identifies the allowed fork points by `(Tile, DST)` and
anchor ID. On reaching an exact match within the retained bounds,
`TraceRouteBackward::fastBackwardSearch()` builds only the suffix from that
anchor to the destination. The existing route keeps the shared prefix. The
caller can inspect the suffix before the active search unwinds. For example,
moving routing checks the original sink corridor before claiming the Landing. A
refusal does not commit a fork. On acceptance, the trace records the anchor ID
and the suffix. Preemption routing uses the ID to locate the fork point and
attach the new fragments.

**Locations.** In `FastBackwardSearch.cpp`, `fastBackwardSearch()` matches the
anchor and tests the suffix. In `RouteMoving.cpp`, `traceMovingConnectionImpl()`
provides the anchors and calls `claim_landing()` on acceptance.
`MovedSourceTrunks::planReconnections()` in `RoutePreemption.cpp` also uses this
engine to attach a suffix.

### 3.1.6. Reverse transit inside the upstream Crossbar

**Problem.** Find an available path from a predecessor DST to the selected SRC.

**Solution.** For the current `A.SRC`, `follow()` can try a preferred direct
retained DST first. `visitBackwardTransit()` visits direct DSTs in angle order
and calls `visit_predecessor(dst, nullptr)` for each. The indirect pass skips
the direct DSTs. For each remaining DST in angle order, `localBackwardSearch()`
follows reverse Crossbar arcs within the remaining STEP depth. It offers the
bridge to `visit_predecessor(dst, path)` while the path is still available.
Rejecting that DST advances to another exit rather than trying another chain to
the same DST in this pass. The visitor checks whether the endpoint is usable; an
occupied retained DST can still be a valid endpoint.

**Locations.** `FastSearch.cpp` orders DSTs. `LocalSearch.cpp` implements
`localBackwardSearch()` inside one Crossbar. `FastSearchDevice.cpp` checks the
preferred DST and implements `markJointDstDeadend()`. Its proof follows
dedicated LOCAL links back to their sources before marking a JOINT.
`FastBackwardSearch.cpp` defines the callbacks that test placement, apply path
leases and enter the next Tile.

### 3.1.7. Backward routing between anchors

**Problem.** Find a route between the given anchors by tracing backward from the
destination anchor to the source anchor.

**Solution.** `TraceRouteBackward::fastBackwardSearch()` routes between the
anchors by recursively trying predecessors within the current STEP. Both the
incoming JUMP search and the Crossbar search remain active while
`visit_predecessor()` extends the route.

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

For example, if `A.DST` feeds `A.SRC` and a JUMP connects `A.SRC` to `B.DST`,
the visitor temporarily leases the eligible endpoints and any bridge nodes,
records the reverse fragments and calls `advance()`. `advance()` reenters
`fastBackwardSearch()` at `A.DST` with reduced depth. On return, the visitor
restores the previous reverse path and releases its temporary leases, including
on success. If the continuation fails without stopping the search, the Crossbar
search can offer another DST. When those exits are exhausted, the incoming
search can offer another SRC. A remote retained search can reserve work for
alternatives. Outside retained search, an uninterrupted failure can trigger
`markDeadend()` only if at least one usable source Tile was resolved and no such
Tile has an eligible unmarked DST. Temporary occupancy alone cannot justify a
persistent mark.

**Locations.** In `FastBackwardSearch.cpp`, `preferredRetainedPredecessor()`
selects the preferred DST. `visit_predecessor()` holds the path while
`follow_bridge()` leases the relays and `advance()` recurses into
`fastBackwardSearch()`. `TraceRouteBackward.cpp` defines `markDeadend()` and
`isDeadend()`.

### 3.1.8. Direction switch and Forward Takeoff

**Problem.** Connect a mapped driver to the exact `(Tile, DST)` reached by
Backward tracing.

**Solution.** Within the direction-switch window, `tryForwardJoin()` starts
Forward search at the driver's output LOCALs and targets the exact arrival held
by Backward tracing. Outside the window, a resolved driver SRC permits only a
direct free JUMP. Nearby search tries free resources before eligible occupied
resources. `TraceRouteForward::fastForwardSearch()` tries direct SRCs before
paths through JOINTs and LOCALs. An occupied final SRC requires a paired Landing
release or an eligible driver Takeoff. For an occupied Takeoff, the caller
checks whether preemption can free the first JUMP. If so, Forward tracing
continues from that JUMP's DST with the remaining STEP depth. The first JUMP
owns the DST, so a following typed LOCAL or JOINT edge must leave `owns_from`
clear to avoid leasing the DST twice. `finish_prefix()` combines the proposed
prefix, the reversed Backward fragments and the Landing while the temporary
leases are still held. The caller can then accept or reject the complete route.

**Locations.** In `FastBackwardSearch.cpp`, `tryForwardJoin()` defines
`search_from_driver()` and `finish_prefix()`. The Takeoff helpers in
`RouteAnchorJoins.cpp` use `TraceRouteForward::run()` or pass a held first JUMP
directly to `fastForwardSearch()`.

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
checks reachability with `fastSearchCanReachStart()` and applies the STEP limits
to the Takeoff search. `TraceRouteCommon.h` defines `fixed_trace_budget`.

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
toward the source. The caller needs them in signal order and must know whether
they form a complete route from the driver or extend an existing route from a
retained anchor. If no candidate is accepted, the caller needs to distinguish an
unsuccessful search from one stopped by a work limit.

**Solution.** The search reverses the order of the collected fragments and
appends the Landing path to the destination. For a route from the driver, it
records the source Tile and SRC and prepends the Forward Takeoff path if one was
needed. For a route from a retained anchor, it sets `completed_from_anchor`,
records `anchor_id` and returns only the new path from the anchor to the
destination. The existing path from the driver to the anchor is not copied. The
caller can inspect the assembled candidate while the temporary leases are still
held. If the caller rejects it, the search clears `fragments` and tries another
path if one remains. On acceptance, the search sets `success` and keeps the
assembled `fragments` in `BackwardTakeoffRoute`. As the recursive calls return,
they release their leases and remove only the temporary reverse fragments. The
caller can commit the route during acceptance or use the returned fragments
afterward. If a depth limit excluded longer paths, a length-ordered search can
repeat with a higher limit while work remains. Cancellation or exhaustion of the
search budget stops further attempts. If no route was accepted, `success` is
false. `expansions_used` counts the expansions performed;
`expansion_limit_reached` indicates whether the allowance ran out. When
available, `failure_tile` and `failure_dst` identify the last blocked reverse
hop or, failing that, the deepest point explored. The search can also return
`diagnostic_fragments` showing an attempted path toward the destination. These
fragments hold no leases and cannot be committed as a complete route.

**Locations.** In `FastBackwardSearch.cpp`, `acceptReachedDriver()` and
`tryForwardJoin()` report the result to `fastBackwardSearch()`. The ingress
visitor passes it to `run()` and `traceBackwardToTakeoff()` in
`TraceRouteBackward.cpp`.

### 3.1.10. Other backward search functions

**Problem.** Construct a route to an anchor, complete a Forward path or check
connectivity without constructing a route.

**Solution.** The endpoint routing functions trace to a specified input or
anchor. Reverse Landing builds only the suffix from a Forward anchor to the
input. Reverse Landing and Takeoff use the same blocking JUMP and Crossbar
searches. `traceFromLanding()` gives the selected ingress, remaining STEP depth
and root budget to `TraceRouteBackward::fastBackwardSearch()`. The trace calls
the endpoint callbacks while the proposed path is still leased. A Takeoff probe
can accept the mapped output. A retained branch must match the exact Tile and
DST. If an occupied DST matches, the prefix continues to own that DST and only
the new suffix is returned. `fastBackwardSearch()` uses `visitBackwardTransit()`
for direct and bridged transit. `localBackwardSearch()` handles additional paths
through a LOCAL under the same depth limit. A LOCAL with no incoming Crossbar
arc cannot extend a backward transit path. The separate reachability check only
tests connectivity and returns no path.

**Locations.** The anchor and input adapters are in `RouteAnchorJoins.cpp`. The
reachability check `fastSearchCanReachStart()` is in `FastSearchDevice.cpp`.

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
order from the anchor to the input. To prioritize nearby connections, the
ordinary forward trace reports free sink DSTs through a callback. Reverse
Landing checks those entries first. A physical arrival allows a fresh check of a
JOINT whose predecessor was busy during an earlier search. The check still
respects live leases and reservations and leaves the learned mark in place. Both
directions spend states from the same root budget.

**Locations.** In `RouteAnchorJoins.cpp`, `fastSearchToLandingAnchor()` prepares
the reverse index and calls `reverseFastSearchToAnchor()`. The callers include
`traceFixedConnection()` in `RouteDesign.cpp` and `traceMovingConnectionImpl()`
in `RouteMoving.cpp`.

#### 3.1.10.3. Backward reachability check

**Problem.** Check whether any allowed start can reach the target through free
resources.

**Solution.** Walk incoming arcs from each target and compare visited `(Tile,
node, type)` states with the allowed starts. Apply resource and corridor
restrictions. Return false only after exhausting the reverse component with
complete topology. Reaching a start, incomplete topology, cancellation or
insufficient work returns true. Fanout and preemption routing use a false result
to rule out unreachable targets. A true result does not supply a route.
Preemption uses the same component traversal with projected node leases. The
callback receives the number of JUMPs from the target. LOCAL and JOINT arcs
leave that count unchanged. A completed four-JUMP check can exclude a Forward
arrival with insufficient remaining depth. An interrupted check provides no such
bound. The placed-input check in `traceMovingConnectionImpl()` uses this same
reverse component traversal. Its callbacks recognize a retained arrival, check
each new physical link against the endpoint bounds and record possible
preemption points. Each child gets its own copy of the dedicated LOCAL link
status. Rejecting the child leaves the parent and its remaining JUMP choices
unchanged.

**Locations.** In `FastSearchDevice.cpp`, `searchBackwardComponent()` supplies
the start, visited-node callback and bounds to `fastBackwardSearch()`. The
engine uses `localBackwardSearch()` in each Crossbar and recurses at every
admitted link. Each sibling inherits the parent’s link status. The callers of
`fastSearchCanReachStart()` are `TraceRouteForward::run()`,
`RouteDesign::routeFanoutConnection()` and
`MovedSourceTrunks::planReconnections()`.
