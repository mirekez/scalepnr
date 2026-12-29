## 3.1. Backward tracing (test family 1) — to a fixed anchor or moving driver

Backward tracing follows the route against the signal direction. For example,
the signal travels from `A.DST` through `A.SRC` to `B.DST`. If the trace cannot
finish at `B.DST`, it follows the incoming JUMP back to `A.SRC`. If it cannot
finish there either, it searches the Crossbar in A for a predecessor `A.DST` and
continues from that DST.

`TraceRouteBackward::run()` schedules the search attempts.
`fastBackwardSearch()` and `localBackwardSearch()` perform the blocking
traversal. Routing callbacks decide whether to accept a connection, reject a
candidate or continue tracing from it. A callback can start another search
before returning, while the current path is still available. See [Fast
search](routing_3_11-fast_search.md) for the shared traversal and ordering
rules.

### 3.1.1. Selecting the source endpoint

**Problem.** Determine where a backward trace can complete the connection when
the source is a retained route, a fixed driver or a driver whose placement is
still open.

**Solution.** `traceBackwardToTakeoff()` configures the trace with the permitted
endpoints and the caller's acceptance callbacks. To reuse a retained route, the
trace must reach an allowed `(Tile, DST)`. It then builds only the suffix from
that anchor to the destination. For a fixed driver, it can request a Forward
search from the mapped output to the exact DST reached by Backward tracing. For
a moving driver, it can test placement and a Takeoff at an upstream SRC. The
caller can still reject the resulting connection.

**Locations.** `traceBackwardToTakeoff()` in `TraceRouteBackward.cpp` configures
`TraceRouteBackward`. In `FastBackwardSearch.cpp`, `fastBackwardSearch()` tests
retained anchors, `tryForwardJoin()` connects a fixed driver and `follow()`
probes moving driver placements.

### 3.1.2. Starting and scheduling backward searches

**Problem.** Choose the starting ingress and decide how much depth each attempt
can use.

**Solution.** `run()` starts directly at a supplied retained ingress. It passes
any other supplied ingress to `visitLeasedIngress()`. With no supplied ingress,
`visitBackwardTerminals()` offers eligible Landings to the ingress visitor. The
visitor deducts the Landing depth before starting `fastBackwardSearch()`. If the
Takeoff is still open, at least one hop must remain. For a fixed driver with a
feasible external Landing, no supplied ingress and no retained anchors, `run()`
tries the eligible Landings at the current route depth before increasing it. The
Takeoff, backward path and Landing must all fit that depth. Other searches can
deepen at one ingress, try a short retained branch first or test moving
placements by STEP. Landing and tracing share the caller's work allowance when
supplied. The ordinary moved-input probe keeps its four-hop limit even on a
wider retry. Fanout supplies its own Landing visitor for an exact arrival.

**Locations.** `TraceRouteBackward::run()` and `IngressVisitor::operator()` in
`TraceRouteBackward.cpp` schedule the attempts. `RouteLanding.cpp` implements
`visitLeasedIngress()` and `visitBackwardTerminals()`. See
`traceFixedConnection()` in `RouteDesign.cpp` and `routeFanoutConnection()` in
`RouteFanouts.cpp` for the caller limits.

### 3.1.3. Checks at the current DST

**Problem.** Decide whether the route can end at the current `(Tile, DST)`,
whether another predecessor can still lead to the source or whether to stop
exploring this path.

**Solution.** `fastBackwardSearch()` tests for an exact retained anchor.
Reaching the driver's Tile alone is insufficient: the route must connect to its
output. If a free, non-retained predecessor would use the last hop of the STEP,
a fixed or moving driver would still need one more JUMP. The search reports a
depth cutoff instead of recursing. A retained predecessor can complete the
connection without another JUMP and must still be tested. For a fixed driver
with an external Landing, the search can also exclude a path when the minimum
number of Tile transitions from the driver exceeds the remaining depth. This
lower bound counts inter-Tile JUMPs and LOCAL links but ignores internal
Crossbar costs. An inconclusive bound does not exclude the path. A failed
Forward join can leave other predecessors to try. Stack and Tile visit limits
restrict further recursion. Cancellation or exhausted work stops the search
without accepting a route.

**Locations.** `TraceRouteBackward::run()` in `TraceRouteBackward.cpp` prepares
the distance bound using `visitForwardTileNeighbors()`.
`TraceRouteBackward::fastBackwardSearch()` in `FastBackwardSearch.cpp` checks
the current arrival and the depth required by each predecessor.

### 3.1.4. Following incoming JUMPs

**Problem.** Given an arrival such as `B.DST`, find the upstream SRCs that can
drive it through a JUMP.

**Solution.** `incomingJumps()` identifies the incoming connections for this
exact DST. `visitIncomingJumpsByAngle()` orders them using the search heading
and calls `follow()` with one resolved source at a time. For example, the JUMP
from `A.SRC` to `B.DST` gives `follow()` the source `A.SRC`. The callback can
test a driver connection there before looking for a predecessor inside A. The
visitor first offers the incoming sources for direct Crossbar transit, then
visits them again for bridged transit if the search continues. These are two
ways to reach an SRC inside its Tile, not two kinds of JUMP. Each callback
finishes before the visitor offers the next source.

**Locations.** `TraceRouteBackward::fastBackwardSearch()` in
`FastBackwardSearch.cpp` supplies `follow()` to `visitIncomingJumpsByAngle()` in
`FastSearch.cpp`.

### 3.1.5. Joining a retained route

**Problem.** Repair a connection without rebuilding the part of the route that
is still usable.

**Solution.** The caller maps each arrival it can keep to an anchor ID. For
example, if the route up to `A.DST` is still usable but the destination has
moved, the trace searches backward from the new destination for that exact
`(Tile, DST)`. A different DST in A does not match. On a match, the search
builds the suffix in signal order and offers it to the caller's acceptance
callback, if supplied. The anchor ID identifies the prefix to keep. That prefix
already owns `A.DST`, so the new suffix must not claim it again.

**Locations.** `TraceRouteBackward::fastBackwardSearch()` in
`FastBackwardSearch.cpp` checks `retained_anchors` and records `anchor_id` and
`completed_from_anchor`. `RouteMoving.cpp` supplies retained arrivals and checks
candidate suffixes in `claim_landing()`.

### 3.1.6. Finding predecessor DSTs in the Crossbar

**Problem.** If the trace cannot finish at `A.SRC`, find a DST in A that can
feed this SRC through a usable Crossbar path.

**Solution.** `follow()` searches backward from the SRC. A direct path connects
`A.DST` to `A.SRC` without an intermediate node. A bridged path passes through
LOCAL or JOINT nodes. When tracing toward a remote retained anchor, the search
can try a preferred direct DST before the ordinary traversal and skip it during
that traversal. `visitBackwardTransit()` offers each predecessor to
`visit_predecessor()` with its bridge path, or with no path for a direct
connection. When the endpoint search needs to check dedicated LOCAL links, it
defers those paths to a separate `localBackwardSearch()` call with the active
reservations and work budget. Both searches use the same predecessor callback.

**Locations.** `follow()` and `visit_predecessor()` are in
`FastBackwardSearch.cpp`. `visitBackwardTransit()` is in `FastSearch.cpp` and
`localBackwardSearch()` is in `LocalSearch.cpp`.

### 3.1.7. Backward routing between anchors

**Problem.** Find a route between the given anchors by tracing backward from the
destination anchor to the source anchor.

**Solution.** `fastBackwardSearch()` performs the routing within one depth
attempt. Each incoming JUMP and Crossbar path to a predecessor DST gives the
search one possible continuation. For example, after finding that `A.DST` can
feed `A.SRC` and thus `B.DST`, the search must still connect the source anchor
to `A.DST`. The predecessor callback records the reverse fragment and
temporarily leases the nodes used by this choice. While those leases are active,
`advance()` can call `fastBackwardSearch()` at `A.DST` with the updated depth
and bounds. The nested call returns before the callback does. The callback then
removes the temporary fragment and releases its leases, whether the search
succeeded or failed. If the connection failed and work remains, the visitor can
try another Crossbar path or incoming JUMP.

**Locations.** In `FastBackwardSearch.cpp`,
`TraceRouteBackward::fastBackwardSearch()` defines `visit_predecessor()`,
`follow_bridge()` and `advance()`. The recursive call is in `advance()`.

### 3.1.8. Connecting the driver to the backward path

**Problem.** Connect the driver to the path already traced from the destination.

**Solution.** For a fixed driver, `tryForwardJoin()` requests a Forward path
from the mapped output to the exact DST reached by the backward trace. The join
can use only the depth left in the current STEP and charges its work to the
backward search. If the join reaches that depth limit, the backward search can
request a deeper STEP. For a moving driver, `follow()` can instead test whether
a placement can drive the SRC of the incoming JUMP. In either case the caller
can reject the candidate while the backward path is still available. If work
remains, the search can then try another connection. See [Fast
search](routing_3_11-fast_search.md) for exact Takeoff ordering, pruning and
wider retries.

**Locations.** `tryForwardJoin()`, `follow()` and `acceptReachedDriver()` in
`FastBackwardSearch.cpp` handle the driver connection.

### 3.1.9. Search completion and failure

**Problem.** Return the accepted connection in signal order and tell the caller
what was routed, how much work was used and why further attempts stopped.

**Solution.** `writeSuffix()` reverses the collected fragments and appends the
ingress suffix. For a driver connection, `BackwardTakeoffRoute` identifies the
source Tile and SRC and includes the Takeoff before this suffix when needed. For
a retained connection, `completed_from_anchor` and `anchor_id` identify the
existing prefix. Only the new suffix is returned in `fragments`. The caller can
inspect the candidate before the search unwinds. Rejection discards the
candidate and permits another attempt. Acceptance sets `success` and preserves
the assembled `fragments` when the temporary path is released. A visitor can
also stop without accepting a route, so its return value alone does not indicate
success. A depth cutoff can justify a deeper STEP while work remains.
Cancellation or exhaustion of the shared allowance stops further attempts.
`expansions_used` counts the expansions performed and `expansion_limit_reached`
reports whether a work limit was reached. On failure, `retain_failure()` can
save a longer attempted suffix in `diagnostic_fragments` and record its upstream
end in `failure_tile` and `failure_dst`. These fragments hold no leases and do
not form an accepted route.

**Locations.** `writeSuffix()`, `retain_failure()` and
`TraceRouteBackward::run()` are in `TraceRouteBackward.cpp`. `tryForwardJoin()`,
`acceptReachedDriver()` and the retained-anchor check in `fastBackwardSearch()`
are in `FastBackwardSearch.cpp`.

### 3.1.10. Backward tracing for endpoint joins

**Problem.** Determine whether the trace can connect an input to a mapped
output, a retained branch or the end of a Forward path before searching through
another Crossbar.

**Solution.** `traceFromLanding()` passes the selected ingress, remaining STEP
depth and root budget to `fastBackwardSearch()`. Endpoint callbacks test the
current arrival and incoming JUMPs before the search extends the path through an
upstream Crossbar. For example, a Takeoff probe can recognize the mapped output
at the source of an incoming JUMP. A retained branch must match the exact Tile
and DST as in 3.1.5. Reverse Landing uses the end of a Forward path as its
anchor and returns only the suffix from that anchor to the input. It tries
nearby free sink DSTs reported by the Forward trace first. Both directions share
the root budget. A caller that only needs to rule out a connection can use
`fastSearchCanReachStart()` instead. It returns false only after exhausting the
reverse component with complete topology. A true result can be inconclusive and
does not supply a route.

**Locations.** In `RouteAnchorJoins.cpp`, `routeBackwardToInput()` and
`routeBackwardToAnchors()` use `routeBackwardToTakeoff()`.
`fastSearchToLandingAnchor()` calls `reverseFastSearchToAnchor()`.
`FastBackwardSearch.cpp` invokes the endpoint callbacks. `FastSearchDevice.cpp`
implements `fastSearchCanReachStart()`.
