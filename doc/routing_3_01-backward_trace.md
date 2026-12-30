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

### 3.1.1. When can Backward tracing stop?

**Problem.** Starting at the destination, how does the trace know when it has
found a complete connection? Does it need to reach the driver itself?

**Solution.** The trace follows the same backward traversal in all three cases.
What differs is how it connects the path it has found to the source:

1. **Retained route.** The signal already reaches part of an existing route.
   The trace can stop at an allowed point on that route and reuse the path
   from the driver to that point. Only the new branch needs routing.
2. **Fixed driver.** The driver is already placed. A Forward search can
   connect its mapped output to the exact DST reached by the backward trace.
3. **Moving driver.** The driver's placement is still open. The trace can
   find a legal placement whose output can drive an upstream SRC through a
   Takeoff.

In each case the caller must accept the connection. In case 1, the caller
identifies the possible attachment points before the search, but the search
can determine which one to use (see 3.1.5). In case 3, it is the driver's
placement, not just the attachment point, that the search must find.

**Locations.** `traceBackwardToTakeoff()` in `TraceRouteBackward.cpp:635–675`
configures the fixed and moving driver cases. Callers reusing a route set
`retained_anchors` before calling `run()` (see 3.1.5). In `FastBackwardSearch.cpp`,
`fastBackwardSearch()` tests these anchors (630–676), `tryForwardJoin()`
connects a fixed driver (268–418) and `follow()` probes moving driver
placements (847–956).

### 3.1.2. Starting and scheduling backward searches

**Problem.** Choose the starting ingress and decide how much depth each attempt
can use.

**Solution.** `run()` starts directly at a supplied retained ingress. It passes
any other supplied ingress to `visitLeasedIngress()`. With no supplied ingress,
`visitBackwardTerminals()` offers eligible Landings to the ingress visitor. The
visitor deducts the Landing depth before starting `fastBackwardSearch()`. If the
Takeoff is still open, at least one hop must remain.

With an external Landing and no supplied ingress or retained anchors,
`run()` tries eligible Landings at the current route depth before increasing
it for two kinds of searches.

- A fixed driver starts at STEP and initially advances by STEP.
- In a shallow Moving Trunk placement, the preliminary probe keeps the
  heading order at each ingress (regression 8.165). When the root allowance
  exceeds one hop of search work, the placement scan tries all Landings
  at one hop and advances by one (regression 8.78).
  A reachable placement may be next to the sink even when the heading
  points toward a distant driver or its inputs. Each ingress keeps the
  smaller of ten times its STEP and the caller's hop limit.

The Takeoff, backward path and Landing must all fit the current depth.
Once Landing lower bounds are available, both searches advance one hop
at a time and skip depths below the applicable lower bound.

These depth attempts share one root work allowance. Within each attempt,
external Landings that use the same `(Tile, DST)` share a separate ingress
allowance. The ingress allowances reset at the next depth, but the root
allowance does not. Landing and tracing both charge the caller's work allowance
when supplied.

Other searches can deepen at one ingress, try a short retained branch first or
test moving placements by STEP. The ordinary moved-input probe keeps its
four-hop limit even on a wider retry. Fanout uses its own Landing visitor to
check whether a free ingress exists, using the exact branch coordinate as a
source hint. This check does not establish a connection to the branch.

**Locations.** `TraceRouteBackward.cpp:428–627` schedules attempts in
`TraceRouteBackward::run()`; `IngressVisitor::operator()` handles each ingress
at `TraceRouteBackward.cpp:259–422`. `RouteLanding.cpp:529–582, 824–914`
implements `visitLeasedIngress()` and `visitBackwardTerminals()`, respectively.
See `traceFixedConnection()` in `RouteDesign.cpp:2662–2687` for the moved-input
limit and `routeFanoutConnection()` in `RouteFanouts.cpp:1513–1530` for the
ingress check and branch ordering.

### 3.1.3. Checks at the current DST

**Problem.** Decide whether the route can end at the current `(Tile, DST)`,
whether another predecessor can still lead to the source or whether to stop
exploring this path.

**Solution.** `fastBackwardSearch()` tests for an exact retained anchor. A
match ends the search at this arrival even if the caller rejects the candidate.
The search does not continue backward through the matched anchor.

For a fixed driver, the current Tile determines whether to switch to Forward
search or continue tracing backward (see 3.1.3.1).

If a free, non-retained predecessor would use the last hop of the STEP, a fixed
or moving driver would still need one more JUMP. The search reports a depth
cutoff instead of recursing. A retained predecessor can complete the connection
without another JUMP and must still be tested.

For a fixed driver with an external Landing, the search can also exclude a path
when the minimum number of Tile transitions from the driver exceeds the
remaining depth. This lower bound counts inter-Tile JUMPs and LOCAL links but
ignores internal Crossbar costs. An inconclusive bound does not exclude the
path. Stack and Tile visit limits restrict further recursion. Cancellation or
exhaustion of the shared work allowance stops the search without accepting a
route.

**Locations.** `TraceRouteBackward::run()` prepares the distance bound in
`TraceRouteBackward.cpp:463–488` using `visitForwardTileNeighbors()` in
`FastSearchDevice.cpp:58–83`. `TraceRouteBackward::fastBackwardSearch()` checks
the current arrival in `FastBackwardSearch.cpp:525–753` and the depth required
by each predecessor in `FastBackwardSearch.cpp:1005–1062`.

#### 3.1.3.1. Switching from Backward to Forward

**Problem.** Reaching the driver's Tile does not guarantee that its mapped
output can drive the current DST. When should Backward stop and let Forward
complete the connection?

**Solution.** When Backward reaches a Tile within five Tiles of a fixed driver
on both axes (`|Δx| ≤ 5` and `|Δy| ≤ 5`), it stops looking for predecessors
at that arrival. This is a square search window, not a limit on routing hops.

Forward starts at the driver's mapped output and searches for the exact
`(Tile, DST)` reached by Backward. The starting point is known before the
search; the backward trace discovers the join point.

If the join succeeds, the two paths form a complete route. If the join is
unavailable or fails, Backward backtracks to try another branch. Outside the
window, an incoming JUMP from the driver's Tile can trigger a direct Takeoff
attempt. If that fails, Backward can still explore predecessors at the same
arrival while work remains.

**Locations.** `ROUTE_DIRECTION_SWITCH_DISTANCE` in `Wire.h:24` sets the
threshold. `withinSearchWindow()` in `FastSearch.cpp:370–374` checks both
axes. See `nearFixedDriver()`, `tryForwardJoin()` and `fastBackwardSearch()`
in `FastBackwardSearch.cpp:256–263, 268–418, 677–730, 879–893` for the switch and
direct Takeoff attempt.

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

The search can cache a DST as a backward deadend when it has incoming sources
but none of their Tiles has an unmarked predecessor DST. This test depends on
topology, not temporary occupancy. A cached deadend does not rule out a driver
connection: if an incoming Tile matches a driver, the search ignores the mark.

**Locations.** `TraceRouteBackward.cpp:101–113, 143–154, 158–179` implements
`incomingJumps()`, `isDeadend()` and `markDeadend()`, respectively.
`fastBackwardSearch()` defines `follow()` and dispatches the incoming sources
in `FastBackwardSearch.cpp:756–760, 1223–1249`. The ordering is implemented by
`visitIncomingJumpsByAngle()` in `FastSearch.cpp:197–234`.

### 3.1.5. Joining a retained route

**Problem.** Which points on an existing route can serve as anchors, and
which one will the new branch use?

**Solution.** The caller decides where the branch is allowed to start. The
backward search then tries to reach one of those points from the destination.

For example, suppose the signal already follows `Driver → A → B → C`, and
both `A` and `B` are usable branch points. The caller puts both arrivals in
`retained_anchors`. If the trace from the new destination reaches `B` and the
caller accepts the connection, the route reuses `Driver → A → B`. The trace
returns only the new suffix from `B` to the destination. It does not need to
continue to `A` or find a placement for the driver.

**Before the search**, `traceMovingConnection()` scans routes from the same
physical source, including sibling nets. `movingConnectedPrefixSize()` limits
the scan to the connected prefix. `movingBranchAnchorDst()` identifies branch
arrivals. After skipping invalid, busy unrouted and duplicate points, the caller
pairs each remaining `(Tile, DST)` with its reusable prefix
(`RouteMoving.cpp:2160–2207`). For a retained fanout return,
`traceFixedConnection()` allows just one anchor (`RouteDesign.cpp:2645–2661`).

**During the search**, a different DST in the same Tile does not match. On
an exact match, the trace builds the suffix in signal order. The retained
prefix already owns the matched DST, so the suffix must not claim it again.
The caller can check the candidate while the temporary path leases are still
active. Rejection ends this branch at the anchor. The search refreshes its
projected occupancy before returning, so other branches can still be tried
with the updated occupancy.

**Locations.** `traceMovingConnectionImpl()` collects anchors in
`RouteMoving.cpp:2160–2207`. See `claim_landing()` in `RouteMoving.cpp:3255–3321`
and the retained-candidate callbacks in `RouteMoving.cpp:3493–3513, 3586–3613`.
`traceFixedConnection()` supplies the single-anchor example in
`RouteDesign.cpp:2645–2661`. `planReconnections()` in
`RoutePreemption.cpp:5907–5931` passes all eligible arrivals, using the nearest
connected DST only as a guide. `fastBackwardSearch()` in
`FastBackwardSearch.cpp:630–676` checks `retained_anchors`, calls
`accept_retained_candidate` when supplied and records `anchor_id` and
`completed_from_anchor` on success.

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

**Locations.** In `FastBackwardSearch.cpp`, `follow()` starts at line 756,
`visit_predecessor()` at line 1005 and the preferred, ordinary and dedicated
LOCAL paths are dispatched at lines 1171–1221. See `visitBackwardTransit()`
in `FastSearch.cpp:268–297` and `localBackwardSearch()` in
`LocalSearch.cpp:1801–1815`. The latter dispatches `BackwardRelays` to
`followToDst()` and `TakeoffViaLocal` to `followViaLocal()` in
`LocalSearch.cpp:1095–1234, 1350–1448`, respectively.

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

**Locations.** In `FastBackwardSearch.cpp:1005–1169`,
`TraceRouteBackward::fastBackwardSearch()` defines `visit_predecessor()`.
Its `advance()` callback makes the recursive call and `follow_bridge()` chains
the temporary leases (`FastBackwardSearch.cpp:1122–1158`).

### 3.1.8. Connecting the driver to the backward path

**Problem.** Connect the driver to the path already traced from the destination.

**Solution.** For a nearby fixed driver, `tryForwardJoin()` searches for a
free Takeoff and can also try preemption when the caller permits it. For a
remote driver, it tests only a direct Takeoff.

The join can use only the depth left in the current STEP and charges its work
to the backward search. If the join reaches that depth limit, the backward
search can request a deeper STEP. For a moving driver, `follow()` can instead
test whether a placement can drive the SRC of the incoming JUMP.

In either case the caller can reject the candidate while the backward path is
still available. See 3.1.3.1 for when the search switches direction and which
alternatives remain after a failed join. See [Fast search](routing_3_11-fast_search.md)
for exact Takeoff ordering, pruning and wider retries.

**Locations.** `tryForwardJoin()` in `FastBackwardSearch.cpp:268–418`
selects `fastSearchToTakeoffAnchor()` for nearby drivers and
`fastSearchToDirectTakeoffAnchor()` for direct joins to remote drivers
(lines 350–353). See `FastBackwardSearch.cpp:847–956` for the moving placement
probe in `follow()` and `FastBackwardSearch.cpp:134–154` for the acceptance
check in `acceptReachedDriver()`.

### 3.1.9. Search completion and failure

**Problem.** Return the accepted connection in signal order and tell the caller
what was routed, how much work was used and why further attempts stopped.

**Solution.** `writeSuffix()` reverses the collected fragments and appends the
ingress suffix. For a driver connection, `BackwardTakeoffRoute` identifies the
source Tile and SRC and includes the Takeoff before this suffix when needed. For
a retained connection, `completed_from_anchor` and `anchor_id` identify the
existing prefix. Only the new suffix is returned in `fragments`.

The caller can inspect the candidate before the search unwinds. Rejection
discards the candidate but need not end the whole search. Acceptance sets
`success` and preserves the assembled `fragments` when the temporary path is
released. A visitor can also stop without accepting a route, so its return value
alone does not indicate success.

A depth cutoff can justify a deeper STEP while work remains. When searching
toward a remote retained anchor, the search can limit one branch's work to
reserve some for sibling predecessors. Exhausting that branch's allowance does
not prevent the parent from trying another predecessor. Cancellation or
exhaustion of the shared root allowance stops further attempts.

`expansions_used` counts the expansions performed and `expansion_limit_reached`
reports whether a work limit was reached. On failure, `retain_failure()` can
save a longer attempted suffix in `diagnostic_fragments` and record its upstream
end in `failure_tile` and `failure_dst`. These fragments hold no leases and do
not form an accepted route.

**Locations.** `writeSuffix()` is defined in `TraceRouteBackward.h:138–144`.
`TraceRouteBackward.cpp:215–228, 428–627` implements `retain_failure()` and
`TraceRouteBackward::run()`. In `FastBackwardSearch.cpp`, see
`acceptReachedDriver()` (134–154), `tryForwardJoin()` (268–418) and the
retained-anchor check (630–676). The predecessor callback allocates and
accounts for branch-local work around `advance()` in
`FastBackwardSearch.cpp:1109–1168`.

### 3.1.10. Backward tracing for endpoint joins

**Problem.** Determine whether the trace can connect an input to a mapped
output, a retained branch or the end of a Forward path before searching through
another Crossbar.

**Solution.** `traceFromLanding()` passes the selected ingress, remaining STEP
depth and root budget directly to `fastBackwardSearch()`. Endpoint callbacks
test the current arrival and incoming JUMPs before the search extends the path
through an upstream Crossbar. For example, a Takeoff probe can recognize the
mapped output at the source of an incoming JUMP. A retained branch must match
the exact Tile and DST as in 3.1.5.

Reverse Landing uses the end of a Forward path as its anchor and returns only
the suffix from that anchor to the input. When screening nearby sink arrivals,
it first runs a Forward search to identify free sink DSTs to try. If these do
not yield a connection, it can examine other eligible entries. Screening is
optional, and the Forward and backward attempts share the root budget.

A caller that only needs to rule out a connection can use
`fastSearchCanReachStart()` instead. It returns false only after exhausting the
reverse component with complete topology. A true result can be inconclusive and
does not supply a route.

**Locations.** In `RouteAnchorJoins.cpp`, `routeBackwardToInput()` (1056–1067)
and `routeBackwardToAnchors()` (1541–1552) call `routeBackwardToTakeoff()`
(1072–1520). `traceFromLanding()` starts the traversal at
`RouteAnchorJoins.cpp:87–105`. `fastSearchToLandingAnchor()` calls
`reverseFastSearchToAnchor()` at `RouteAnchorJoins.cpp:769–770`. See
`RouteAnchorJoins.cpp:618–715` for Forward screening and reverse attempts.
`FastBackwardSearch.cpp:625, 759, 1104, 1229` invokes the endpoint callbacks.
`FastSearchDevice.cpp:142–212` implements `fastSearchCanReachStart()`.

### 3.1.11. What if the net already has routed fragments on the path Backward search tries?

**Problem.** Suppose the active fanout already uses `B → C`. Can Backward
search follow `C → B` while looking for a new driver placement?

**Solution.** Yes, if the hop is available in the search's temporary occupancy
view. `driverMoving()` looks up the active fanout's route. For eligible nodes
on that route, `project_existing_route()` clears the busy bits in a copy of
the Crossbar state if no other route owns them. The live leases stay in place.
Backward search can then rediscover `B → C`; it does not start at `B` or
automatically preserve the fragment.

**The same net is not enough.** If another route of that net also owns the
node, it stays busy. Ordinary Backward transit cannot cross a busy SRC or
continue through a busy non-anchor DST. Joining a retained anchor (§3.1.5)
and probing a blocked Takeoff are separate cases.

**Locations.** `RouteMoving.cpp:13393–13515, 14676–14696` builds and passes
the temporary view. `FastBackwardSearch.cpp:768–769, 847–877, 1030–1044, 1122–1127`
reads it and checks SRC and DST occupancy.

**Regression.** `fpga.backward_active_route_overlap`
(`src/tests/fpga/moving_fixed_cells.cpp:100–181`) forces the only path
through an already leased interior JUMP of the active fanout. The completed
route must contain that exact JUMP once, with both leases intact and no
preemption.
