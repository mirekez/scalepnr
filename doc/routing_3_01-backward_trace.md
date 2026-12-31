## 3.1. Backward tracing (test family 1) — to a fixed anchor or moving driver

Backward tracing starts at the destination and works towards the source.
For a mapped input, [Landing](routing_3_03-landing_route.md) supplies a
possible ingress and the path from that ingress to the input LOCAL.
The trace extends this path towards the source until it establishes a
complete connection.

At each DST, the trace checks whether an eligible retained route already
supplies the signal or whether **Takeoff** can connect the driver's output
LOCAL to the traced path. If further tracing is required and permitted,
it examines the incoming JUMPs of that DST.

For example, the signal travels from `A.DST` through `A.SRC` to `B.DST`.
Starting at `B.DST`, the trace follows the incoming JUMP back to `A.SRC`.
If it cannot complete the connection there, it looks for a predecessor
`A.DST` that can feed `A.SRC` through the Crossbar in A.

Each predecessor provides a possible continuation towards the source.
The trace tries these alternatives one at a time. If an attempt fails,
it returns to the previous choice and tries another alternative without
losing the path already established towards the destination.

The caller can inspect a complete connection while the traced path is
still available. The search ends when the caller accepts a connection,
all eligible alternatives have been exhausted, a search limit prevents
further attempts or the search is cancelled.

See [Fast search](routing_3_11-fast_search.md) for the shared traversal
and ordering rules.

### 3.1.1. When can Backward tracing stop?

**Problem.** Starting at the destination, how does the trace know when it has
found a complete connection? Does it need to reach the driver itself?

**Solution.** The trace follows the same backward traversal in all three cases.
What differs is how it connects the path it has found to the source:

1. **Retained route.** The signal already reaches part of an existing route.
   The trace can stop at an allowed point on that route and reuse the path
   from the driver to that point. Only the new branch needs routing.
2. **Fixed driver.** The driver's placement and mapped output are known.
   Takeoff must connect that output to the exact DST reached by the trace.
3. **Moving driver.** The driver's placement is still open. The trace
   must find a legal placement from which Takeoff can connect the output
   to the upstream SRC of an incoming JUMP.

In each case the caller must accept the connection. In case 1, the caller
identifies the possible attachment points before the search, but the search
can determine which one to use (see 3.1.5). In case 3, it is the driver's
placement, not just the attachment point, that the search must find.

**Locations.** `traceBackwardToTakeoff()` in `TraceRouteBackward.cpp:635–675`
configures the fixed and moving driver cases. Callers reusing a route set
`retained_anchors` before calling `run()` (see 3.1.5). In `FastBackwardSearch.cpp`,
`fastBackwardSearch()` tests these anchors (630–676), `tryForwardJoin()`
connects a fixed driver (267–419) and `follow()` probes moving driver
placements (847–956).

### 3.1.2. Starting points and search depth

**Problem.** Choose the starting ingress and decide how much depth each attempt
can use.

**Solution.** If the caller supplies a retained ingress, the trace starts
there. For another supplied ingress, the router temporarily reserves its
resources. Otherwise, Landing offers each eligible free ingress together
with its suffix to the input LOCAL. The trace keeps those resources
reserved while it tries to connect the ingress to the source.

The suffix consumes part of the current depth. If Takeoff is still needed,
at least one hop must remain after accounting for Landing.

With an external Landing and no supplied ingress or retained anchors,
the trace tries eligible Landings at the current route depth before increasing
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
After subtracting the Landing depth, pass both the current depth and
the maximum for this ingress to the backward search. If Takeoff runs
out of depth before that maximum, it can request another STEP even
when the backward path itself has no more branches to try. Regression
4.9 checks this with an external Landing alternative.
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

**Locations.** In `TraceRouteBackward.cpp`, `TraceRouteBackward::run()` (428–627)
determines the order and depth of search attempts. `IngressVisitor::operator()`
handles each ingress (259–422). `RouteLanding.cpp:527–580, 822–910`
implements `visitLeasedIngress()` and the `visitFreeLanding()` resolver.
`run()` requests free ingresses through `visitLanding()` with
`FreeLandingIngress` at `TraceRouteBackward.cpp:591–595`. The visitor
deducts the Landing depth before calling `fastBackwardSearch()` (317–339).
See `traceFixedConnection()` in `RouteDesign.cpp:2663–2688` for the moved-input
limit and `routeFanoutConnection()` in `RouteFanouts.cpp:1513–1533` for the
ingress check and branch ordering.

### 3.1.3. Checks at the current DST

**Problem.** Decide whether the route can end at the current `(Tile, DST)`,
whether another predecessor can still lead to the source or whether to stop
exploring this path.

**Solution.** The trace first checks for an exact retained anchor. A match
ends this branch even if the caller rejects the candidate. The trace does
not continue through the matched anchor.

For a fixed driver, the trace checks whether the remaining depth permits
a connection and whether the current DST is in the driver's completion
window (§3.1.3.1). Inside the window, Takeoff must complete the route at
this DST. Outside it, the trace can still look for predecessors.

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

#### 3.1.3.1. Completing the route through Takeoff

**Problem.** The trace has found a path from `B.DST` to the input LOCAL.
Even if `B` is the driver's Tile, the mapped output may not be able to
drive `B.DST`. When should the trace ask Takeoff to supply the missing
prefix rather than extend the suffix to another predecessor?

**Solution.** For a fixed driver, the completion window extends five Tiles
from the driver's Tile on each axis (`|Δx| ≤ 5` and `|Δy| ≤ 5`). Inside
this window, the trace keeps its suffix and asks whether the driver's
mapped output can reach its exact upstream end.

```text
Driver output LOCAL ───────── B.DST ───────────── input LOCAL
                     Takeoff         traced suffix
```

The mapped output can drive only certain departures. Extending the
suffix towards the driver can lead to predecessors that none of those
departures can reach. Near the driver, Takeoff instead establishes
whether a legal departure can supply the signal at `B.DST`. Reaching
a different DST in `B` would leave the suffix disconnected.

The window measures proximity. It neither guarantees a connection nor
grants five more hops. If the DST passes the initial connectivity check,
Takeoff tries to reach it within the remaining depth. On acceptance, the
new prefix and the traced suffix form the complete route. If the check
fails or no candidate is accepted, this branch ends. The trace does
not look for another predecessor at this arrival. With work remaining,
it can backtrack to an earlier choice and try another suffix.

Outside the window, an incoming JUMP from the driver's Tile can still
provide a direct Takeoff. If that attempt fails, the trace can explore
predecessors at the same arrival while work remains.

**Locations.** `ROUTE_DIRECTION_SWITCH_DISTANCE` in `src/fpga/Wire.h:24` sets the
window; `withinSearchWindow()` in `FastSearch.cpp:370–374` checks both
axes. In `FastBackwardSearch.cpp`, `nearFixedDriver()` (256–263) and
`mayFeedTakeoffAnchor()` (65) screen nearby arrivals. `fastBackwardSearch()`
handles nearby completion (677–730) and the direct opportunity outside
the window (879–893). `tryForwardJoin()` (267–419) implements Takeoff
using a bounded Forward search from the mapped output to the exact DST.

### 3.1.4. Following incoming JUMPs

**Problem.** Given an arrival such as `B.DST`, find the upstream SRCs that can
drive it through a JUMP.

**Solution.** The trace considers the incoming JUMPs of this exact DST
in heading order. For example, the JUMP `A.SRC → B.DST` identifies
`A.SRC` as a possible upstream source. If Takeoff can supply the signal
there, the trace need not find another predecessor inside A.

Otherwise, the trace first considers incoming sources reachable through
direct Crossbar paths, then revisits the sources for bridged paths if
necessary. These are two ways to reach an SRC inside its Tile, not two
kinds of JUMP.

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
both `A` and `B` are usable branch points. The caller supplies both as
eligible anchors. If the trace from the new destination reaches `B` and the
caller accepts the connection, the route reuses `Driver → A → B`. The trace
returns only the new suffix from `B` to the destination. It does not need to
continue to `A` or find a placement for the driver.

**Before the search**, the caller can collect branch arrivals from the
connected prefixes of routes with the same physical source, including
sibling nets. It excludes invalid, busy unrouted and duplicate points
and pairs each remaining `(Tile, DST)` with its reusable prefix. For a
retained fanout return, the caller can instead require one exact anchor.

**During the search**, a different DST in the same Tile does not match. On
an exact match, the trace builds the suffix in signal order. The retained
prefix already owns the matched DST, so the suffix must not claim it again.
The caller can check the candidate while the temporary path leases are still
active. Rejection ends this branch at the anchor. The search refreshes its
projected occupancy before returning, so other branches can still be tried
with the updated occupancy.

**Locations.** `traceMovingConnectionImpl()` collects anchors using
`movingConnectedPrefixSize()` and `movingBranchAnchorDst()` in
`RouteMoving.cpp:2160–2207`. See `claim_landing()` in `RouteMoving.cpp:3259–3325`
and the retained-candidate callbacks in `RouteMoving.cpp:3497–3517, 3590–3617`.
`traceFixedConnection()` supplies the single-anchor example in
`RouteDesign.cpp:2646–2662`. `planReconnections()` in
`RoutePreemption.cpp:5907–5931` passes all eligible arrivals, using the nearest
connected DST only as a guide. `fastBackwardSearch()` in
`FastBackwardSearch.cpp:630–676` checks `retained_anchors`, calls
`accept_retained_candidate` when supplied and records `anchor_id` and
`completed_from_anchor` on success.

### 3.1.6. Finding predecessor DSTs in the Crossbar

**Problem.** If the trace cannot finish at `A.SRC`, find a DST in A that can
feed this SRC through a usable Crossbar path.

**Solution.** A direct path connects `A.DST` to `A.SRC` without an
intermediate node. A bridged path passes through LOCAL or JOINT nodes.
When tracing towards a remote retained anchor, the trace can try a
preferred direct DST first and skip it during the ordinary traversal.

Each candidate must supply both the predecessor DST and any bridge
needed to reach the SRC. If the endpoint also allows dedicated LOCAL
links, the trace checks them separately under the same reservations
and work allowance.

**Locations.** In `FastBackwardSearch.cpp`, `follow()` starts at line 756,
`visit_predecessor()` at line 1005 and the preferred, ordinary and dedicated
LOCAL paths are dispatched at lines 1171–1221. See `visitBackwardTransit()`
in `FastSearch.cpp:268–297` and `localBackwardSearch()` in
`LocalSearch.cpp:1801–1815`. The latter dispatches `BackwardRelays` to
`followToDst()` and `TakeoffViaLocal` to `followViaLocal()` in
`LocalSearch.cpp:1095–1234, 1350–1448`, respectively.

### 3.1.7. Trying a predecessor and backtracking

**Problem.** Having found a predecessor DST that can feed the current SRC,
how can the trace try this alternative without losing the existing path
to the destination if the attempt fails?

**Solution.** Suppose the trace has already established a path from
`B.DST` to the destination. One possible continuation is:

```text
A.DST → A.SRC → B.DST → … → destination
```

The trace temporarily reserves the resources needed to extend the path
back to `A.DST`. It then tries to connect the source to `A.DST` within
the remaining depth and work allowance.

When the attempt ends, the trace releases the temporary reservations
for this continuation. If no connection was accepted, the original path
from `B.DST` to the destination is still available. While work remains,
the trace can try another predecessor, another Crossbar path or another
incoming JUMP.

**Locations.** In `FastBackwardSearch.cpp:1005–1169`,
`TraceRouteBackward::fastBackwardSearch()` defines `visit_predecessor()`.
Its `advance()` callback makes the recursive call and `follow_bridge()` chains
the temporary leases (`FastBackwardSearch.cpp:1122–1158`).

### 3.1.8. Takeoff: supplying the missing prefix

**Problem.** The trace has already found a path to the input LOCAL.
What must Takeoff establish to connect the driver to that path, and
how much of the remaining route depth may it use?

**Solution.** For a fixed driver, Takeoff must connect the mapped output
LOCAL to the exact DST at the upstream end of the traced path.

```text
Driver output LOCAL ───────── B.DST ───────── input LOCAL
                     missing prefix   existing suffix
```

Takeoff first looks for a free connection. For a nearby driver, it can
also consider preemption when the caller permits it. For a remote
driver, only a direct, one-JUMP connection is eligible. See §3.1.3.1
for when the trace requests Takeoff and what happens if it fails.

For a moving driver, the trace must also find a legal placement whose
output can drive the SRC of the incoming JUMP. The caller must accept
both the placement and its connection.

Takeoff may use only the depth left in the current STEP after accounting
for the traced path and Landing. Its work counts against the same search
allowance. The caller can inspect the complete connection while the
traced suffix is still reserved.

**Locations.** In `FastBackwardSearch.cpp:267–419`, `tryForwardJoin()`
calls `visitTakeoff()` with `TakeoffNearby` or `TakeoffDirect` (349–355).
`RouteAnchorJoins.cpp:805–1058` implements the free, direct and nearby
joins. The moving placement probe in `follow()` uses `TakeoffPlacement`
(`FastBackwardSearch.cpp:913`); `tryBlockedTakeoff()` uses
`TakeoffBlockedPlacement` (223). See `acceptReachedDriver()` (134–154)
for acceptance, [Takeoff](routing_3_04-takeoff_route.md) for the request
contracts and [Fast search](routing_3_11-fast_search.md) for ordering
and pruning.

### 3.1.9. Search completion and failure

**Problem.** Return the accepted connection in signal order and tell the caller
what was routed, how much work was used and why further attempts stopped.

**Solution.** The caller receives the route in signal order, from the
source towards the input. For a driver connection, the result identifies
the source Tile and SRC and includes Takeoff before the traced suffix
when needed. For a retained connection, the result identifies the
existing prefix and returns only the new suffix.

The caller can inspect the candidate before the search unwinds. Rejection
discards the candidate but need not end the whole search. Acceptance
preserves the assembled route when the temporary path is released.
Stopping the search does not by itself indicate acceptance.

A depth cutoff can justify a deeper STEP while work remains. When searching
toward a remote retained anchor, the search can limit one branch's work to
reserve some for sibling predecessors. Exhausting that branch's allowance does
not prevent the parent from trying another predecessor. Cancellation or
exhaustion of the shared root allowance stops further attempts.

The result reports how much work the trace used and whether it reached
a work limit. On failure, the trace can save a longer attempted suffix
and its upstream end for diagnosis. These fragments hold no leases and
do not form an accepted route.

**Locations.** `writeSuffix()` in `TraceRouteBackward.h:138–144` reverses
the collected fragments and appends the ingress suffix. `BackwardTakeoffRoute`
records `success`, `fragments`, `completed_from_anchor`, `anchor_id`,
`expansions_used` and `expansion_limit_reached`. See `retain_failure()`
and `TraceRouteBackward::run()` in `TraceRouteBackward.cpp:215–228, 428–627`
for `diagnostic_fragments`, `failure_tile` and `failure_dst`.
In `FastBackwardSearch.cpp`, see
`acceptReachedDriver()` (134–154), `tryForwardJoin()` (267–419) and the
retained-anchor check (630–676). The predecessor callback allocates and
accounts for branch-local work around `advance()` in
`FastBackwardSearch.cpp:1109–1168`.

### 3.1.10. Landing: supplying the missing suffix

**Problem.** The caller already has a path from the driver to a specified
anchor. How can it complete the connection to the mapped input LOCAL
without routing the existing prefix again?

**Solution.** [Landing](routing_3_03-landing_route.md) must connect the
exact end of the existing prefix to the input LOCAL.

```text
Driver output LOCAL ───────── B.DST ───────── input LOCAL
                     existing prefix  missing suffix
```

For example, suppose the prefix ends at `B.DST`. Landing can find a
usable ingress to the input LOCAL, but that ingress alone does not
complete the route. It must also establish a path from `B.DST` to the
ingress. A path from another DST in B would leave a gap between the
prefix and the suffix.

The caller keeps its prefix and needs only the new suffix. If several
retained anchors are eligible instead of one specified anchor, the
choice of attachment point follows §3.1.5.

**Locations.** In `RouteAnchorJoins.cpp`, `proveExactLanding()` (757–803)
calls `reverseFastSearchToAnchor()` (284) for a specified anchor.
`traceFromLanding()` (109–127) passes the selected ingress, remaining
depth and shared work allowance to `fastBackwardSearch()`. For retained
anchors, `matchRetainedLanding()` (1538–1546) calls
`routeBackwardToTakeoff()` (1091). See §§3.3.9–3.3.11 of
[Landing](routing_3_03-landing_route.md) for arrival screening, exact
joins and retained anchors.

### 3.1.11. What if the net already has routed fragments on the path Backward search tries?

**Problem.** Suppose the active fanout already uses `B → C`. Can Backward
search follow `C → B` while looking for a new driver placement?

**Solution.** Yes, if the hop is available in the search's temporary occupancy
view. During driver relocation, the caller makes eligible nodes of the
active fanout available in that view only if no other route owns them.
The live leases stay in place. Backward tracing can then rediscover
`B → C`; it does not start at `B` or automatically preserve the fragment.

**The same net is not enough.** If another route of that net also owns the
node, it stays busy. Ordinary Backward transit cannot cross a busy SRC or
continue through a busy non-anchor DST. Joining a retained anchor (§3.1.5)
and probing a blocked Takeoff are separate cases.

**Locations.** `driverMoving()` uses `project_existing_route()` to build
and pass the temporary view in `RouteMoving.cpp:13401–13523, 14684–14704`.
`FastBackwardSearch.cpp:768–769, 847–877, 1030–1044, 1122–1127`
reads it and checks SRC and DST occupancy.

**Regression.** `fpga.backward_active_route_overlap`
(`src/tests/fpga/moving_fixed_cells.cpp:100–181`) forces the only path
through an already leased interior JUMP of the active fanout. The completed
route must contain that exact JUMP once, with both leases intact and no
preemption.
