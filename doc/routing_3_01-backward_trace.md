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
| Check a preferred predecessor and then search the upstream Crossbar | `searchBackwardCrossbar()` |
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

**Locations.** `traceBackwardToTakeoff()` `TraceRouteBackward.cpp:1776–1815`
configures the search.
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1569–1586,1630–1767`
prepares and starts it.
`TraceRouteBackward::traceBackwardPath()` `TraceRouteBackward.cpp:739–1396` follows
incoming connections at `TraceRouteBackward.cpp:927–1023,1130–1396`, checks
retained anchors at `TraceRouteBackward.cpp:804–850`, tries fixed-driver joins
at `TraceRouteBackward.cpp:873–904,1051–1065` and tests moving placements and
Takeoffs at `TraceRouteBackward.cpp:1025–1049,1073–1128`.
`RouteDesign::driverMoving()` `RouteMoving.cpp:14482` and
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6812` call
`traceBackwardToTakeoff()` to connect to a driver.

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

**Locations.** `hasExternalLanding()` `TraceRouteBackward.cpp:45–86`.
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1584–1592,1630–1767` calls
`visitLeasedIngress()` `TraceRouteBackward.cpp:1713` and
`visitBackwardTerminals()` `TraceRouteBackward.cpp:1725`.
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1401–1562` calls
`TraceRouteBackward::traceBackwardPath()` `TraceRouteBackward.cpp:1468`,
`searchPlacementByStep()` `TraceRouteBackward.cpp:1507` and
`iterativeFastSearch()` `TraceRouteBackward.cpp:1535`. Definitions:
`RouteEndpoints::visitLeasedIngress()` `RouteLanding.cpp`;
`RouteEndpoints::visitBackwardTerminals()` `RouteLanding.cpp`;
`searchPlacementByStep()` `TraceRouteCommon.h:45–67`;
`iterativeFastSearch()` `FastSearch.cpp:739`.
`traceFixedConnection()` configures the initial search in
`try_free_landing()` `RouteDesign.cpp:2615–2678` and calls
`TraceRouteBackward::run()` at `RouteDesign.cpp:2668,2745`.
`RouteDesign::routeFanoutConnection()` prepares the reverse index and
calls `visitBackwardTerminals()` at `RouteFanouts.cpp:1504,1511`.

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
`TraceRouteForward::traceForwardPath()` tries direct SRCs before paths through
JOINTs and LOCALs. For an occupied Takeoff the caller first checks whether
preemption can free the first JUMP. If it can, the forward trace continues
from that JUMP's DST with the remaining STEP depth. When a typed LOCAL or
JOINT edge follows, the first JUMP owns the DST. The continuation must
leave its own `owns_from` clear to avoid leasing that DST twice.
The temporary leases
stay on the stack until the caller accepts or rejects the route.
If the join fails, backtrack from the original DST. Stack, Tile visit and depth limits can also end a branch.
Cancellation or exhaustion of the search budget stops the entire search.

**Locations.** `TraceRouteBackward::traceBackwardPath()`
`TraceRouteBackward.cpp:739–795` checks stack space, Tile visits and work
limits. It checks retained anchors at `TraceRouteBackward.cpp:804–850`,
driver distance at `TraceRouteBackward.cpp:852–871`, the direction switch
at `TraceRouteBackward.cpp:873–904` and reverse depth at
`TraceRouteBackward.cpp:906–919`. It tries a direct fixed-driver join at
`TraceRouteBackward.cpp:1051–1065` and probes moving drivers at
`TraceRouteBackward.cpp:1025–1049,1073–1128`.
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1539–1562` handles
the result of the pass.
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1584–1639` initializes the
distance walk and defines `within_driver_hops()`
`TraceRouteBackward.cpp:1601–1626`. `TraceRouteBackward::traceBackwardPath()`
`TraceRouteBackward.cpp:854–870` applies the bound.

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

**Locations.** `TraceRouteBackward.cpp` defines `incomingJumps()`,
`TraceRouteBackward::traceBackwardPath()` and its `follow()` callback.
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

**Locations.** `TraceRouteBackward::traceBackwardPath()`
`TraceRouteBackward.cpp:804–850` matches the anchor, builds the suffix,
checks acceptance and returns the anchor ID. `traceMovingConnectionImpl()`
`RouteMoving.cpp:2079` supplies the anchors and acceptance callback at
`RouteMoving.cpp:3452–3479`. The callback calls `claim_landing()`
`RouteMoving.cpp:3218` at `RouteMoving.cpp:3469`.
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6311` runs
the backward search and attaches the suffix at
`RoutePreemption.cpp:6736–6755`.

### 3.1.6. Reverse transit inside the upstream Crossbar

**Problem.** Find an available path from a predecessor DST to the selected SRC.

**Solution.** For an eligible SRC, `follow()` calls
`searchBackwardCrossbar()`. A direct retained predecessor may be preferred.
`visitBackwardTransit()` tries direct DSTs in angle order first. For each
indirect DST in angle order, it calls `visitBridgedDestination()` with the
remaining STEP depth. That search follows the Crossbar arcs backwards
and calls `visit_predecessor(dst, path)` while the path is still available.
A rejected DST is consumed for this pass.
An occupied retained DST can be a valid endpoint.

**Locations.** `FastSearch.cpp` orders DSTs. `LocalSearch.cpp` implements
`visitBridgedDestination()` inside one Crossbar. `FastSearchDevice.cpp` checks
the preferred DST and implements `markJointDstDeadend()`. Its proof follows
dedicated LOCAL links back to their sources before marking a JOINT.
`TraceRouteBackward.cpp` defines the callbacks
that test placement, apply path leases and enter the next Tile.

### 3.1.7. Backward routing between anchors

**Problem.** Find a route between the given anchors by tracing backward
from the destination anchor to the source anchor.

**Solution.** Each reached DST starts one blocking search within the
current STEP. The following calls remain active during the next Tile search.

```text
TraceRouteBackward::traceBackwardPath(arrival DST)
  visitIncomingJumpsByAngle(incoming JUMPs)
    follow(upstream SRC, transit)
      searchBackwardCrossbar(upstream Crossbar)
        visitBackwardTransit()
          visitDestinationsByAngle(direct DSTs)
            visitRankedDstRow()
              visit_predecessor(DST, nullptr)
          visitRankedDstRow(indirect DSTs)
            visitBridgedDestination()
              visit_predecessor(DST, path)

visit_predecessor(DST, path)
  advance()
    TraceRouteBackward::traceBackwardPath(predecessor DST)
```

The predecessor callback leases the SRC, DST and intermediate nodes.
On return it restores the previous path and releases those leases.
A refusal allows the parent search to continue with the next eligible choice.
Remote retained searches can prefer one direct predecessor and reserve work
for alternatives. Outside retained search, backward trace marks a DST as a
dead end only after an uninterrupted failure with at least one resolved
usable source Tile and no unmarked eligible DST on any such Tile.

**Locations.** `visit_predecessor()` `TraceRouteBackward.cpp:1234–1340` manages
the temporary path and leases. `advance()` `TraceRouteBackward.cpp:1290–1307`
calls `TraceRouteBackward::traceBackwardPath()` recursively at
`TraceRouteBackward.cpp:1297–1306`. `follow_bridge()`
`TraceRouteBackward.cpp:1310–1323` leases the bridge nodes.
`preferredRetainedPredecessor()` `TraceRouteBackward.cpp:1346` selects the
preferred candidate. `markDeadend()` `TraceRouteBackward.cpp:210–232` is called
at `TraceRouteBackward.cpp:1393`; `isDeadend()` `TraceRouteBackward.cpp:189–202`
checks the destination exception.

### 3.1.8. Direction switch and Forward Takeoff

**Problem.** Connect a mapped driver to the exact `(Tile, DST)` reached by
Backward tracing.

**Solution.** Within the direction-switch window, start Forward search at the
driver's output LOCALs and target the current arrival. Outside the window, a
resolved driver SRC permits only a direct free JUMP. Nearby search tries free
resources before eligible occupied resources. An occupied final SRC requires a
paired Landing release or an eligible driver Takeoff. Join the resulting prefix
to the reversed Backward fragments and the Landing.

**Locations.**
`TraceRouteBackward::traceBackwardPath()` `TraceRouteBackward.cpp:873–904,1055`;
`tryForwardJoin()` `TraceRouteBackward.cpp:524–631`, including
`search_from_driver()` `TraceRouteBackward.cpp:524–578` and
`finish_prefix()` `TraceRouteBackward.cpp:539–554`.
`fastSearchToDirectTakeoffAnchor()` `RouteAnchorJoins.cpp`;
`fastSearchToTakeoffAnchor()` `RouteAnchorJoins.cpp`;
`searchFreeTakeoffAnchor()` `RouteAnchorJoins.cpp` calls
`TraceRouteForward::run()` `RouteAnchorJoins.cpp`.

#### 3.1.8.1. Short Takeoff paths

**Problem.** Find a free Takeoff to the target DST in one or two JUMPs.

**Solution.** Try each available mapped output LOCAL. Reject physical ingress
outside the overshoot bounds. A remote direct join allows one JUMP. A nearby
join can probe up to two JUMPs before deeper search if the remaining depth and
join conditions permit.

**Locations.**
`TraceRouteBackward::traceBackwardPath()` `TraceRouteBackward.cpp:877–894,1055`;
`tryForwardJoin()` `TraceRouteBackward.cpp:561–566`;
`searchFreeTakeoffAnchor()` `RouteAnchorJoins.cpp`;
`fastSearchToDirectTakeoffAnchor()` `RouteAnchorJoins.cpp`;
`fastSearchToTakeoffAnchor()` `RouteAnchorJoins.cpp`.
`TraceRouteForward::run()` `TraceRouteForward.cpp:283–410` schedules short and
deeper passes.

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

**Locations.** `tryForwardJoin()` `TraceRouteBackward.cpp:561–571` passes the
depth limit and charges work.
`fastSearchToTakeoffAnchor()` `RouteAnchorJoins.cpp`;
`searchFreeTakeoffAnchor()` `RouteAnchorJoins.cpp`.
`TraceRouteForward::run()` `TraceRouteForward.cpp:283–410` applies depth limits,
calls `fastSearchCanReachStart()` `TraceRouteForward.cpp:342` when eligible and
schedules distance guidance and intermediate probes.
`fixed_trace_budget` `TraceRouteCommon.h:73`.

#### 3.1.8.3. Takeoff work allowances

**Problem.** Limit the work spent on alternative Takeoff paths to the same
arrival.

**Solution.** Each approach gets at most one hop's allowance, capped by
remaining Backward work, shared Takeoff work and the join limit. With one mapped
driver Crossbar, alternate LOCAL and JOINT paths from the same SRC to the same
arrival DST share this allowance. Free and occupied approaches have separate
counters. A move holding both endpoints shares Takeoff work across Landings and
reserves work for eligible occupied attempts.

**Locations.** `tryForwardJoin()` `TraceRouteBackward.cpp:524–536,567–587`;
`TraceRouteBackward::traceBackwardPath()` `TraceRouteBackward.cpp:875–894,1166–1198`.
`RouteDesign::driverMoving()` `RouteMoving.cpp:13063–13065` initializes the held
Takeoff allowance, checks cancellation at `RouteMoving.cpp:13196`, selects the
allowance at `RouteMoving.cpp:14417–14497` and reserves occupied work at
`RouteMoving.cpp:14567–14568`.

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

**Locations.** `acceptReachedDriver()` `TraceRouteBackward.cpp:349–368`;
`tryForwardJoin()` `TraceRouteBackward.cpp:537–578,589–628`;
`TraceRouteBackward::traceBackwardPath()`
`TraceRouteBackward.cpp:739–850,896–919,1234–1340,1371–1396`;
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1539–1562`;
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1713–1767`;
`traceBackwardToTakeoff()` `TraceRouteBackward.cpp:1776–1815`.

### 3.1.10. Other backward search functions

**Problem.** Construct a route to an anchor, complete a Forward path or check
connectivity without constructing a route.

**Solution.** The endpoint routing functions trace to a specified input or
anchor. Reverse Landing builds only the suffix from a Forward anchor to the
input. Reverse Landing and Takeoff use the same blocking JUMP
and Crossbar searches. `traceFromLanding()` gives the selected ingress, remaining
STEP depth and root budget to `TraceRouteBackward::traceBackwardPath()`.
The trace calls the endpoint callbacks while the proposed path is still
leased. A Takeoff probe can accept the mapped output. A retained branch
must match the exact Tile and DST. If an occupied DST matches, the prefix
continues to own that DST and only the new suffix is returned.

The trace uses `searchBackwardCrossbar()` for direct and bridged transit.
`visitTakeoffPathsViaLocal()` handles additional paths through a LOCAL
under the same depth limit. A LOCAL with no incoming Crossbar arc cannot
extend a backward transit path. The separate reachability check only tests
connectivity and returns no path.

**Locations.** `reverseFastSearchToAnchor()` `RouteAnchorJoins.cpp`;
`fastSearchCanReachStart()` `FastSearchDevice.cpp`;
`routeBackwardToInput()` `RouteAnchorJoins.cpp`;
`routeBackwardToTakeoff()` `RouteAnchorJoins.cpp`;
`routeBackwardToAnchor()` `RouteAnchorJoins.cpp`;
`routeBackwardToAnchors()` `RouteAnchorJoins.cpp`.

#### 3.1.10.1. Backward routing to an input or anchor

**Problem.** Connect an input to one of the permitted nodes on a retained route.

**Solution.** `routeBackwardToAnchor()` passes a single anchor to
`routeBackwardToAnchors()`. The latter passes the allowed anchor set to
`routeBackwardToTakeoff()`, which follows predecessors within the resource and
depth limits. `routeBackwardToInput()` calls the same Takeoff search for an
input.

**Locations.** `routeBackwardToInput()` `RouteAnchorJoins.cpp` calls
`routeBackwardToTakeoff()` `RouteAnchorJoins.cpp`, defined at
`RouteAnchorJoins.cpp`.
`routeBackwardToAnchor()` `RouteAnchorJoins.cpp` calls
`routeBackwardToAnchors()` `RouteAnchorJoins.cpp`, defined at
`RouteAnchorJoins.cpp`. The latter calls
`routeBackwardToTakeoff()` `RouteAnchorJoins.cpp`.
`traceMovingConnectionImpl()` `RouteMoving.cpp:3880` calls
`routeBackwardToAnchors()` `RouteMoving.cpp:3880`;
`RouteDesign::tryCompleteMovingSourcePrefix()` `RouteMoving.cpp:11323` calls
`routeBackwardToAnchors()` `RouteMoving.cpp:11323`.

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

**Locations.** `fastSearchToLandingAnchor()` `RouteAnchorJoins.cpp`
prepares the reverse index and calls
`reverseFastSearchToAnchor()` `RouteAnchorJoins.cpp`, defined at
`RouteAnchorJoins.cpp`. `traceFixedConnection()` `RouteDesign.cpp:2527`
calls `fastSearchToLandingAnchor()` `RouteDesign.cpp:2527`;
`traceMovingConnectionImpl()` `RouteMoving.cpp:2434` calls
`fastSearchToLandingAnchor()` `RouteMoving.cpp:2434`.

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

**Locations.** `searchBackwardComponent()` in
`FastSearchDevice.cpp`.
`fastSearchCanReachStart()` `FastSearchDevice.cpp`. Callers:
`TraceRouteForward::run()` `TraceRouteForward.cpp:342`;
`RouteDesign::routeFanoutConnection()` `RouteFanouts.cpp:1670`;
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6719,6773`.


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
