## 3.1. Backward tracing (test family 1) — to a fixed anchor or moving driver

Backward tracing builds a route from the destination toward the source. It
follows JUMPs from DST to SRC and Crossbar connections from SRC to their
predecessors. The Landing connects the destination ingress to the input LOCAL.
The Takeoff connects the driver's output LOCAL to the route. An anchor is an
existing routing node at which the search can stop.

### 3.1.1. Purpose and search modes

**Problem.** Build a possible route backward from the destination to the source
or an existing route anchor.

**Solution.** Start at the input pin or a supplied ingress. For a JUMP from
`A.SRC` to `B.DST`, look up `A.SRC` from `B.DST`, then find which nodes in Tile
A's Crossbar can feed that SRC. Repeat until the path joins the driver's output
LOCAL or reaches an allowed `(Tile, DST)` anchor. At a dead end, backtrack and
try another predecessor. In moving-driver mode, the search can also search for a
new legal placement with a usable Takeoff in a proposed angle direction.

**Locations.** `traceBackwardToTakeoff()` `TraceRouteBackward.cpp:1748–1787`
configures the search.
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1520–1537,1602–1739`
prepares and starts it.
`TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:732–1347` follows
incoming connections at `TraceRouteBackward.cpp:910–1007,1114–1347`, checks
retained anchors at `TraceRouteBackward.cpp:787–833`, tries fixed-driver joins
at `TraceRouteBackward.cpp:856–887,1035–1049` and tests moving placements and
Takeoffs at `TraceRouteBackward.cpp:1009–1033,1057–1112`.
`RouteDesign::driverMoving()` `RouteMoving.cpp:14503` and
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6811` call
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
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1535–1543,1602–1739` calls
`visitLeasedIngress()` `TraceRouteBackward.cpp:1685` and
`visitBackwardTerminals()` `TraceRouteBackward.cpp:1697`.
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1352–1513` calls
`TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:1419`,
`searchPlacementByStep()` `TraceRouteBackward.cpp:1458` and
`iterativeFastSearch()` `TraceRouteBackward.cpp:1486`. Definitions:
`RouteEndpoints::visitLeasedIngress()` `FastSearchEndpoints.cpp:3426`;
`RouteEndpoints::visitBackwardTerminals()` `FastSearchEndpoints.cpp:3734`;
`searchPlacementByStep()` `TraceRouteCommon.h:45–67`;
`iterativeFastSearch()` `FastSearch.cpp:498`.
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
For a fixed driver with an external Landing, prune the branch if the minimum
number of Tile transitions exceeds the remaining hops. A breadth-first walk from
the driver Tiles computes this bound on demand. It counts JUMPs and LOCAL links
between Tiles, ignoring internal Crossbar costs. If the walk runs out of work
before establishing the bound, keep the candidate. Near a fixed driver, try a
Forward join instead of following more incoming JUMPs from this DST. If the join
fails, backtrack. Stack, Tile visit and depth limits can also end a branch.
Cancellation or exhaustion of the search budget stops the entire search.

**Locations.** `TraceRouteBackward::fastSearch()`
`TraceRouteBackward.cpp:732–786` checks stack space, Tile visits and work
limits. It checks retained anchors at `TraceRouteBackward.cpp:787–833`,
driver distance at `TraceRouteBackward.cpp:835–854`, the direction switch
at `TraceRouteBackward.cpp:856–887` and reverse depth at
`TraceRouteBackward.cpp:889–902`. It tries a direct fixed-driver join at
`TraceRouteBackward.cpp:1035–1049` and probes moving drivers at
`TraceRouteBackward.cpp:1009–1033,1057–1112`.
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1490–1513` handles
the result of the pass.
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1535–1611` initializes the
distance walk and defines `within_driver_hops()`
`TraceRouteBackward.cpp:1552–1598`. `TraceRouteBackward::fastSearch()`
`TraceRouteBackward.cpp:837–853` applies the bound.

### 3.1.4. Incoming JUMP selection inside CB

**Problem.** Find which upstream SRCs can reach the current DST through a
physical JUMP and determine the order in which to try them.

**Solution.** For each transit pass, `TraceRouteBackward::fastSearch()` creates
a cursor over the incoming JUMPs of the current DST. The non-recursive
`pnr::fastSearch()` orders the candidates by angle toward the source hint and
returns one upstream SRC per call, advancing the cursor. Backward trace checks
each SRC against the held corridor, overshoot and placement bounds, and Tile
visit limits. If a candidate fails these checks, backward trace requests the
next SRC.

**Locations.** `resolveBackwardSources()` `FastSearchEndpoints.cpp:1866`
resolves incoming sources. `incomingCursor()` `TraceRouteBackward.cpp:163–173`
creates the cursor. `orderBackwardIncoming()` `FastSearch.cpp:326–351` ranks the
candidates. `pnr::fastSearch()` `FastSearch.cpp:356–397` returns the next SRC.
In `TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:732`, `follow()`
`TraceRouteBackward.cpp:910` creates the cursor at `TraceRouteBackward.cpp:912`,
requests an SRC at `TraceRouteBackward.cpp:916` and filters it at
`TraceRouteBackward.cpp:923–1033`. `tryBlockedTakeoff()`
`TraceRouteBackward.cpp:407–430` uses the same enumerator at
`TraceRouteBackward.cpp:408,410` when no SRC is supplied.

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

**Locations.** `TraceRouteBackward::fastSearch()`
`TraceRouteBackward.cpp:787–833` matches the anchor, builds the suffix,
checks acceptance and returns the anchor ID. `traceMovingConnectionImpl()`
`RouteMoving.cpp:2076` supplies the anchors and acceptance callback at
`RouteMoving.cpp:3449–3476`. The callback calls `claim_landing()`
`RouteMoving.cpp:3215` at `RouteMoving.cpp:3466`.
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6310` runs
the backward search and attaches the suffix at
`RoutePreemption.cpp:6735–6754`.

### 3.1.6. Reverse Crossbar transit outside CB

**Problem.** Find an available path inside the upstream Tile's Crossbar from a
predecessor DST to the selected SRC.

**Solution.** Backward trace uses the reverse Crossbar masks to identify DSTs
that can feed the selected SRC. It tries direct DST-to-SRC connections for all
incoming SRCs before trying paths through available LOCALs or JOINTs. A retained
DST may already be occupied. Backward trace checks each blocked DST once per SRC
but allows alternate JOINT chains to a DST from which the search continued. At
the depth limit, a bridge to a free transit DST requests a deeper pass without
excluding other endpoint checks.

**Locations.** `reverseMasks()` `TraceRouteBackward.cpp:174–188` retrieves the
reverse Crossbar masks. `backwardDirections()` `TraceRouteBackward.cpp:155–158`
supplies direction masks. `follow()` `TraceRouteBackward.cpp:1114–1145`
determines which nodes are available. `visit_predecessor()`
`TraceRouteBackward.cpp:1150–1195` checks DSTs and depth.
`visitBackwardTransit()` `FastSearch.cpp:433–446` enumerates internal paths at
`TraceRouteBackward.cpp:1314–1319`. `markJointDstDeadend()`
`LocalSearch.cpp:1667` records unusable JOINTs at `TraceRouteBackward.cpp:1330`.
The calls to `follow()` `TraceRouteBackward.cpp:1340–1341` order the direct and
bridged passes.

### 3.1.7. Backward routing between anchors

**Problem.** Find a route between the given anchors by tracing backward
from the destination anchor to the source anchor.

**Solution.** `TraceRouteBackward::fastSearch()` is the main function that
performs backward routing. At each DST, it iterates over the possible
predecessors found through incoming JUMP selection (3.1.4) and reverse
Crossbar transit (3.1.6). For each predecessor, it leases the SRC, DST and
any bridge nodes, appends the corresponding route fragment and recursively
calls itself from the predecessor DST. Each recursive call has its own
incoming JUMP cursor. On return, the caller restores the previous path
and releases the leases. If the attempt fails, it tries the next
predecessor. The search continues until it reaches the source anchor,
exhausts the alternatives or meets a stopping condition (3.1.3).
Remote retained searches can prefer one direct predecessor and reserve work
for alternatives. Outside retained search, backward trace marks a DST as a
dead end only after an uninterrupted failure with at least one resolved
usable source Tile and no unmarked eligible DST on any such Tile.

**Locations.** `visit_predecessor()` `TraceRouteBackward.cpp:1197–1296` manages
the temporary path and leases. `advance()` `TraceRouteBackward.cpp:1246–1263`
calls `TraceRouteBackward::fastSearch()` recursively at
`TraceRouteBackward.cpp:1253–1262`. `follow_bridge()`
`TraceRouteBackward.cpp:1266–1279` leases the bridge nodes.
`preferredRetainedPredecessor()` `TraceRouteBackward.cpp:1302` selects the
preferred candidate. `markDeadend()` `TraceRouteBackward.cpp:209–234` is called
at `TraceRouteBackward.cpp:1344`; `isDeadend()` `TraceRouteBackward.cpp:189–203`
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
`TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:856–887,1039`;
`tryForwardJoin()` `TraceRouteBackward.cpp:523–630`, including
`search_from_driver()` `TraceRouteBackward.cpp:523–577` and
`finish_prefix()` `TraceRouteBackward.cpp:538–553`.
`fastSearchToDirectTakeoffAnchor()` `FastSearchEndpoints.cpp:2014–2022`;
`fastSearchToTakeoffAnchor()` `FastSearchEndpoints.cpp:2137`;
`searchFreeTakeoffAnchor()` `FastSearchEndpoints.cpp:1959–2009` calls
`TraceRouteForward::run()` `FastSearchEndpoints.cpp:2000`.

#### 3.1.8.1. Short Takeoff paths

**Problem.** Find a free Takeoff to the target DST in one or two JUMPs.

**Solution.** Try each available mapped output LOCAL. Reject physical ingress
outside the overshoot bounds. A remote direct join allows one JUMP. A nearby
join can probe up to two JUMPs before deeper search if the remaining depth and
join conditions permit.

**Locations.**
`TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:860–877,1039`;
`tryForwardJoin()` `TraceRouteBackward.cpp:560–565`;
`searchFreeTakeoffAnchor()` `FastSearchEndpoints.cpp:1966–2008`;
`fastSearchToDirectTakeoffAnchor()` `FastSearchEndpoints.cpp:2014–2022`;
`fastSearchToTakeoffAnchor()` `FastSearchEndpoints.cpp:2137`.
`TraceRouteForward::run()` `TraceRouteForward.cpp:287–414` schedules short and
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

**Locations.** `tryForwardJoin()` `TraceRouteBackward.cpp:560–570` passes the
depth limit and charges work.
`fastSearchToTakeoffAnchor()` `FastSearchEndpoints.cpp:2137–2249`;
`searchFreeTakeoffAnchor()` `FastSearchEndpoints.cpp:1978–2003`.
`TraceRouteForward::run()` `TraceRouteForward.cpp:287–414` applies depth limits,
calls `fastSearchCanReachStart()` `TraceRouteForward.cpp:346` when eligible and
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

**Locations.** `tryForwardJoin()` `TraceRouteBackward.cpp:523–535,566–586`;
`TraceRouteBackward::fastSearch()` `TraceRouteBackward.cpp:858–877,1141–1158`.
`RouteDesign::driverMoving()` `RouteMoving.cpp:13084–13086` initializes the held
Takeoff allowance, checks cancellation at `RouteMoving.cpp:13217`, selects the
allowance at `RouteMoving.cpp:14438–14518` and reserves occupied work at
`RouteMoving.cpp:14588–14589`.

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
`tryForwardJoin()` `TraceRouteBackward.cpp:536–577,588–627`;
`TraceRouteBackward::fastSearch()`
`TraceRouteBackward.cpp:732–833,879–902,1197–1296,1340–1347`;
`IngressVisitor::operator()` `TraceRouteBackward.cpp:1490–1513`;
`TraceRouteBackward::run()` `TraceRouteBackward.cpp:1685–1739`;
`traceBackwardToTakeoff()` `TraceRouteBackward.cpp:1748–1787`.

### 3.1.10. Other backward search functions

**Problem.** Construct a route to an anchor, complete a Forward path or check
connectivity without constructing a route.

**Solution.** The endpoint routing functions trace to a specified input or
anchor. Reverse Landing builds only the suffix from a Forward anchor to the
input. The reachability check returns no path. These functions run independently
of the main Backward tracing engine.

**Locations.** `reverseFastSearchToAnchor()` `FastSearchEndpoints.cpp:401`;
`fastSearchCanReachStart()` `FastSearchEndpoints.cpp:2062`;
`routeBackwardToInput()` `FastSearchEndpoints.cpp:2267`;
`routeBackwardToTakeoff()` `FastSearchEndpoints.cpp:2283`;
`routeBackwardToAnchor()` `FastSearchEndpoints.cpp:2908`;
`routeBackwardToAnchors()` `FastSearchEndpoints.cpp:2925`.

#### 3.1.10.1. Backward routing to an input or anchor

**Problem.** Connect an input to one of the permitted nodes on a retained route.

**Solution.** `routeBackwardToAnchor()` passes a single anchor to
`routeBackwardToAnchors()`. The latter passes the allowed anchor set to
`routeBackwardToTakeoff()`, which follows predecessors within the resource and
depth limits. `routeBackwardToInput()` calls the same Takeoff search for an
input.

**Locations.** `routeBackwardToInput()` `FastSearchEndpoints.cpp:2267` calls
`routeBackwardToTakeoff()` `FastSearchEndpoints.cpp:2274`, defined at
`FastSearchEndpoints.cpp:2283–2907`.
`routeBackwardToAnchor()` `FastSearchEndpoints.cpp:2908` calls
`routeBackwardToAnchors()` `FastSearchEndpoints.cpp:2917`, defined at
`FastSearchEndpoints.cpp:2925`. The latter calls
`routeBackwardToTakeoff()` `FastSearchEndpoints.cpp:2931`.
`traceMovingConnectionImpl()` `RouteMoving.cpp:3877` calls
`routeBackwardToAnchors()` `RouteMoving.cpp:3877`;
`RouteDesign::tryCompleteMovingSourcePrefix()` `RouteMoving.cpp:11344` calls
`routeBackwardToAnchors()` `RouteMoving.cpp:11344`.

#### 3.1.10.2. Reverse search to a Forward anchor

**Problem.** Connect the last node of a Forward path to the mapped input LOCAL.

**Solution.** Trace backward from the input LOCAL to the exact Forward anchor,
checking resource availability and Landing limits. Return the suffix in signal
order from the anchor to the input.

**Locations.** `fastSearchToLandingAnchor()` `FastSearchEndpoints.cpp:1932`
prepares the reverse index and calls
`reverseFastSearchToAnchor()` `FastSearchEndpoints.cpp:1939`, defined at
`FastSearchEndpoints.cpp:401`. `traceFixedConnection()` `RouteDesign.cpp:2527`
calls `fastSearchToLandingAnchor()` `RouteDesign.cpp:2527`;
`traceMovingConnectionImpl()` `RouteMoving.cpp:2431` calls
`fastSearchToLandingAnchor()` `RouteMoving.cpp:2431`.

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

**Locations.** `visitReverseComponent()` `FastSearchEndpoints.cpp:2031–2059`;
`fastSearchCanReachStart()` `FastSearchEndpoints.cpp:2062–2131`. Callers:
`TraceRouteForward::run()` `TraceRouteForward.cpp:346`;
`RouteDesign::routeFanoutConnection()` `RouteFanouts.cpp:1670`;
`MovedSourceTrunks::planReconnections()` `RoutePreemption.cpp:6718,6772`.
