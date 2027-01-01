## 3.11. Angle-guided fast search

A JUMP connects an SRC in one Crossbar to a DST in the routing fabric.
For example, consider this part of a route in signal order.

```text
A.DST_4 -> A.JOINT_2 -> A.SRC_7  --JUMP-->  B.DST_9 -> B.SRC_3
```

Forward search at `A.DST_4` must find an exit, cross to `B.DST_9` and
continue from that arrival. Backward search at `B.DST_9` must find the
incoming JUMP from `A.SRC_7` and determine what can drive that SRC in A.
Both searches need the path through `A.JOINT_2`. Only the JUMP has a
direction in the Tile grid.

`TraceRouteForward::visitForward()` and `TraceRouteBackward::visitBackward()` arrange the
attempts. `visitAllFastForward()` and `visitAllFastBackward()` perform the
blocking JUMP searches. They use [local search](routing_3_12-local_search.md)
for paths inside a Crossbar. See [Forward tracing](routing_3_02-forward_trace.md)
and [Backward tracing](routing_3_01-backward_trace.md) for the endpoint
conditions and the route fragments returned to each caller.

### 3.11.1. Continuing a route across a JUMP

**Problem.** An exit can be free and point towards the destination, yet
lead to a DST from which the connection cannot be completed. How does the
search return to the other exits in the first Crossbar?

**Solution.** The search calls the continuation for one choice and waits
for its result. In the example, the Forward search can reach `A.SRC_7`
through `A.JOINT_2`. The departure callback resolves the JUMP, checks
`B.DST_9` and enters the next Forward search while the path through A is
still available. At B the search can finish, follow a direct departure
such as `B.SRC_3` or ask for another local path.

If B fails, control returns to the callback in A. The search restores
temporary leases and removes the rejected fragments. If the search can
continue, it tries the remaining targets of the SRC or the next departure.
An accepted route keeps the chosen fragments as the calls unwind.

In reverse, the callback for `A.SRC_7` can finish at a driver or ask for
a predecessor DST. When it finds `A.DST_4`, it can recurse there before
returning to the incoming JUMP visitor at B. The caller receives the
completed route in signal order.

**Locations.** `FastForwardSearch.cpp` (`visitAllFastForward()`, `depart`,
`follow_target`) and `FastBackwardSearch.cpp` (`visitAllFastBackward()`,
`follow`, `visit_predecessor`, `advance`).

### 3.11.2. Choosing the heading and ordering JUMPs

**Problem.** Several JUMPs may approach the target from different angles.
Two can have the same angle and different lengths. Several SRCs can also
have the same offset.

**Solution.** The trace supplies a heading from the current Tile towards
its aim. Backward search normally aims towards the source hint. The aim
can guide a search for a moving cell even when the final placement is
unknown.

`CBType::orderedJumpIds()` returns the tables for the heading. The tables
rank offsets by angular difference. For equal angles the smaller sum of
the absolute X and Y offsets comes first. The X and then Y components
break remaining ties. With no preferred heading, the direction comparison
ties and the length and coordinate rules determine the order.

For example, with a heading along positive X, the ordinary offsets
`(1,0)`, `(3,0)` and `(1,1)` occur in that order. The diagonal JUMP
is shorter than the second JUMP but points farther away from the desired
angle. A JUMP pointing away from the target can still be tried if the
bounds and leases allow it.

The Forward visitor reads the sixteen lane bits for each encoded offset.
It tries the lowest eligible lane first. On a small Crossbar it builds
a mask of the ranks present in the SRC row so it can skip empty offsets.
On a large Crossbar it reads the offsets in table order. The visitor
checks that the SRC is still allowed before invoking its callback.

**Locations.** `src/fpga/Crossbar.cpp` (`jumpBucketBefore()`,
`buildJumpOrders()`, `CBType::directionIndex()`, `CBType::orderedJumpIds()`)
and `FastSearch.cpp` (`sourceLanes()`, `visitAllSourcesByAngle()`).
The `fpga.angle_priority` regression checks ordering and nested callbacks.

### 3.11.3. Resolving the other end of a JUMP

**Problem.** Knowing the direction of an SRC does not identify every
Tile and DST it can reach. Conversely, knowing the arrival Tile does
not identify which SRCs feed a particular DST.

**Solution.** Forward search selects an SRC in the current Crossbar.
On a device with resolved JUMP tables, `visitAllForwardJumpTargets()` reads
the `dst_by_src` row for that SRC and offers its targets individually.
A callback can reject one target and accept another. The encoded SRC
offset supplies a priority. The resolved entry supplies the actual
offset and destination node. On a synthetic or partially loaded device
without these tables, `Device::nextJumpTarget()` resolves the targets.

Backward search starts with the exact arrival, such as `B.DST_9`.
`incomingJumps()` uses the resolved `src_by_dst` row when available.
For a fabric with explicit connections the reverse index can supply the
sources instead. The search ranks incoming entries by the offset from B
back to their source Tile. For equal ranks it uses squared physical
distance and then the original entry order. It keeps that order for
both transit phases.

After choosing `A.SRC_7`, the search has a different question to answer.
Which DSTs in A can drive this SRC? The next section describes that
Crossbar check. A DST elsewhere in B cannot replace `B.DST_9` in this
JUMP.

**Locations.** `FastSearchDevice.cpp` (`visitAllForwardJumpTargets()`),
`TraceRouteBackward.cpp` (`incomingJumps()`), `BackwardResolve.cpp`
and `FastSearch.cpp` (`incomingRank()`, `orderBackwardIncoming()`,
`visitAllIncomingJumpsByAngle()`).

### 3.11.4. Direct departures and paths through relays

**Problem.** The best aligned SRC may require a JOINT while another SRC
is directly accessible. Which one gets the first attempt?

**Solution.** At an ordinary Forward arrival the search tries direct
departures first. Each group has its own angle order. If direct departures
fail and the search can continue, it checks eligible terminal LOCALs
and asks `visitAllLocalForward()` for indirect exits. The fast engine
selects an SRC from the reachable mask and receives the path to it.
An exact join can give direct JUMPs to the requested DST an earlier
opportunity. A root already at an SRC starts with that SRC.

In reverse, the search can try all incoming JUMPs for direct transit
before trying them for transit through relays. At each upstream SRC,
`visitAllBackwardTransit()` reads the direct DSTs first. For indirect transit
it excludes the direct row from the possible predecessors, chooses a
DST by angle and asks `visitAllLocalBackward()` for a path to that DST.

A DST can occur in several incoming direction masks. The visitor marks
it tried before calling the continuation. It checks any remaining DSTs
without a direction entry after the ranked ones. A preferred direct
predecessor tried for a retained route is skipped in the ordinary scan.

In the example, a direct `A.DST_6 -> A.SRC_7` gets its turn before
`A.DST_4 -> A.JOINT_2 -> A.SRC_7`. A refusal of the first path leaves
the second one available.

**Locations.** `FastForwardSearch.cpp` (`visitAllForwardCrossbarPaths`),
`FastBackwardSearch.cpp` (`follow`, `preferredRetainedPredecessor()`),
`FastSearch.cpp` (`visitAllForwardTransit()`, `visitAllBackwardTransit()`,
`visitAllRankedDstRow()`) and `LocalSearch.cpp` (`visitAllRelaysToSrcs()`,
`visitAllRelaysToDst()`).

### 3.11.5. Selecting the depth of a STEP pass

**Problem.** A long detour can succeed before the search tries a short
route through a different departure. Restrict the depth initially and
increase it when the current limit has excluded a continuation.

**Solution.** The root computes the increment from the starting Tile and
the target used for depth.

```text
distance = max(abs(target.x - start.x), abs(target.y - start.y))
STEP     = max(1, distance + ceil(distance / 2))
limit    = min(pass * STEP, maximum depth supplied by the caller)
```

The ordinary schedule starts with pass one and can reach pass ten.
A resumed search starts at the pass covering the requested initial depth.
After a failed pass, `visitAllFastSearchDepths()` deepens only if the pass
reported a cutoff, the caller's maximum has not been reached and the
search is still allowed to run. An exhausted set of choices ends the
schedule. Increasing depth grants no extra states or time.

A replacement ending at an input LOCAL can need just a few more
levels than the first STEP. Before doubling the depth, the Forward
trace checks one intermediate depth by adding the replacement's
initial short depth to the first STEP. It does this only when the
intermediate depth fits strictly between the two limits and fewer
states have been entered than remain. A cutoff lets the ordinary
schedule continue with the same budget. Rejoining an exact retained
DST uses the ordinary schedule. Regression 5.18 checks a choice
between an eight-JUMP and a ten-JUMP replacement at STEP six.

The limit belongs to the entire pass. Each recursive JUMP uses the
remaining depth. A JUMP costs one level. Each intermediate JOINT or LOCAL
costs another level. A direct connection between a mapped pin and its
JUMP node adds no intermediate level. A compact fragment containing two
JOINTs and a JUMP therefore costs three levels even though it occupies
one entry in the route.

In `2.2_trace_forward_depth` the source is at `(1,1)` and the sink at
`(10,1)`. The nine JUMPs and eight intermediate JOINTs require depth 17.

| Pass | Depth limit | Arrivals reached | States including the start |
|---|---:|---:|---:|
| 1 | 14 | 7 | 8 |
| 2 | 28 | 9 | 10 |

The test supplies 18 states in total. Restarting STEP at every JOINT
would repeat work within the first pass. The test checks both the final
route and the exact expansion count. The first accepted path within a
pass still depends on departure order.

**Locations.** `FastSearch.cpp` (`fastSearchStep()`, `visitAllFastSearchDepths()`),
`TraceRouteCommon.h` (`routeSearchDepth()`), `LocalSearch.h`
(`LocalSearchDepth::allows()`) and `2.2_trace_forward_depth.cpp`
(`checkBridgedSteps()`).

### 3.11.6. Sharing depth between the two directions

**Problem.** A backward trace has already built part of the route when
it asks Takeoff to connect the driver. How much of the current pass
remains for the missing prefix?

**Solution.** The ingress visitor accounts for the Landing. Backward
search also accounts for the JUMPs and relays between the ingress and
the current DST. Takeoff must reach that exact DST within the depth
left for the prefix.

For example, if a pass permits eight levels and the Landing and backward
path together use five, Takeoff can use at most three. Two JUMPs and
one JOINT fit. Two JUMPs and two JOINTs require a deeper pass. A nearby
attempt can report that the pass was too shallow unless a tighter
distance limit stopped it. A distant one-JUMP attempt never reports
a depth cutoff: increasing the pass depth cannot extend that attempt.

For a nearby fixed driver, the trace limits the work by the remaining
backward expansions, the per-join allowance and any smaller
shared or approach allowance. It pauses the backward search timer during
the nested search and deducts the work used on return. Outside the nearby
window it first checks whether the driver Tile has a JUMP to the arrival.
The caller can reject the assembled Takeoff, backward path and Landing
while all three parts are available.

**Locations.** `TraceRouteBackward.cpp` (`IngressVisitor::operator()`),
`FastBackwardSearch.cpp:267–419` (`tryForwardJoin()`), and
`RouteAnchorJoins.cpp:805–1058` (`takeoff_detail::joinFree()`,
`joinDirect()` and `joinNearby()`). `visitTakeoff()` selects the
resolver for each [Takeoff](routing_3_04-takeoff_route.md) request.

### 3.11.7. Short attempts and placement searches

**Problem.** The distance to the old placement can give a large first
STEP even when a new placement or an exact Takeoff is available nearby.

**Solution.** For an eligible exact Takeoff the Forward trace first
tries depth two. After a cutoff it can try depths three through six
that lie below the first ordinary limit. These attempts share a bounded
part of the remaining work. A placed Takeoff with a separate first-JUMP
allowance can also check short routes from several arrivals before
committing more work to one of them.

For a movable endpoint, the old position guides the angle. A possible
new placement can be on the starting Tile. When the caller requests
nearby placements, `visitAllPlacementDepths()` first uses the starting Tile
as the depth target. This gives an increment of one, up to the smaller
of ten and the ordinary STEP minus one. If this search still reports a
cutoff, the ordinary schedule continues towards the original heading.

A first-JUMP work limit can also interrupt a Forward attempt. When the
caller permits an extension, the trace removes that per-JUMP limit.
For a moving sink, it first checks the short depths between the previous
STEP and the interrupted STEP, up to depth ten. A final JOINT can then
complete Landing before a deeper branch spends the remaining work.
If needed, the trace resumes at the interrupted STEP. All these calls
share the remaining root budget and timer.

**Locations.** `TraceRouteForward.cpp` (`TraceRouteForward::visitForward()`,
`trace_root`, `trace_steps`), `TraceRouteBackward.cpp`
(`IngressVisitor::operator()`) and `TraceRouteCommon.h`
(`visitAllPlacementDepths()`).

### 3.11.8. Excluding impossible approaches to an exact DST

**Problem.** Several departures point towards the requested Tile, but
only one incoming JUMP may reach the required DST. Avoid spending the
last levels of a pass on arrivals that cannot reach that JUMP.

**Solution.** With measured JUMP spans the Forward trace obtains a lower
bound on the number of remaining JUMPs. It divides the distance on each
axis by the largest span on that axis and rounds up. It takes the larger
result because a diagonal JUMP can advance on both axes.

If the target has a single incoming JUMP, the trace measures to the
Tile containing its SRC and reserves one level for the final JUMP.
With one level left the current DST must feed that SRC directly.
When the first JUMP leaves two levels and reaches a different Tile from
the final SRC, the search can check the Tile neighbor table for a JUMP
to the SRC Tile. Passing these checks still leaves the actual nodes,
leases and direction of the Crossbar arcs to be checked.

A failed continuation can be reused for the same arrival under the
conditions described in [Forward tracing](routing_3_02-forward_trace.md).
A depth cutoff only covers the depth already searched. A refusal that
depends on an earlier lease cannot exclude a different approach.

**Locations.** `TraceRouteForward.cpp` (selection of the unique final
SRC), `JumpDistance.h` (`minDistance()`), `ForwardPruning.h`
(`canFinish()`) and `FastForwardSearch.cpp` (`follow_target`).

### 3.11.9. Overshoot and Tile visits

**Problem.** A deeper pass can afford more JUMPs. Does it also allow
a JUMP farther beyond the destination or a fourth entrance to a Tile?

**Solution.** The geometric check uses a separate allowance. On each
axis, `jumpOvershootsTarget()` takes the interval between the departure
and target, extends both ends by the allowance and rejects an arrival
outside it. For example, with departure X of 10, target X of 14 and
allowance 2, X values 8 through 16 pass this axis check. Y must also pass.

`RouteOvershoot::rejects()` checks the proposed arrival against both
the root and the current departure. A held sink can impose another
bound. If a rejected arrival would fit the held-route allowance, the
search can report this to a caller that permits a wider retry. Both
allowances default to 22 Tiles. With equal bounds this check cannot
identify an extra arrival for a wider retry.

A separate counter limits the active net to three counted entrances to
the same Tile. The counter is restored when the call returns. Several
LOCAL and JOINT arcs within one Crossbar can use one entrance. Increasing
STEP changes neither the overshoot allowance nor the visit limit.

**Locations.** `FastSearch.h` (`RouteOvershoot` and the default allowances),
`FastSearch.cpp` (`jumpOvershootsTarget()`, `RouteOvershoot::rejects()`),
`RouteTileVisit.h` and `RouteVisitLimit.h`. See `visitFixedConnection()`
in `RouteDesign.cpp` for a caller that checks for a wider retry.

### 3.11.10. Requests that stop before a complete route

**Problem.** Moving may need to check one driver departure, and preemption
may need to rule out a disconnected target before searching for a route.
What does a successful callback establish in each case?

**Solution.** Ask only for the part of the connection that is missing.
Takeoff can supply an output path or departure. A directional traversal
can instead inspect physical connections, a component or a clock layer.
The caller decides whether the result suffices for its larger task.

| Request | What the search offers |
|---|---|
| `DirectJumps` | A selected SRC and one resolved target at a time. |
| `IncomingJumps` | An incoming source for the given DST and the current transit phase. |
| `TakeoffSources` | A required or angle-selected SRC and its compact Crossbar path. |
| `TakeoffMappedPath` | A typed local path from a mapped output under the supplied availability checks. |
| `TakeoffDirectArrivals` | Physical targets of free SRCs directly connected to the mapped LOCAL. |
| `TakeoffJump` | A compact departure and its actual target Tile. |
| `BackwardComponent` | Nodes reached upstream under the caller's admission and stopping rules. |
| `ClockLayer` | Nodes at the current edge distance from the existing clock tree. |

For example, `routeOutTry()` can accept an SRC for one proposed output
while it checks the other outputs. The driver placement still needs its
complete connections. The reverse check in `fastSearchCanReachStart()`
can rule out a free route only after exhausting a complete component.
An interrupted check leaves the route eligible.

[Clock routing](routing_3_10-clock_routing.md) starts from several roots
and expands a whole distance layer before continuing to the next one.
This request has no single sink heading. A single-JUMP callback and a
component or clock traversal each have their own completion condition.

**Locations.** `RouteEndpoints.h:928–970,1128–1134` defines the four
departure requests above and `visitTakeoff()`. `FastForwardSearch.cpp:175–300`
resolves them. For directional requests see `TraceRouteForward.h`
(`ForwardRequest`), `TraceRouteBackward.h` (`BackwardRequest`), `FastSearchTree.h`,
`FastSearchDevice.cpp` (`fastSearchCanReachStart()`, `visitAllClockTreePaths()`),
`RouteMoving.cpp` (`routeOutTry()`) and the two directional fast engines.

### 3.11.11. Distinguishing a depth cutoff from exhausted work

**Problem.** A trace returns without a route. Should the caller try the
next departure, increase the depth or stop this search altogether?

**Solution.** A `ForwardPass` or `BackwardPass` carries the depth limit
and a reference to the root budget. A `ForwardStep` or `BackwardStep`
describes the current continuation. When a child returns, the parent
still has its original path and depth. The work spent in the child stays
charged to the search.

| What happened | What can happen next |
|---|---|
| The caller refused a candidate. | The visitor can offer its next choice while work remains. |
| A continuation needed more depth. | The root can try a deeper pass after the other choices at this depth. |
| A branch used its own allowance. | The enclosing search can spend its remaining states elsewhere. |
| The root used its last state. | This search cannot expand another state, even at a deeper STEP. |
| The search timer expired. | The normal timeout policy raises a routing failure. |

`RouteSearchBudget::enterSearch()` starts the one-second search timer
on first entry. It checks the active connection deadline before renewing
it. Entering another STEP with a started budget keeps the same search
timer and connection deadline. A nested search with its own fresh budget
can renew a live connection. A caller that pauses its timer around that
search resumes with the time it had left.

Moving has a specific exception. When the first attempt keeps neighboring
cells fixed and the retry policy is enabled, `tryFirstMovingAttempt()`
can catch a search timeout and request the attempt that allows child
moves. The outermost first attempt can also handle a connection timeout.
Neither case resumes the expired search at its next departure.

**Locations.** `TraceRouteForward.h`, `TraceRouteBackward.h`,
`src/common/RouteSearchBudget.h` (`enterSearch()`, `enterExpansion()`,
`Pause`) and `RouteMoving.cpp` (`tryFirstMovingAttempt()`).
Regression `2.2_trace_forward_attempt_budget` checks the root deadlines,
nested searches and lease restoration.
