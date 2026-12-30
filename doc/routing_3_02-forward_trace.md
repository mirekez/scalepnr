## 3.2. Forward tracing (test family 2) — to a fixed anchor or moving sink

Forward tracing extends a route from a driver output or a retained branch
towards a mapped sink, a possible placement of a moving sink or a specified
anchor DST.

`TraceRouteForward::run()` prepares and schedules the search attempts.
`fastForwardSearch()` performs the blocking traversal. Its callbacks decide
whether to accept a reached endpoint, follow a JUMP or continue from the
reached DST. The blocking local searches visit possible departures from
the current Crossbar while the Forward trace holds the preceding route.

### 3.2.1. Selecting the sink endpoint

**Problem.** Determine which arrivals can complete the requested route.

**Solution.** The caller supplies the endpoint requirements through
`RouteEndpoints` or specifies an exact join.

For a mapped sink, the input and its placement are already known. The trace
can finish on an eligible terminal Tile or request a Landing from a nearby
arrival. Reaching the Tile alone does not establish a connection to the
mapped input.

For a moving sink, the trace must find a Tile on which the sink can be
placed and connected. The placement restrictions determine which arrivals
can be offered to the sink callback. A successful local connection remains
a candidate until the caller accepts the placement and its connections.

For an exact join, the caller supplies both the Tile and the DST. No other
arrival can complete the trace, even if it reaches the same Tile. The trace
does not search for a sink placement or append a Landing at this join.

**What routing can already exist?** The caller can supply existing wiring
on either side of the missing connection. In the following examples,
`══` denotes retained wiring and `──` denotes the part to be traced.

| Existing routing | Connection to trace |
|---|---|
| None | `Driver ───────── Sink` |
| Driver side | `Driver ═══ A ─── Sink` |
| Sink side | `Driver ─── B ═══ Sink` |
| Both sides | `Driver ═══ A ─── B ═══ Sink` |
| Moving sink with a borrowed terminal | `Driver ═══ A ─── B ═══ input LOCAL` |

On the driver side, `A` can be an intermediate branch of a connected
route, including another fanout of the same physical source (§3.2.2.1).
On the sink side, `B` can be the exact arrival of a retained downstream
tail (§3.2.6.1) or the beginning of a shared local terminal (§3.2.6.2).

These are different caller-supplied routing problems. An ordinary Forward
trace does not automatically discover and preserve arbitrary disconnected
fragments of the net.

**Locations.** `TraceRouteForward.h:119–133` defines the endpoint and join
fields. `RouteEndpoints.h:598–654` defines the sink callbacks and placement
restrictions. See `RouteEndpoints.cpp:63–103, 136–204` for `canPlaceIn()`,
`canProbeSink()` and `appendReachedLanding()`, and `RouteAnchorJoins.cpp:808–858`
for `searchFreeTakeoffAnchor()`.

### 3.2.2. Starting and scheduling forward searches

**Problem.** Start the search at the supplied output or branch and decide
which STEP attempts to make within the available routing budget.

**Solution.** `TraceRouteForward::run()` establishes the starting node,
the target used to order departures and the destination used to check
overshoot. A trace starting at an output must find its first departure.
A trace continuing after an admitted JUMP starts at its arrival DST and
does not search for that JUMP again.

Each attempt calls `fastForwardSearch()` with a `ForwardPass` shared by
its continuations. The pass carries the search budget, depth limit, start
and target information, and the accounting shared by the visited states.

A `ForwardStep` describes one continuation. It identifies the parent state,
current depth, consecutive visits within the same Tile and the expansion
limit for this branch. It also carries any placement bounds, temporary
lease scopes and restrictions on further transit. A continuation reports
a depth cutoff to the enclosing search through its STEP state.

For an eligible Takeoff the trace first tries a short, two-JUMP pass.
If the depth limit excluded a possible continuation, the trace can try
a wider STEP. The passes for one start share the work budget and timer.
Increasing the depth does not replenish either of them.

When the first JUMP has a separate work allowance, exhausting that
allowance does not establish a depth cutoff. If the caller permits
additional work, the trace can resume at the affected depth without
the first-JUMP limit. The general scheduling rules are described in
[3.11. Fast search](routing_3_11-fast_search.md).

**Locations.** `TraceRouteForward::run()` in `TraceRouteForward.cpp:38–276`
sets up the root and schedules the STEP attempts. `TraceRouteForward.h:240–272`
defines `ForwardPass`, `ForwardStep` and `ForwardRoute`. `fastForwardSearch()`
dispatches the request in `FastForwardSearch.cpp:280–338`.

#### 3.2.2.1. How are retained Forward starting anchors selected?

For a mapped sink, `traceMovingConnection()` examines existing routes
from the same physical source, including eligible sibling nets.
`movingConnectedPrefixSize()` determines which part of each route is
still connected to the driver. `movingBranchAnchorDst()` identifies
usable branch arrivals within that prefix.

```text
Driver ═══ A ═══ B ═══ C ═══ Sink 1
                 │
                 └────────── Sink 2
                    Forward →
```

The search for Sink 2 can start at `B` without retracing the path from
the driver or disturbing the continuation towards Sink 1.

The caller excludes invalid arrivals, busy unrouted anchors and duplicate
Tile/DST pairs. It records each remaining arrival with its route and prefix
length, then orders the candidates by distance to the mapped sink Crossbar,
preferring the shorter prefix at equal distance. A detached downstream
fragment cannot supply a starting anchor.

**Locations.** `RouteMoving.cpp:1537–1696, 1740–1750` defines
`movingConnectedPrefixSize()` and `movingBranchAnchorDst()`.
`traceMovingConnectionImpl()` gathers and orders the anchors in
`RouteMoving.cpp:2171–2207, 2307–2322`.

#### 3.2.2.2. Starting from an unfinished fanout of a moving sink

When the sink placement is not fixed, `sinkMoving()` can continue the
unfinished fanout that triggered the move.

```text
Driver ═══ A ═══ B ═══ C ───── new sink placement
                       Forward →
```

It gives priority to the last eligible arrival of the triggering route's
connected prefix. Other eligible starts on that route precede sibling
branches, with distance to the feedback receiver or previous sink position
used for ranking. A sibling can also supply an internal JOINT or LOCAL,
but not its final input. Driver Takeoffs provide a fallback.

**What happens to the selected prefix?** The caller rechecks the live
binding or branch ownership because nested routing attempts may have
changed it. An owned prefix can be shortened and extended in place.
For a borrowed prefix, `forkAfter()` attaches the new branch to the
existing route without acquiring independent ownership of its wiring.

**Locations.** `sinkMoving()` collects and ranks starts in
`RouteMoving.cpp:7974–8147, 8166–8249`. It rechecks them at
`RouteMoving.cpp:9157–9198`, calls `routeForwardToPlacement()` at
`RouteMoving.cpp:9253–9268` and tries fallback starts at
`RouteMoving.cpp:9704–9764`. See `RouteMoving.cpp:5289–5344, 10269–10337`
for prefix validation and installation in the mapped and moving cases.

#### 3.2.2.3. Scheduling retained anchors and driver Takeoffs

The caller selects and orders the starting anchors.
`routeForwardToPlacement()` tries the supplied starts in order, subject
to preparation checks and the available work. `TraceRouteForward::run()`
schedules the STEP attempts for one start.

For a mapped sink, the caller can first try same-Tile retained connections
and short Forward searches, reserve work for driver Takeoffs or try a
driver output before a deeper retained search. A retained-only request
does not fall back to the driver.

The caller can divide the remaining work among starts and skip anchors
that are no longer valid. The first accepted start in a pass wins; the
trace does not compare every successful route to find the shortest one.

**Locations.** `routeForwardToPlacement()` iterates over starts in
`TraceRouteForward.cpp:364–452`. In `RouteMoving.cpp:2646–2701, 2803–2895`,
the mapped-sink caller prepares the work allowance and runs the short and
deeper passes. `RouteMoving.cpp:4296–4309, 4648–4674` covers the driver
reserve, Takeoff ordering and retained-only stop.

### 3.2.3. Checks at the current Crossbar

**Problem.** Decide whether the current arrival can finish the route or
serve as the starting point for another departure.

**Solution.** `fastForwardSearch()` checks the available stack space,
search budget, cancellation state and expansion allowance. It registers
the Tile visit and rejects a disallowed reentry. Consecutive steps within
one Tile do not register a new Tile visit at every node. An exact join can
also reach a Tile already held by the route being joined.

The trace checks the Crossbar state against the current leases, or against
the projected state when requested by the caller. An occupied arrival
normally excludes a continuation. A root supplied by the caller and an
exact join require separate ownership checks.

An exact match is offered to the join callback immediately. Otherwise,
the trace tries the eligible terminal and approach callbacks before
looking for another departure. This order allows the last arrival of a
STEP to complete the route without another JUMP.

If the route is still incomplete, the trace checks whether transit is
possible in this Tile. A reserved input LOCAL may serve as a terminal
but cannot be used as an intermediate node by a non-root continuation.
The trace also checks the remaining STEP depth before requesting exits.

**Locations.** `fastForwardSearch()` checks visits, occupancy, completion
and depth in `FastForwardSearch.cpp:333–419, 431–582`. See
`RouteEndpoints.cpp:107–114, 125–128` for `canContinueIn()` and
`blocksReservedTransit()`.

### 3.2.4. Finding outgoing SRCs in the Crossbar

**Problem.** Find a usable departure from the current node without
discarding a possible connection to a terminal LOCAL.

**Solution.** `searchForwardCrossbar()` requests departures in the
following order:

1. Visit directly reachable SRCs in heading order. If the starting node
   is itself a SRC, offer that SRC directly.
2. Visit eligible terminal LOCALs and ask `tryLocalTerminal()` whether
   the route can finish there.
3. Visit indirect SRCs reached through intermediate LOCALs and JOINTs.

At each SRC, the departure callback receives the SRC and, for an indirect
departure, the internal path leading to it. It calls `follow_jump()` before
returning to the blocking search. A rejected departure allows the search
to visit its next alternative.

The direct phase excludes unavailable SRCs and the exclusions supplied
for the root. For an ordinary exact join from a non-SRC root, the trace
first tries direct JUMPs to the requested DST. The ordinary direct phase
still considers other targets of those SRCs.

When only a direct departure to a mapped anchor is permitted, the search
stops after the direct phase. Otherwise, the terminal phase can use free,
unleased LOCALs. The bridged phase excludes unavailable or reserved relays
and charges the internal path against the remaining STEP depth.

For an eligible fixed sink, a trace starting at a LOCAL can also try a
dedicated LOCAL-to-LOCAL connection after the ordinary departures fail.
This connection need not pass through a SRC.

**Locations.** `FastForwardSearch.cpp:943–966, 992–1067, 1071–1148`
contains `depart`, the terminal callback, `searchForwardCrossbar` and
the call to `followDedicatedOutputs()`. `tryLocalTerminal()` is defined
in `TraceRouteForward.cpp:312–343`. See `LocalSearch.cpp:1239–1279, 1773–1797`
for the relay search and `localForwardSearch()` dispatch.

### 3.2.5. Following outgoing JUMPs

**Problem.** Determine which physical destinations of a visited SRC can
extend the route.

**Solution.** `visitForwardJumpTargets()` resolves the JUMPs of the SRC
and calls `follow_target` for each destination. The callback receives a
specific Tile and DST. Rejecting one destination does not discard the
other destinations of the same SRC.

The trace checks the target against the overshoot limits, any restriction
to terminal connections and the remaining depth. If placement bounds are
active, it narrows them for this JUMP and rejects an empty result. When
the last JUMP must reach a mapped anchor, its target must be one of the
specified terminal Tiles.

An occupied target DST normally excludes the JUMP. An exact join may
reach the occupied DST of the route being joined. A JUMP back to the
current arrival DST in the same Tile is rejected.

A caller inspecting transit can accept the target, reject it or ask the
trace to expand it. For an ordinary continuation the trace enters the
reached DST, where the endpoint checks precede another departure search.
For an exact join, a different DST at the last permitted depth cannot
finish the route and can request a deeper attempt.

**Locations.** `FastForwardSearch.cpp:631–939` defines `follow_jump` and
`follow_target`. `visitForwardJumpTargets()` in `FastSearchDevice.cpp:28–53`
enumerates the physical targets.

### 3.2.6. Joining a fixed anchor

**Problem.** Connect the starting endpoint to a specified Tile and DST
without claiming resources already owned by the adjoining route.

**Solution.** The caller supplies `join_tile` and `join_dst`. When the
current arrival matches both, `fastForwardSearch()` offers the accumulated
prefix to `accept_join`, if supplied. A refusal rejects this prefix, not
the anchor itself. Another path to the same anchor may be accepted.

Starting from a free output, the trace must construct the prefix including
its first JUMP. When the caller has already admitted that JUMP, the trace
continues from its DST. In particular, the busy DST of a preempted Takeoff
still belongs to the previous route until commit. The new route must
account for that lease when it takes ownership.

If completing the join requires the caller to inspect the combined route,
the trace suspends its temporary leases before invoking the completion
callback. The caller can then check the prefix and the adjoining route
against the live resource state. The join succeeds only if the required
callbacks accept it.

**Locations.** `searchFreeTakeoffAnchor()` starts the prefix search in
`RouteAnchorJoins.cpp:808–858`. `FastForwardSearch.cpp:349–359, 389–419`
checks the exact arrival and invokes `accept_join` and `finish_join`.

#### 3.2.6.1. What if routing already exists on both sides?

A Landing connects an arrival to an input pin. An exact join instead
connects to a specified arrival of an existing route. When the downstream
tail is retained, there is no need to construct another Landing.

```text
Driver ═════ A ───────────── B ═════ Sink
       prefix    Forward →     tail
                 new detour
```

For an eligible preemption cut, `proveTransitReturn()` identifies the
retained prefix ending at `A` and the downstream tail beginning at `B`.
It supplies the two distinct DSTs to the replacement search.

The search uses projected occupancy: it accounts for released resources,
reservations, the retained prefix and visits made by the retained tail.
Forward must reach the exact Tile and DST of `B`. The caller then joins
the original prefix, new detour and original tail in signal order.

Eligible bindings that shared the same physical path through the cut can
share one detour. Each keeps its own prefix and tail. The combined routes
and their branch points must validate before publication.

If there is no retained tail, the replacement can instead target the
mapped input LOCAL. The caller determines which endpoint is required
before searching.

**Locations.** `proveTransitReturn()` in `RoutePreemption.cpp:4854–5021`
checks the detour and publishes the validated routes. See
`RoutePreemption.cpp:5025–5313` for endpoint selection and detour reuse in
`replacePreemptionVictims()`. `searchReplacementPath()` builds the projected
state and runs Forward in `FastSearchReplacement.cpp:29–221, 392–464`.

#### 3.2.6.2. Borrowing an existing terminal connection

When moving a sink, `sinkMoving()` can reuse a leased input connection
instead of constructing a new terminal from the reached DST.

```text
Driver ═══ A ───────── B ═══ optional JOINTs ═══ input LOCAL
             Forward →       borrowed terminal
```

`borrowCompleteTerminal()` requires an existing local path from the
exact reached Tile and DST to the requested input pin. It checks the
path, its leases and their owners. The owning routes must be complete,
have the same physical source and have neither endpoint moved.

The caller appends the terminal as shared wiring without transferring
its resource ownership. This is local terminal reuse, not preservation
of an arbitrary multi-Tile downstream tail.

**Locations.** `RouteFanouts.cpp:2225–2378` defines `borrowCompleteTerminal()`.
`sinkMoving()` checks for a borrowed terminal in `RouteMoving.cpp:8389–8408`
and installs the route in `RouteMoving.cpp:10269–10337`.

### 3.2.7. Forward routing between anchors

**Problem.** Trace a route between the given anchors by extending the
current path through successive Crossbars and JUMPs.

**Solution.** The main routing operation is the recursive continuation
of `fastForwardSearch()` from a selected departure to a reached DST.

While the departure callback is active, `follow_target` saves the current
length of the route and establishes a temporary lease scope. It holds the
resources needed by the departure and its internal path, records the
corresponding route fragments in signal order and extends the route by
the selected JUMP.

The continuation accounts for the depth of the internal path as well as
the JUMP. It passes the remaining expansion allowance, placement bounds
and applicable terminal restrictions to the next `ForwardStep`. If the
caller requires a first-JUMP check, the trace offers the prefix to that
callback before descending.

`advance` calls `fastForwardSearch()` at the reached DST before returning
from the JUMP callback. The parent departure and its temporary leases
therefore remain active while the trace searches beyond that anchor.
The continuation may complete the route there or repeat the same
operation to reach another anchor.

On failure the trace removes the fragments added for this alternative
and releases its temporary leases as the callback unwinds. The blocking
JUMP search can then offer another target of the same SRC. If none
succeeds, the Crossbar search can offer another departure. On success
the accepted fragments remain in the route as the callbacks return.

**Locations.** `FastForwardSearch.cpp:677–932` contains `follow_target`,
including the recursive `advance` callback and path cleanup.
`TraceRouteForward.h:38–114, 252–265` defines `LeaseScope` and `ForwardStep`.

### 3.2.8. Connecting the forward path to the sink

**Problem.** Complete the route at a suitable arrival and determine
whether the caller can accept the resulting connection.

**Solution.** At an eligible Tile, `visitLanding()` with a `LandingArrival`
offers a reached DST to the sink callback or a free, unleased LOCAL to
the local terminal callback. It checks that the returned wires fit the
remaining depth before appending them in order. A terminal-only arrival
cannot use the terminal connection to resume ordinary inter-Tile transit.

For a mapped sink the trace can also request a reverse Landing to
complete the missing connection. For a moving sink the caller must
accept the reached placement as well as its connection.

**Locations.** `FastForwardSearch.cpp:431–548, 959–966` handles `try_terminal`,
the approach and the local terminal callback. `TraceRouteForward.cpp:282–343`
defines `finishApproach()` and `tryLocalTerminal()`. See
`RouteEndpoints.cpp:136–204` for `appendReachedLanding()` and
`RouteMoving.cpp:9202–9216` for the moving-sink acceptance callback.

#### 3.2.8.1. Switching from Forward to Backward

Forward extends the path from the driver or retained tree towards the
sink. Once it is close to a mapped input, the router can search Backward
from that input to the exact node already reached by Forward.

```text
Driver ═══ A ────────── B ────────── mapped input LOCAL
             Forward →    ← Backward
                        ↑
                   meeting DST
```

The Forward prefix remains in place. `visitLanding()` with a `LandingAnchor` starts
the reverse Landing at the mapped input LOCAL and searches for `B`.
The initial driver LOCAL can also be the meeting node, before the first
Forward JUMP.

**When?** The ordinary approach window extends five Tiles on each
coordinate axis (`ROUTE_DIRECTION_SWITCH_DISTANCE`):

```text
abs(current.x - target.x) <= 5
             AND
abs(current.y - target.y) <= 5
```

For a sink at `(20,20)`, `(15,15)` is inside the window but `(14,20)`
is outside. This is neither a Manhattan distance nor a JUMP count.

**At what point in the search?** After checking the arrival,
`fastForwardSearch()` considers completion and transit in this order:

1. Check an exact join.
2. Try an eligible terminal connection.
3. Check the approach window and call `finishApproach()` when eligible.
4. Check transit restrictions and the STEP depth limit.
5. Search for another departure.

The approach check precedes the STEP cutoff, so even the last permitted
Forward arrival can finish through a reverse Landing. Entering the window
alone does not start Backward search: the caller must supply an approach
callback, the node must qualify and work must remain. A terminal-only
continuation cannot request another approach.

Landing construction is described in
[3.3. Landing route](routing_3_03-landing_route.md).

**Locations.** `Wire.h:24` sets `ROUTE_DIRECTION_SWITCH_DISTANCE`;
`FastSearch.cpp:370–374` checks the window in `withinSearchWindow()`.
`FastForwardSearch.cpp:402–419, 490–560` orders the completion checks before
the depth cutoff. `finishApproach()` in `TraceRouteForward.cpp:282–308`
invokes the approach callback. The fixed-sink callback in
`RouteDesign.cpp:2496–2577` calls `visitLanding()`; the exact resolver is
`proveExactLanding()` in `RouteAnchorJoins.cpp:757–803`. For a moving connection, `ground_from`
calls the same helper in `RouteMoving.cpp:2422–2472`.

#### 3.2.8.2. What happens if the reverse Landing fails?

A reverse Landing is an attempt to complete the current path, not a
permanent change of direction. On success its fragments are appended
to the Forward prefix. On failure the result depends on the approach
callback and the remaining work.

- At the initial driver LOCAL, Forward can continue searching for its
  first departure.
- At a reached DST, a failed Landing normally ends this alternative.
- For a moving connection with other eligible mapped targets still
  outside the window, Forward can continue towards them.

There is a restricted exception when routing from a moving placement
towards a mapped sink. A plain `failed` result at a DST with mapped
terminal Tiles can still permit one direct departure:

```text
current DST → direct SRC → JUMP → mapped terminal Tile
```

The trace excludes indirect departures through JOINTs or LOCALs.
The continuation is terminal-only and cannot resume ordinary inter-Tile
transit. Neither `failed_without_departure` nor work exhaustion enables
this exception.

**Locations.** `RouteDesign.cpp:2496–2577` and `RouteMoving.cpp:2526–2563`
return the fixed and moving approach results. See
`FastForwardSearch.cpp:528–548, 677–737, 864–878, 992–1021` for the failed
approach, target and continuation restrictions and direct-only stop.

#### 3.2.8.3. Separate Landing searches from retained routing

`join_retained_landing()` can search Backward from a mapped input to
selected, still-leased retained DSTs without waiting for a Forward trace
to approach the sink.

It distinguishes same-Crossbar, nearby and remote retained anchors.
Its nearby classification uses a radius of **12 Tiles**, independently
of the ordinary five-Tile approach window. A wider retry can also search
Forward from eligible nearby retained anchors with a six-hop bound.

**Locations.** `RouteMoving.cpp:3717–3906` defines the radius, selects
anchors in `join_retained_landing()` and runs the Backward probes and
wider Forward retry.

#### 3.2.8.4. Accepting or rejecting a reached sink placement

For a moving sink, a successful terminal probe supplies a candidate
connection, not an accepted placement. The trace suspends its temporary
leases and calls `commit_reached_sink` with the route and anchor.

The caller checks the placement and its other required connections
against live resources. Even if the input is connected, the candidate
can fail because an existing output branch cannot be reconnected.

If the caller rejects the candidate, the trace removes the terminal wires
and restores the previous anchor ownership. It can resume only if the
temporary leases can be restored, the arrival has not changed ownership
and the search has not been stopped.

At a moving-sink DST with no direct SRC or JOINT exit and no free transit
SRC, the trace can try another placement slot before leaving the arrival.
It does so only if the preceding probe consumed a placement attempt and
another attempt remains. Otherwise ordinary departure ordering applies.

**Locations.** `FastForwardSearch.cpp:443–517` handles acceptance, restoration
and repeated probes in `try_terminal` and its caller. `sinkMoving()` sets
`commit_reached_sink` in `RouteMoving.cpp:9202–9216`; see
`RouteMoving.cpp:10160, 10269–10337, 10912–10927` for publication and
preparation to resume after rejection.

### 3.2.9. Avoiding redundant forward searches

**Problem.** Avoid repeating unsuccessful searches without discarding
an alternative that could change the result.

**Solution.** Two internal paths to the same SRC can lead to the same
JUMP and arrival DST. Repeating a fixed Landing is unnecessary if changing
the internal path cannot affect the result. If the Landing depends on
resources held by that path, however, another relay chain may succeed.

The departure callback distinguishes an ordinary rejection from
`DepartureResult::change_path`. For the latter, the ordinary Forward
trace excludes one relay of the rejected chain at a time and requests
another local path to that same SRC. This retry does not repeat the
search for unrelated departures.

Where failure reuse is enabled, the trace records a failed arrival only
after entering its continuation and checking that the result did not
depend on earlier path leases or a refused exact join. A depth-limited
failure applies only within the searched allowance. Cancellation and
exhaustion of the branch allowance do not establish such a failure.

A persistent transit dead end is recorded on the departure SRC. All its
resolved targets must lack an unmarked valid SRC, and a dedicated LOCAL
link prevents this conclusion. Temporary occupancy, a failed placement
probe or the absence of any resolved target is not sufficient evidence.
Even a marked SRC may still lead to an acceptable terminal anchor.

**Locations.** `FastForwardSearch.cpp:60–163` implements the dead-end checks,
including `canFinishJump()` and `markDeadend()`. See
`FastForwardSearch.cpp:609–641, 917–956, 1035–1065` for failure reuse,
`depart` and relay retries in `searchForwardCrossbar`. See
`LocalSearch.cpp:1239–1279, 1773–1797` for the Forward relay search.

### 3.2.10. Search completion and failure

**Problem.** Return the accepted route or distinguish an unsuccessful
alternative from a cutoff, exhausted work or cancellation.

**Solution.** An accepted terminal leaves its wires appended to the
Forward path. An accepted exact join leaves the prefix ending at the
specified DST without appending the adjoining suffix. The trace retains
the accepted fragments and endpoint information while the temporary
search leases unwind. When a downstream tail is retained, the caller
reattaches and validates it as described in §3.2.6.1.

When a terminal begins with a typed edge from the DST of the preceding
JUMP, the preceding fragment records ownership of the anchor. If a cut
has opened the retained JUMP's anchor and the terminal starts the new
path, its first typed edge can instead claim the starting DST. Rejection
must restore the earlier ownership as well as remove the rejected wires.

A refused endpoint allows the enclosing search to try another alternative
unless cancellation or a change in the available resources prevents it.
A callback that stops a blocking search does not by itself establish
that a complete route was accepted.

At the STEP limit the arrival has already had its opportunity to finish.
The trace reports a cutoff if additional depth could permit a terminal
turn or another departure. When requested, it saves the closest partial
prefix reaching a DST from another Tile. `partial_anchor` and `partial_dst`
identify its last arrival. This prefix is not a successful route.

Exhausting a branch allowance ends that continuation. Exhausting the
shared work budget sets `budget_exhausted` and `cancelled` for this start.
The caller can still try another starting anchor if it has work left.
An explicit stop request prevents further attempts.

`TraceRouteForward::run()` returns `success`. A timeout clears success,
the partial prefix and its endpoint, and the route fragments owned by
the trace. The caller can distinguish a timeout from work exhaustion
using `timed_out` and `budget_exhausted`. The work counters include
the states expanded and the budget consumed across the STEP attempts.

**Locations.** `TraceRouteForward.h:140–167` defines the partial result,
status and counters. `FastForwardSearch.cpp:372–386, 402–419, 443–489, 560–582`
handles work limits, joins, terminal rejection and depth cutoff.
`RouteEndpoints.cpp:136–204` appends terminal wires. `TraceRouteForward::run()`
finalizes the result in `TraceRouteForward.cpp:251–276`.

### 3.2.11. What if the net already has routed fragments on the path Forward search tries?

**Problem.** Can Forward follow an existing fragment simply because it
belongs to the same net?

```text
Driver ─── A ─── B ═════ C ─── D ─── Sink
                   busy
                 fragment
```

**Solution.** No. If `B → C` remains occupied, membership in the same
net does not by itself permit ordinary transit through its DSTs and SRCs.
The search needs a specific reason to use the existing wiring.

| Existing resource | How Forward can use it |
|---|---|
| Connected prefix | Start at an eligible retained anchor instead of retracing the prefix (§3.2.2.1). |
| Occupied destination DST | Finish at the caller's exact Tile and DST (§3.2.6). |
| Retained downstream tail | Rejoin its boundary and reattach the validated tail (§3.2.6.1). |
| Leased input connection | Borrow a validated complete terminal as shared wiring (§3.2.6.2). |
| Disconnected active binding with no connected prefix | During sink relocation, release its unused leases inside the move checkpoint and retrace from a valid start. |
| Resource released in projected occupancy | Retrace it if the projected state permits its use. |

Starting at `C` with a retained prefix, finishing at `B` with a retained
tail and searching through `B → C` after its resources become available
are three different operations. None grants general permission to cross
a still-busy intermediate fragment.

**Moving a sink.** Suppose the active binding contains only `B → C`
and there is no routed path from the driver to `B`. The occupied JUMP
cannot supply the signal at `C`, so `C` is not a retained start.
Before Forward placement search, `sinkMoving()` removes this disconnected
binding inside the move checkpoint. `unrouteNetRoute()` releases only
leases no surviving owner needs. The trace must reach `B` from a valid
start and traverse `B → C` to use it again. This makes the resources
available both to the search and when installing the replacement route;
it does not bypass the busy-node checks.

If a rejected placement restores the original routes, the router prepares
the trigger again before resuming the search. If the move fails, rollback
restores the original binding, leases and placement. A sibling binding
on the same net does not qualify for this release. A trigger with a
connected prefix instead supplies eligible starts as in §3.2.2.2.

**Regression.** [7.128](../src/tests/routing/7.128_moving_forward_active_route_overlap.md)
forces the same interior JUMP in a six-JUMP corridor with preemption off.
It checks the exact route for a free corridor and an exclusively owned
active fragment, blockage by a sibling's lease, and restoration after
a failed move. Test 7.125 separately checks which fragments can serve
as retained starts.

**Locations.** `sinkMoving()` prepares and rebuilds the trigger starts in
`RouteMoving.cpp:8037–8080, 10912–10918`. `unrouteNetRoute()` is defined
in `RoutePreemption.cpp:2543–2569`. See
`FastForwardSearch.cpp:349–398, 605–628, 631–767` for occupancy checks,
`FastSearchReplacement.cpp:107–154` for projected occupancy and
`RouteFanouts.cpp:2225–2378` for terminal reuse.
The regression helpers and entry points are in
`7.128_moving_forward_active_route_overlap.cpp:12–80, 85–91` and
`7.125_moving_skips_disconnected_trigger_jump.cpp:8–48, 52–56`.
