## 3.2. Forward tracing (test family 2) — to a fixed anchor or moving sink

Forward tracing builds a route from the source towards the destination.
It starts at the driver's output LOCAL or at the end of a connected
prefix supplied by the caller. **Takeoff** provides the departure from
the driver when the route needs one. A retained prefix already carries
the signal to the starting point.

At each arrival, the trace first checks whether it can finish. For a
sink, **[Landing](routing_3_03-landing_route.md)** connects the end of
the prefix to the input LOCAL. For a retained downstream path, the
trace must instead reach the exact Tile and DST where that path begins.

If the route is incomplete and transit is allowed, the trace finds a
departure SRC in the current Crossbar and follows one of its outgoing
JUMPs to a successor DST. It repeats the same checks there. If that
continuation fails, the trace returns to the last choice and tries
another JUMP or another path through the Crossbar.

The search stops when the caller accepts a route, no alternatives
remain within the available depth and work, or the caller stops the
search. If a depth limit excluded a possible continuation, the trace
can try again at greater depth while work remains.

### 3.2.1. Which endpoint must the trace reach?

**Problem.** Determine what counts as a complete connection for this
request.

**Solution.** The caller specifies one of three destinations:

- **Mapped sink.** The route must reach the specified input LOCAL at
  its fixed placement. Reaching the sink's Tile alone is insufficient.
- **Moving sink.** The route must reach the input at a legal placement
  that the caller accepts together with its other connections (§3.2.8.4).
- **Exact join.** The route must end at the specified Tile and DST
  (§3.2.6). Another DST in the same Tile is not a match.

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
`canProbeSink()` and `appendReachedLanding()`.

### 3.2.2. Starting points and search depth

**Problem.** Where does the trace begin, and how much depth can it use
for each attempt?

**Solution.** The trace begins at the supplied driver output or retained
branch. If the caller has already admitted the first JUMP, the trace
starts at its arrival DST without retracing that JUMP.

For each start, the trace uses the supplied target to order departures
and the destination to check overshoot. All continuations of an attempt
share its depth limit and search budget. Each branch has its own current
depth, visit history, work allowance and restrictions on placement or
transit. A branch reports a depth cutoff when a deeper attempt could
permit an otherwise eligible continuation.

For an eligible Takeoff the trace first tries a short, two-JUMP pass.
If the depth limit excluded a possible continuation, the trace can try
a wider STEP. The passes for one start share the work budget and timer.
Increasing the depth does not replenish either of them.

When the first JUMP has a separate work allowance, exhausting that
allowance does not establish a depth cutoff. If the caller permits
additional work, the trace can resume at the affected depth without
the first-JUMP limit. See [3.11. Fast search](routing_3_11-fast_search.md)
for the general rules on depth and work limits.

**Locations.** `TraceRouteForward::visitForward()` in `TraceRouteForward.cpp:38–297`
sets up the root and determines the order and depth of STEP attempts.
`TraceRouteForward.h:240–272` defines `ForwardPass`, `ForwardStep` and `ForwardRoute`. `visitAllFastForward()`
dispatches the request in `FastForwardSearch.cpp:280–338`, sharing the
pass across continuations and carrying branch state in `ForwardStep`.

#### 3.2.2.1. How are retained Forward starting anchors selected?

For a mapped sink, the caller looks for usable branch arrivals on
existing routes from the same physical source, including eligible
sibling nets. Only the part of each route still connected to the
driver can supply the signal at a starting anchor.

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
`visitMovingConnectionImpl()` gathers and orders the anchors in
`RouteMoving.cpp:2171–2207, 2307–2322`.

#### 3.2.2.2. Starting from an unfinished fanout of a moving sink

When the sink placement is not fixed, the caller can continue the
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
For a borrowed prefix, the new branch attaches to the existing route
without acquiring independent ownership of its wiring.

**Locations.** `sinkMoving()` collects and ranks starts in
`RouteMoving.cpp:7974–8147, 8166–8249`. It rechecks them at
`RouteMoving.cpp:9157–9198`, calls `visitForwardToPlacement()` at
`RouteMoving.cpp:9253–9268` and tries fallback starts at
`RouteMoving.cpp:9704–9764`. See `RouteMoving.cpp:5289–5344, 10269–10337`
for prefix validation and installation, including `forkAfter()` for
a borrowed prefix.

#### 3.2.2.3. In what order are retained anchors and driver outputs tried?

The caller selects and orders the starting anchors. The trace tries
the supplied starts in that order, subject to preparation checks and
available work. Each start has its own sequence of STEP attempts.

For a mapped sink, the caller can first try same-Tile retained connections
and short Forward searches, reserve work for driver Takeoffs or try a
driver output before a deeper retained search. A retained-only request
does not fall back to the driver.

During fixed endpoint recovery in Moving Destinations, the free trace
from retained branches can spend its Landing allowance before checking
occupied branch Takeoffs. If the mapped driver then fails with Landing
work left, use that remainder for the skipped Takeoffs. The exact
JUMP must lead to the mapped input and every displaced connection
must have a replacement before the branch takes ownership.

A held input can also run out of Forward work on the free branches.
If the driver probe leaves work and its reverse Landing check exhausted
the incoming paths, use the DSTs it reached to select occupied branch
Takeoffs. Only use that result while the leases remain unchanged.
A retained DST can feed an arrival that the mapped driver cannot reach
directly. Prove the suffix and the owner's replacement under the same
remaining limits. Regression 7.21 covers both cases.

The caller can divide the remaining work among starts and skip anchors
that are no longer valid. The first accepted start in a pass wins; the
trace does not compare every successful route to find the shortest one.

**Locations.** `visitForwardToPlacement()` iterates over starts in
`TraceRouteForward.cpp:384–473`. In `RouteMoving.cpp:2646–2701, 2803–2895`,
the mapped-sink caller prepares the work allowance and runs the short and
deeper passes. `RouteMoving.cpp:4296–4309, 4648–4674` covers the driver
reserve, Takeoff ordering and retained-only stop.

### 3.2.3. Checks at the current Crossbar

**Problem.** Decide whether the current arrival can finish the route or
serve as the starting point for another departure.

**Solution.** The trace first checks the available stack space, search
budget, cancellation state and expansion allowance. It registers
the Tile visit and rejects a disallowed reentry. Consecutive steps within
one Tile do not register a new Tile visit at every node. An exact join can
also reach a Tile already held by the route being joined.

The trace checks the Crossbar state against the current leases, or against
the projected state when requested by the caller. An occupied arrival
normally excludes a continuation. A root supplied by the caller and an
exact join require separate ownership checks.

The trace offers an exact match to the caller (§3.2.6) or checks whether
it can request Landing for a sink (§3.2.3.1). It does this **before**
checking the depth needed for another departure. The last permitted
arrival can therefore finish a route even if it cannot extend it.

If the route is incomplete and the arrival permits another departure,
the trace checks transit restrictions and the remaining STEP depth
before requesting exits. A reserved input LOCAL can serve as a terminal
but not as an intermediate node for a non-root continuation.

**Locations.** `visitAllFastForward()` checks visits, occupancy, completion
and depth in `FastForwardSearch.cpp:333–419, 431–582`. See
`RouteEndpoints.cpp:107–114, 125–128` for `canContinueIn()` and
`blocksReservedTransit()`.

#### 3.2.3.1. When to request Landing

**Problem.** Should the trace try to connect the input from the current
arrival or look for another departure?

**Solution.** At an eligible arrival the trace first tries direct Landing
in the current Crossbar. Failure rules out only that local connection.
A terminal-only arrival must finish here or backtrack.

For a mapped input, the trace can next request Landing from the current
anchor if the caller supports it, the node is eligible and work remains.
The anchor must be within five Tiles of the destination on **each**
axis (`|Δx| ≤ 5` and `|Δy| ≤ 5`). For a sink at `(20,20)`, `(15,15)` is
inside the window and `(14,20)` is outside. The initial driver LOCAL
can qualify even before the first JUMP.

Proximity makes it worth trying to complete the route from this anchor.
It does not prove that the input is reachable or grant five more JUMPs.
If the request does not apply, ordinary departure checks follow unless
the arrival is terminal-only. If the request fails, §3.2.8.2 determines
which alternatives remain.

**Locations.** `src/fpga/Wire.h:24` sets `ROUTE_DIRECTION_SWITCH_DISTANCE`;
`FastSearch.cpp:370–374` checks the window in `withinSearchWindow()`.
`FastForwardSearch.cpp:402–419, 490–560` orders the checks.
`finishApproach()` in `TraceRouteForward.cpp:303–329` invokes the
approach callback.

### 3.2.4. Finding outgoing SRCs in the Crossbar

**Problem.** Find a usable departure from the current node without
discarding a possible connection to a terminal LOCAL.

**Solution.** The trace considers the following options in order:

1. Directly reachable SRCs, in heading order. If the starting node is
   itself an SRC, the trace can depart from it directly.
2. Eligible terminal LOCALs where Landing can finish the route.
3. Indirect SRCs reached through intermediate LOCALs and JOINTs.

For each departure, the trace keeps the path to the SRC while it tries
the outgoing JUMPs. If none succeeds, it can try another departure.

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
contains `depart`, the terminal callback, `visitAllForwardCrossbarPaths` and
the call to `visitAllDedicatedOutputs()`. `depart` invokes `follow_jump()`
before returning to the Crossbar search. `tryLocalTerminal()` is defined
in `TraceRouteForward.cpp:333–364`. See `LocalSearch.cpp:1239–1279, 1773–1797`
for the relay search and `visitAllLocalForward()` dispatch.

### 3.2.5. Following outgoing JUMPs

**Problem.** Determine which physical destinations of a visited SRC can
extend the route.

**Solution.** Each outgoing JUMP connects the SRC to a specific Tile
and DST. The trace considers these destinations individually. Rejecting
one does not discard the other destinations of the same SRC.

The trace checks the target against the overshoot limits, any restriction
to terminal connections and the remaining depth. If placement bounds are
active, it narrows them for this JUMP and rejects an empty result. When
the last JUMP must reach a mapped anchor, its target must be one of the
specified terminal Tiles.

An occupied target DST normally excludes the JUMP. An exact join may
reach the occupied DST of the route being joined. A JUMP back to the
current arrival DST in the same Tile is rejected.

A caller inspecting transit can accept the target, reject it or ask the
trace to expand it (§3.2.7). For an exact join, a different DST at the
last permitted depth cannot finish the route and can request a deeper
attempt.

**Locations.** `FastForwardSearch.cpp:631–939` defines `follow_jump` and
`follow_target`. `visitAllForwardJumpTargets()` in `FastSearchDevice.cpp:28–53`
enumerates the physical targets.

### 3.2.6. Joining a fixed anchor

**Problem.** Connect the starting endpoint to a specified Tile and DST
without claiming resources already owned by the adjoining route.

**Solution.** The caller specifies the exact Tile and DST that the
prefix must reach. At that arrival, the caller can inspect the prefix
before accepting it. A refusal rejects this prefix, not the anchor
itself. Another path to the same anchor may be accepted.

The adjoining route can still own the requested DST. Permission to
reach that DST does not transfer its ownership or permit transit
through other occupied nodes.

If completing the join requires the caller to inspect the combined route,
the trace suspends its temporary leases before invoking the completion
callback. The caller can then check the prefix and the adjoining route
against the live resource state. The join succeeds only if the required
callbacks accept it.

**Locations.** `FastForwardSearch.cpp:349–359, 389–419` compares the arrival with `join_tile` and `join_dst` and invokes
`accept_join` and `finish_join`.

#### 3.2.6.1. What if routing already exists on both sides?

When the caller retains both ends of a route, only the detour between
them is missing.

```text
Driver ═════ A ───────────── B ═════ Sink
       prefix    Forward →     tail
                 new detour
```

For an eligible preemption cut, the caller identifies the retained
prefix ending at `A` and the downstream tail beginning at `B`. The new
detour must connect these two distinct DSTs.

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
`replacePreemptionVictims()`. `visitAllReplacementPaths()` builds the projected
state and runs Forward in `FastSearchReplacement.cpp:29–221, 392–464`.

#### 3.2.6.2. Borrowing an existing terminal connection

When moving a sink, the caller can reuse a leased input connection
instead of constructing a new terminal from the reached DST.

```text
Driver ═══ A ───────── B ═══ optional JOINTs ═══ input LOCAL
             Forward →       borrowed terminal
```

The existing local path must connect the exact reached Tile and DST
to the requested input pin. The caller verifies the path, its leases
and their owners. The owning routes must be complete, have the same
physical source and have neither endpoint moved.

The caller appends the terminal as shared wiring without transferring
its resource ownership. This is local terminal reuse, not preservation
of an arbitrary multi-Tile downstream tail.

**Locations.** `RouteFanouts.cpp:2225–2378` defines `borrowCompleteTerminal()`.
`sinkMoving()` checks for a borrowed terminal in `RouteMoving.cpp:8389–8408`
and installs the route in `RouteMoving.cpp:10269–10337`.

#### 3.2.6.3. Takeoff: supplying the missing prefix

**Problem.** A path already leads from `B.DST` to the sink. How can the
driver feed that path without rebuilding it?

```text
Driver output LOCAL ───────── B.DST ═════════ input LOCAL
                     Takeoff         existing suffix
```

**Solution.** Takeoff connects an eligible driver output to the exact
arrival where the existing suffix begins. Reaching another DST in the
same Tile would leave the two parts disconnected. The caller checks
the new prefix against the suffix at the join (§3.2.6).

From a free output, Takeoff must provide the first JUMP as well as any
remaining path to the join. If the caller has already admitted that
JUMP, only the path from its arrival to the join is missing. The busy
arrival of a preempted Takeoff still belongs to the previous route
until commit, so the new route must account for that lease when it
takes ownership.

**Locations.** `visitTakeoff()` in `RouteEndpoints.h:1128–1134` dispatches
the [Takeoff](routing_3_04-takeoff_route.md) requests. In
`RouteAnchorJoins.cpp`, `takeoff_detail::joinFree()` (805–855) starts
a bounded Forward search from eligible outputs to the specified Tile
and DST. `joinDirect()` (857–863) restricts it to one JUMP. For an
authorized occupied departure, `joinNearby()` (988–1043) continues
from the first arrival with the departure resources held.

### 3.2.7. Trying a successor and backtracking

**Problem.** How can the trace try one successor without losing the
prefix it will need if that choice fails?

**Solution.** Suppose the prefix ends at `A.DST` and the trace selects
`A.DST → A.SRC → B.DST`. It holds the path to `A.SRC` and the JUMP
while it tries the continuation from `B.DST`. Both consume depth.
If the caller requires approval of the first JUMP, the trace must
obtain it before continuing.

The attempt at `B.DST` uses the remaining depth and work, the narrowed
placement bounds and any terminal restrictions for this JUMP. If it
fails, the trace discards the extension to `B.DST` but keeps the path
to `A.SRC` while trying other targets of that SRC. If none succeeds,
it releases the path to `A.SRC` and can try another departure from
`A.DST` while work remains.

**Locations.** `FastForwardSearch.cpp:677–932` contains `follow_target`,
including `advance`, which calls `visitAllFastForward()` recursively,
and the cleanup of rejected paths.
`TraceRouteForward.h:38–114, 252–265` defines `LeaseScope` and `ForwardStep`.

### 3.2.8. Landing: supplying the missing suffix

**Problem.** The driver already feeds the end of the traced prefix.
What connection is still missing?

```text
Driver output LOCAL ═════════ B.DST ───────── input LOCAL
                     prefix           Landing
```

**Solution.** [Landing](routing_3_03-landing_route.md) connects the
**exact end of the prefix** to the requested input LOCAL. A suffix
starting at another DST in the same Tile would not carry the signal
from `B.DST`. The trace keeps the prefix while the caller checks the
completed route. For a moving sink, the caller must also accept the
placement (§3.2.8.4).

**Locations.** `FastForwardSearch.cpp:430–548, 959–966` handles `try_terminal`,
the approach and the local terminal callback. Direct Landing uses
`visitLanding()` with `LandingArrival`; see `appendReachedLanding()` in
`RouteEndpoints.cpp:136–204` and `tryLocalTerminal()` in
`TraceRouteForward.cpp:333–364`. `RouteMoving.cpp:9202–9216` installs
the moving-sink acceptance callback.

#### 3.2.8.1. Direct Landing and Landing from an anchor

Direct Landing supplies a terminal path within the current Crossbar,
starting at the reached DST or a free, unleased LOCAL. The terminal
wires must fit the remaining depth.

Landing from an anchor can supply a longer suffix to a mapped input.
For example, if the input can be fed only from a particular ingress,
the suffix must connect the anchor to that ingress and then reach the
input. The prefix does not have to reach the ingress on its own.
Landing must still satisfy its own limits. The conditions for requesting
each form of Landing are described in §3.2.3.1.

**Locations.** The fixed-sink callback in `RouteDesign.cpp:2496–2577`
calls `visitLanding()` with `LandingAnchor`. `proveExactLanding()` in
`RouteAnchorJoins.cpp:757–803` implements this request with a bounded
Backward search from the mapped input to the exact anchor. The moving
connection uses the same resolver through `ground_from` in
`RouteMoving.cpp:2422–2482`.

#### 3.2.8.2. Continuing or backtracking after unsuccessful Landing

The following rules apply after Landing **from a nearby anchor** fails,
not after a direct local attempt alone (§3.2.3.1). The alternatives
depend on the current node and the remaining targets:

- **Initial driver LOCAL.** No first JUMP has been chosen. The trace
  can still try a departure from the driver.
- **Reached DST with a fixed sink.** The trace normally backtracks
  and tries a different prefix rather than extending this one.
- **Moving connection with several mapped targets.** If some targets
  are outside the window, the trace can still advance towards them.

Even when all mapped targets are inside the window, a moving connection
may retain one restricted option at a DST: a direct departure to a
mapped terminal Tile.

```text
current DST → direct SRC → JUMP → mapped terminal Tile
```

The departure cannot use an intermediate JOINT or LOCAL. The next
arrival is terminal-only: it must finish there or backtrack. It cannot
request completion from another nearby anchor or resume ordinary
inter-Tile transit. This option is unavailable if the caller forbids
departure or the relevant work allowance is exhausted.

**Locations.** The fixed callback in `RouteDesign.cpp:2496–2577` and
`reverse_on_approach` in `RouteMoving.cpp:2536–2573` return the approach
results. `FastForwardSearch.cpp:528–548` allows the restricted departure
only for `moving_destination` with a DST, mapped terminal Tiles and a
plain `failed` result. Neither `failed_without_departure` nor budget
exhaustion qualifies. See `FastForwardSearch.cpp:677–737, 864–878,
992–1021` for the target and continuation checks.

#### 3.2.8.3. Landing from a retained branch

A retained branch can already supply the signal at an eligible DST.
The caller can request Landing from one of these still-leased arrivals
without first extending a Forward prefix towards the sink. The new
suffix must attach to the selected branch without claiming its arrival
a second time.

The caller groups retained anchors into same-Crossbar, nearby and remote
candidates. The **12-Tile** radius used to group nearby retained anchors
is independent of the five-Tile completion window for an active trace.

**Locations.** `join_retained_landing()` in `RouteMoving.cpp:3717–3926`
selects the retained anchors and requests Landing from the mapped input.
The implementation can search Backward to a retained anchor or, on a
wider retry, use a six-hop Forward search from eligible nearby anchors.

#### 3.2.8.4. Accepting or rejecting a reached sink placement

For a moving sink, a successful terminal probe supplies a candidate
connection, not an accepted placement. The trace suspends its temporary
leases and offers the caller the route and its anchor.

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

When changing the internal path could help, the trace excludes one
relay of the rejected chain at a time and tries another local path to
the same SRC. This retry does not repeat the search for unrelated
departures.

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
`depart` and the `DepartureResult::change_path` relay retries in
`visitAllForwardCrossbarPaths`. See
`LocalSearch.cpp:1239–1279, 1773–1797` for the Forward relay search.

### 3.2.10. Search completion and failure

**Problem.** Return the accepted route or distinguish an unsuccessful
alternative from a cutoff, exhausted work or cancellation.

**Solution.** The trace retains the accepted route fragments in signal
order and the endpoint information while temporary search leases
unwind. A sink result includes the accepted terminal wires. An exact
join result ends at the specified DST; any retained tail remains with
the caller (§3.2.6.1).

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
prefix reaching a DST from another Tile and identifies the last arrival.
This prefix is not a successful route.

Exhausting a branch allowance ends that continuation. Exhausting the
work budget for a start ends its remaining attempts. The caller can
still try another start if the connection has work left. An explicit
stop request prevents further attempts.

A timeout invalidates the result and clears the partial prefix, its
endpoint and any route fragments owned by the trace. The caller can
distinguish a timeout from work exhaustion and inspect the total work
consumed across the STEP attempts.

**Locations.** `TraceRouteForward.h:140–167` defines `partial_anchor`,
`partial_dst`, the status flags and counters. `FastForwardSearch.cpp:372–386, 402–419, 443–489, 560–582`
handles work limits, joins, terminal rejection and depth cutoff.
`RouteEndpoints.cpp:136–204` appends terminal wires. `TraceRouteForward::visitForward()`
finalizes `success`, `timed_out`, `budget_exhausted` and `cancelled`
in `TraceRouteForward.cpp:272–297`. `visitForwardToPlacement()` combines
work across starts in `TraceRouteForward.cpp:427–473`.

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
Before searching for a new placement, the caller removes this disconnected
binding inside the move checkpoint and releases only the leases that
no surviving owner needs. The trace must reach `B` from a valid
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
