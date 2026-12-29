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

**Locations.** `TraceRouteForward.h`, `RouteEndpoints.h`,
`RouteEndpoints.cpp` (`canProbeSink()`, `appendTerminal()`),
`RouteAnchorJoins.cpp` (`searchFreeTakeoffAnchor()`).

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

**Locations.** `TraceRouteForward.cpp` (`TraceRouteForward::run()`),
`TraceRouteForward.h` (`ForwardPass`, `ForwardStep`),
`FastForwardSearch.cpp` (`fastForwardSearch()`).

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

**Locations.** `FastForwardSearch.cpp` (`fastForwardSearch()`),
`RouteEndpoints.cpp` (`canContinueIn()`, `blocksReservedTransit()`).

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

**Locations.** `FastForwardSearch.cpp` (`searchForwardCrossbar`,
`depart`, `tryLocalTerminal()`, `followDedicatedOutputs()`),
`LocalSearch.cpp` (`localForwardSearch()`).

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

**Locations.** `FastForwardSearch.cpp` (`follow_jump`, `follow_target`),
`FastSearchDevice.cpp` (`visitForwardJumpTargets()`).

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

**Locations.** `RouteAnchorJoins.cpp` (`searchFreeTakeoffAnchor()`),
`FastForwardSearch.cpp` (`fastForwardSearch()`, `finish_join`).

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

**Locations.** `FastForwardSearch.cpp` (`follow_target`, `advance`,
`fastForwardSearch()`, `LeaseScope`).

### 3.2.8. Connecting the forward path to the sink

**Problem.** Complete the route at a suitable arrival and determine
whether the caller can accept the resulting connection.

**Solution.** At an eligible Tile, `RouteEndpoints::appendTerminal()`
offers a reached DST to the sink callback or a free, unleased LOCAL to
the local terminal callback. It checks that the returned wires fit the
remaining depth before appending them in order. A terminal-only arrival
cannot use the terminal connection to resume ordinary inter-Tile transit.

For a mapped sink the trace probes the specified terminal Tiles. Within
the approach window it can also request a reverse Landing from the
current arrival. `finishApproach()` reports whether the route connected,
whether Forward transit should continue or whether the attempt failed.

A failed Landing normally ends this alternative. When routing from a
moving placement towards a mapped sink, a DST may still offer a direct
departure to a mapped anchor. The trace then excludes indirect departures
and restricts the next JUMP to a terminal Tile. Landing construction is
described in [3.3. Landing route](routing_3_03-landing_route.md).

For a moving sink, a successful terminal probe supplies a candidate
connection. The trace suspends its temporary leases and calls
`commit_reached_sink` with the route and anchor. The caller checks the
placement and its other required connections against live resources.

If the caller rejects the candidate, the trace removes the terminal wires
and restores the previous anchor ownership. It can resume only if the
temporary leases can be restored, the arrival has not changed ownership
and the search has not been stopped.

At a moving-sink DST with no direct SRC or JOINT exit and no free transit
SRC, the trace can try another placement slot before leaving the arrival.
It does so only if the preceding probe consumed a placement attempt and
another attempt remains. Otherwise ordinary departure ordering applies.

**Locations.** `FastForwardSearch.cpp` (`try_terminal`, `finishApproach()`,
`tryLocalTerminal()`), `RouteEndpoints.cpp` (`appendTerminal()`),
`RouteMoving.cpp` (`sinkMoving()`).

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

**Locations.** `FastForwardSearch.cpp` (`depart`, `follow_target`,
`searchForwardCrossbar`, `markDeadend()`, `canFinishJump()`),
`LocalSearch.cpp` (`localForwardSearch()`).

### 3.2.10. Search completion and failure

**Problem.** Return the accepted route or distinguish an unsuccessful
alternative from a cutoff, exhausted work or cancellation.

**Solution.** An accepted terminal leaves its wires appended to the
Forward path. An accepted exact join leaves the prefix ending at the
specified DST without appending the adjoining suffix. The trace retains
the accepted fragments and endpoint information while the temporary
search leases unwind.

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

**Locations.** `TraceRouteForward.cpp` (`TraceRouteForward::run()`),
`TraceRouteForward.h`, `FastForwardSearch.cpp` (`fastForwardSearch()`),
`RouteEndpoints.cpp` (`appendTerminal()`).
