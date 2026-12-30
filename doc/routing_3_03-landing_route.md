## 3.3. Landing route (test family 3)

Landing is the input end of a route. It connects an arrival to a LOCAL
mapped to the destination input. The router can build this suffix from
either end, but it always stores the wires in signal order, toward the
input.

### 3.3.1. Landing interface

**Problem.** The router needs a path to a LOCAL mapped to the destination
input. A free path from a DST to that LOCAL does not by itself prove
that the source can reach the DST or that a retained prefix can use it.

**Solution.** Call `visitLanding(target, start, limits)`. The target
describes the input, the start describes what is already known about
the route, and the limits bound the work. The start type determines
the result at compile time. There is no search-mode argument.

For example, if [Forward](routing_3_02-forward_trace.md) has reached
a particular DST, the following call asks whether that exact arrival
can reach one of the mapped input LOCALs:

```cpp
auto join = visitLanding({to, pins, reserved_joints},
                         LandingAnchor{.tile = arrival, .node = dst});
```

Here `to` is the input Tile, `pins` is its mapped LOCAL mask and
`reserved_joints` protects the other packed inputs. The default limits
derive depth from distance. A caller sharing a search allowance passes
its remaining work in the third argument. Only `join.success` proves
the connection; the caller can then use `join.fragments`.

| What is known at the start | What `visitLanding()` establishes |
| --- | --- |
| `LandingArrival`: a reached LOCAL or DST with a terminal resolver | The target borrows the resolver and the current path. The call returns `true` after appending a legal suffix; rejection leaves the path unchanged (§3.3.2). |
| `FreeLandingIngress`: a source hint and a continuation | The call lends each eligible ingress to the continuation under temporary leases. The [Backward trace](routing_3_01-backward_trace.md) still has to connect the source. The call returns `void`; the continuation records the result and can stop enumeration (§§3.3.3–8). |
| `LandingAnchor`: an exact Forward DST or source LOCAL | The returned `ReverseJoinResult` distinguishes a proved connection from a blocked candidate or an interrupted search (§§3.3.9–10). |
| `RouteAnchorOffsets`: one or more eligible retained arrivals | A successful `BackwardTakeoffRoute` identifies the matched prefix and supplies its suffix. The caller validates the prefix before attachment (§3.3.11). |

Direct and exact starts have default limits. Free ingress borrows the
enclosing trace's result, stop flag and expansion counter. A retained
search requires a depth and radius. The visitor, path and anchor data
need only remain valid for the synchronous call.

When preemption is enabled and the caller supports it, Landing can
retain evidence of an occupied connection. That evidence is not a
successful route. The router first tries free connections and can
consider a replacement only with the complete candidate path. Search
does not release another route's resources. See Route Preemption,
[§3.5.1.1](routing_3_05-preempt_route.md#3511-identifying-the-exact-conflict)
and [§3.5.1.2](routing_3_05-preempt_route.md#3512-proving-and-applying-a-replacement).

For example, a search that visits `input LOCAL`, `JOINT B`, `JOINT A`
and `DST` in that order constructs `DST -> JOINT A -> JOINT B -> LOCAL`,
followed by the input pin. `BackwardTerminalIngress` keeps the ingress
Tile and DST, the mapped pin, the nodes used for occupancy checks and the
suffix wires separate. The node list is not a wire list to append to a
route.

**Locations.** `RouteEndpoints.h:410–418, 740–828, 830–900` (ingress,
targets, starts, limits and `visitLanding()`); `RouteEndpoints.cpp:136–204`
(direct append); `RouteLanding.cpp:822–910` (free ingress);
`RouteAnchorJoins.cpp:757–803, 1538–1546` (exact and retained joins);
`RouteDesign.cpp:2534–2576, 2785–2817` (fixed Forward proof and handoff).

### 3.3.2. Direct Landing inside a Crossbar

**Problem.** A signal may already reach the input Crossbar without
reaching the input node. A new JUMP is unnecessary if a legal local
path exists.

**Solution.** `appendLocalLanding()` removes busy LOCALs and leased pin
nodes from the requested pin mask. If the starting LOCAL is itself a
remaining pin, the helper succeeds without adding an edge. Otherwise
it cannot use a reserved starting LOCAL as a relay. `findLocalInputPath()`
checks intermediate LOCALs and JOINTs against occupancy and reservations.

The helper emits one typed `WIRE_ROUTE_EDGE` per arc, in signal order.
For `LOCAL -> JOINT -> LOCAL` it records two edges, not another copy of
the incoming connection. The first edge identifies the starting LOCAL.
The helper builds the local arcs; the endpoint callback supplies the
terminal appropriate to its caller.

With a `LandingArrival`, `visitLanding()` collects the callback's result
in a separate buffer. A DST must pass `canProbeSink()` before the sink callback
runs. A LOCAL needs a local-terminal callback and must have neither a
LOCAL lease nor a pin lease. Other node types cannot finish here.

The callback sees the current depth allowance. Before appending anything,
the direct resolver checks the depth of the returned wires. In terminal-only
mode, a wire with both ends at the current Crossbar is allowed. A wire
with another coordinate must be a Tile pin whose endpoints belong to
that Crossbar. A JUMP to another Crossbar therefore cannot escape through
a terminal callback.

If the suffix starts with a typed edge leaving the DST of the preceding
JUMP, the matching JUMP takes ownership of that anchor. If the path was
empty and the first edge leaves a retained DST opened by a cut, the edge
instead sets `owns_from` when `root_dst` is false. These checks match
both the Tile and the DST; the node number alone is not sufficient.

**Locations.** `RouteHelpers.cpp:109–163` (both `appendLocalLanding()`
forms); `RouteEndpoints.cpp:99–103, 118–128, 136–204` (sink eligibility,
reserved transit and append checks); `RouteEndpoints.h:387–408` (typed
edge representation).

### 3.3.3. Compact Landing entries

**Problem.** When the arrival is not yet known, several DSTs can feed the
same input. Even a single DST can have more than one connection to it.

**Solution.** With a `FreeLandingIngress`, `visitLanding()` first visits
the mapped input LOCALs, skipping leased pins. For each pin, `visitLandingEntriesByAngle()`
uses the source hint and incoming directions to order the candidate DSTs.
The incoming DST mask or the backward resolver must identify an incoming
connection. A Crossbar arc to the pin alone is not enough.

A compact entry specifies the DST and up to two JOINTs. In signal order
the three forms are:

- `DST -> LOCAL`
- `DST -> JOINT -> LOCAL`
- `DST -> JOINT -> JOINT -> LOCAL`

Check the reserved JOINTs and live occupancy for each entry. Two entries
from the same DST can give different answers if only one uses a busy
JOINT. `compactIngress()` records the DST, the pin LOCAL and the JOINTs
of that exact entry for leasing (§3.3.8). The suffix consists of a
transit wire and an input-pin wire, even when the entry uses two JOINTs.

**Locations.** `RouteLanding.cpp:39–74, 584–598` (ordering, compact
wires and `compactIngress()`), `RouteLanding.cpp:822–860` (pin and entry
selection) and `RouteLanding.cpp:527–553` (live checks and visitor).

### 3.3.4. Checking physical ingress reachability

**Problem.** A chain of dedicated LOCAL connections can reach the input
without any incoming JUMP feeding the chain. Conversely, an input with no
physical ingress on its own Tile can have one on a neighboring Tile.

**Solution.** `terminalNodesReachableFromIngress()` first records the
pins and JOINTs reachable from free physical arrivals on the target Tile.
It saves the physical blockers for diagnostics before extending the
reachable set with dedicated arrivals. A pin reached only by that
extension still needs a physical ingress somewhere along the chain.

For such a pin, `localIngressMayReachJump()` checks the component before
the typed walk begins. It follows dedicated LOCAL predecessors inside
the index window and applies the overshoot rule at Tile boundaries.
An incoming DST bit identifies a physical arrival. If the Tile has no
incoming mask, the probe can use a nonempty backward source list instead.

When the pin also has a same-Tile arrival, `TerminalSearch::run()` waits
until the first eligible step off the target Tile to ask about external
ingress. It caches the answer for that walk. This probe requires a path
that actually crosses a Tile boundary: finding the same local arrival
again would not answer the question. The probe tracks visits before and
after crossing separately.

The component check is bounded. It can stop without ruling out an
ingress, so permission to continue is not proof of a route. The typed
walk must still find usable nodes and the Backward trace must connect
the arrival to the source. Section 3.3.12 describes when the caller can
report a disconnected free ingress.

**Locations.** `RouteLanding.cpp:602–696` (physical and extended masks),
`RouteLanding.cpp:761–818` (component probe), `RouteLanding.cpp:375–406,
866–907` (deferred external check and pin selection).

### 3.3.5. Typed Landing paths

**Problem.** A dedicated input connection can pass through another LOCAL,
use more JOINTs than a compact entry describes, or lead to a DST on another
Tile. Exhausting the compact entries does not rule out such a connection.

**Solution.** `TerminalSearch::run()` supplies callbacks to the blocking
local search. Starting at the input, the search follows dedicated input
connections backward. The predecessor callback checks the Tile, node type
and node number against reachability, reservations and live occupancy. It
also checks the overshoot restriction when the path changes Tiles.

Before following a DST on the destination Tile, `triedCompactPath()`
compares the DST and the ordered JOINTs with the compact entries for this
pin. A matching path has already had its turn. A different path to the
same DST can still be useful.

`TerminalSearch::enter()` considers a DST when it has incoming sources
or an incoming DST bit and, if a depth context is present, the ingress
still has work. After the depth check it constructs the typed suffix
and calls the visitor through `visitLeasedIngress()`. It does not build
a list of all paths first. An unaccepted marked DST stops that branch
after this opportunity; an unmarked DST can have more predecessors.

The path used for the walk begins at the input. `appendNodes()` collects
the typed nodes for leasing, while `appendSuffix()` emits the arcs from
the DST toward the input and adds the pin. Unlike a compact transit,
each typed arc is represented explicitly.

**Locations.** `RouteLanding.cpp:75–97, 121–162` (path representation,
compact suppression and availability), `RouteLanding.cpp:301–351,
357–449` (`TerminalSearch::enter()` and `run()`); `LocalSearch.cpp:1629–1720`
(`visitLocalPath()`).

### 3.3.6. Reservations and marked JOINTs

**Problem.** A node can be idle but reserved for a packed input. A JOINT
can also carry a learned dead-end mark. These conditions have different
effects on an exact terminal connection.

**Solution.** Protect the LOCALs and JOINTs needed by other packed inputs.
The selected input can use its own reserved terminal resources, but this
exception does not clear a live lease. A typed path cannot use another
input's reserved LOCAL as a relay. On the destination Tile the search
uses the JOINT reservation mask prepared for the request. On another Tile
it checks that Tile's packed input reservations.

A mark in `CBState::joint_dst_deadend` describes a previous search toward
a DST. It is not a lease. For an exact compact entry, check the actual
connection from its DST through the specified JOINTs. In the typed walk,
when the search checks dead ends and has a physical JOINT mask, it skips
a marked JOINT unless the mask shows that a free physical DST can reach
it. An eligible JOINT must still pass the reservation and lease checks.
This exception does not clear the mark for unrelated transit.

**Locations.** `RouteLanding.cpp:121–162, 378–393, 426–442, 843–860`
(availability, reservations and physical JOINT mask);
`LocalSearch.cpp:1693–1713` (marked predecessor filtering);
`RouteLanding.cpp:527–546` (LOCAL checks before leasing).

### 3.3.7. STEP depth and work limits

**Problem.** A longer Landing can consume the depth needed to reach the
driver. A short Landing can also be expensive to find when many paths
share the same nodes. Depth and search work therefore need separate
limits.

**Solution.** At a typed ingress the Landing depth is `path.size - 2`.
Neither the mapped input nor the incoming DST is an intermediate node.
For example, `DST -> JOINT -> LOCAL` contributes one level. For an
external DST, this depth must be strictly below the STEP limit and the
remaining levels must satisfy `within_driver_hops()`. A same-Tile DST
does not undergo this extra driver-distance test.

The local walk also checks each predecessor before entering it. It
charges the length of the parent path against the available depth and
reserves any known minimum remaining depth. Active visits prevent cycles.
With a finite depth and no sibling-input assignment, the walk can revisit
a node by a shorter prefix: a continuation that did not fit before may
now fit.

On a later pass, if bounds are not ready, `buildDepthBounds()` examines
the free predecessor graph. It starts at physical DSTs with a lower
bound for the preceding JUMPs and propagates minimum costs toward the
inputs. An interrupted graph inspection must not turn an unexplored
path into an impossibility. The walk distinguishes three cases:

- A missing bound adds no minimum cost.
- An infinite bound excludes the node.
- A finite bound that does not fit records a cutoff, allowing a deeper
  STEP to reconsider the path.

The work limits answer a different question:

| Limit | Effect |
| --- | --- |
| Component probe | Reserves the smaller of half the fixed trace budget and half the remaining expansions for tracing. The probe uses at most `full_search_states_per_hop` of the remainder and charges the shared counter. |
| Typed walk for one pin | Starts with `full_search_states_per_hop * searchHopLimit(ROUTE_DIAGNOSTIC_RADIUS)`. Running out ends this walk without by itself setting the shared expansion-limit flag. |
| Shared expansions | `enter()` charges each entered state. If called with no expansions left, it sets `expansion_limit_reached` and stops the search. |
| Local traversal budget | Checks states, stack space and time. It pauses its own timer while a DST callback runs a nested trace. |

A cutoff is evidence that more depth could help. Spending a work
allowance is not evidence that a longer path exists or that the input
is disconnected.

**Locations.** `RouteLanding.cpp:166–290, 866–892` (building and applying
bounds), `RouteLanding.cpp:301–351, 357–375, 411–449` (depth and work
callbacks), `RouteLanding.cpp:763–801` (component allowance);
`LocalSearch.cpp:1629–1691` (prefix lengths, cycle checks and nested
search budget).

### 3.3.8. Leasing the active Landing path

**Problem.** The continuation can start another routing operation before
it knows whether the selected Landing will be used. If the terminal path
still appears free, Takeoff can try to use the same resources.

**Solution.** Keep the nodes of the candidate together with its suffix.
Before continuing the trace, lease the input LOCAL, the intermediate
nodes and the ingress DST. Use the busy mask for each node's type on its
own Tile. A LOCAL and a JOINT with the same number are different resources.

`visitLeasedIngress()` checks every node before claiming any of them.
The continuation runs with the entire Landing leased. Nested searches
therefore see this path as busy. The recursive trace leases its own hops
separately.

Placement approval must see live occupancy. `TracePathLeases::withLiveLeases()`
releases the current scope before its parents and suspends the temporary
driver occupancy changes. If approval fails, recover the parents first.
The Landing scope then reapplies the driver view to the current state
and checks every typed busy bit before reacquiring any node. If a node
is now busy, the search cannot resume with that Landing.

On callback exit, the lease scope releases any remaining temporary
claims. Acceptance preserves the selected route fragments, not a second
set of temporary claims on the route.

**Locations.** `RouteLanding.cpp:454–524, 527–580` (driver view,
terminal lease scope and `visitLeasedIngress()`); `RouteEndpoints.h:363–380`
(`TracePathLeases::withLiveLeases()`).

### 3.3.9. Screening arrivals for a reverse join

**Problem.** A Forward prefix can stop short of a mapped input. Searching
every possible input path first can spend the available work on DSTs
that the prefix cannot reach. Conversely, reaching a DST in a short
Forward probe does not establish a legal terminal path.

**Solution.** With a `LandingAnchor`, `visitLanding()` searches from the
mapped input LOCALs back to that exact arrival. The anchor is a DST unless
the caller identifies it as the source LOCAL. The helper prepares the
supplied reverse index or obtains one from the device. A negative maximum
depth selects ten times `fastSearchStep()` for this pair of coordinates.

The join uses one state allowance for Forward screening and Backward
proof. `reverseFastSearchToAnchor()` first checks the target visit. A
same-Crossbar anchor DST is already a known arrival; a source LOCAL is
not. At each STEP the join proceeds as follows:

1. If the anchor is inside the sink window or the requested maximum
   depth is at most three, try the initial known arrival and look for
   additional target DSTs with short Forward searches. Screening grows
   only to the current STEP, up to two levels on a compact pass or four
   otherwise. Each probe can use at most half the remaining states,
   rounded down but allowing one state when only one remains.
2. When the set of known DSTs grows, test their compact terminals at
   the screening depth. Test typed paths to those arrivals with the
   full STEP allowance. The exact typed search stays in the target
   Crossbar and rechecks the actual resources.
3. On deeper STEPs, retry known arrivals as appropriate. Then try free
   compact entries without restricting them to the screened set. If
   permitted by the anchor's departure options, a normal pass can also
   search unrestricted typed paths.

A **compact pass** skips unrestricted typed paths, not typed paths to
known arrivals. It also skips the final occupied compact probe. On a
normal pass that probe runs only after free search fails and only while
work remains. A blocked candidate found there is not a free connection.

**Locations.** `RouteAnchorJoins.cpp:284–312, 588–631` (root and entry
selection), `635–738` (`exact_arrivals()` and `search_depth()`),
`757–803` (`proveExactLanding()`); `RouteAnchorJoins.cpp:196–280`
(`visitTypedLandingEntries()`).

### 3.3.10. Proving the exact join and charging STEP

**Problem.** Reaching the anchor's Tile does not prove that its LOCAL or
DST can drive the required departure. Even a legal terminal path can
consume the last level needed for an incoming JUMP.

**Solution.** Exact and retained joins share `compactLandingDepth()`
and `visitCompactJoin()`. The first counts one level per JOINT. After
the search admits an entry, the second leases the input LOCAL, the DST
and any JOINTs in the state being searched. The leases last through
the recursive join and are released on return. Free ingress uses the
lease scope in §3.3.8 because placement can suspend and restore it.

A direct `DST -> LOCAL` costs zero intermediate levels. If the ingress is the
anchor DST itself, the suffix can finish there without another JUMP.
Otherwise the join must leave room for an incoming JUMP.

For example, `DST -> JOINT A -> JOINT B -> LOCAL` uses two levels.
With a STEP of two and a different anchor, the search has reached the
DST but cannot follow the incoming JUMP. It charges that DST once and
records a cutoff without starting the Backward trace. When the JUMP fits,
the trace itself charges the DST. Regression 3.22 checks this boundary.

For a typed entry the local walk counts the edge into the DST, but the
depth handed to `traceFromLanding()` counts only intermediate nodes.
The typed search reserves one JUMP when the anchor is on a different
Tile or is a source LOCAL. The continuation uses the same root budget
and the depth already spent on Landing.

At an incoming JUMP the join checks the source Tile and the connection
from the **specified anchor node** to the proposed SRC. A direct or
JOINT-mediated departure costs one JUMP plus its JOINTs. When no such
connection exists, an eligible DST can instead drive `DST -> LOCAL -> SRC`
and the JUMP, at a cost of two levels. This relay is not a fallback for
a source LOCAL, a busy anchor or a busy SRC.

The reverse walk enforces the reverse index's search window where
applicable. It restricts overshoot toward the anchor, with a sink-window
exception when the anchor and both ends of the JUMP are inside that
window. If the caller supplies a Forward origin, both ends must also
respect the original corridor and the JUMP must respect the Forward
overshoot rule. The optional departure check records whether the search
inspected the previous Forward hop and whether it was interrupted.

Before reporting success, the join marks graph arrivals and validates
the route's combinatorial visits. It records a blocked Takeoff bridge or
a reachable occupied terminal separately from successful fragments. A
stopped, unsuccessful search discards these blocked candidates because
it may have missed a free entry. Expiry of the root timer also invalidates
a successful candidate.

**Locations.** `RouteAnchorJoins.cpp:33–127` (limits, departure check
and `traceFromLanding()`), `196–280, 615–629` (typed depth),
`339–412` (completion and bounds), `418–535` (departure and Backward
callbacks), `539–584` (compact STEP boundary), `739–750, 787–802`
(stopped and expired searches).

### 3.3.11. Landing from retained branches

**Problem.** A source-connected branch can already reach the destination
Crossbar or pass closer to it than the driver. Rebuilding its incoming
path would duplicate a connection that the net already owns. Conversely,
finding a wire on the same net does not establish that the wire is an
eligible fork.

**Solution.** Search against the retained arrivals supplied by the caller.
An anchor identifies a Tile and a DST. Its associated identifier tells
the caller which retained prefix the new suffix can use. A coordinate
alone cannot identify the fork.

#### 3.3.11.1. Selecting and reaching an anchor

A retained DST on the destination Crossbar can feed the input without
another incoming JUMP. For remote anchors, start at the mapped input
and search backward. The nearest retained arrival can guide the search
without excluding other eligible arrivals.

`visitLanding()` borrows a `RouteAnchorOffsets` map from the caller.
A single retained arrival is a one-entry map. Unlike an exact Forward
anchor, each entry identifies a prefix that can be extended or shared.
In the anchors-only search, a compact Landing is tried first. If it does
not finish the search, the caller has not supplied a separate state view
and the pin remains free, the search can also try typed Landing entries.
The typed ingress and the remaining physical trace share the same
allowance.

The retained search checks an exact arrival before continuing toward
another predecessor. A match can therefore finish the last STEP without
requiring room for another JUMP. For remote alternatives the Backward
trace can reserve work for other direct predecessors instead of spending
the whole allowance on the first branch.

The way the suffix records ownership depends on the state of the
arrival:

- An occupied retained DST stays leased by the prefix. A compact suffix
  starts with a fork and does not own the DST. A typed suffix leaves
  `owns_from` clear on its first edge.
- In the anchors-only predecessor callback, an opened DST can instead
  become an owned transit or the owned start of a typed edge. A suffix
  cannot borrow an occupied DST and use that same DST again farther
  along the path.

The search checks the candidate's combinatorial visits before accepting
it. When the caller supplies an acceptance callback, reaching an anchor
is still provisional: the caller can reject the connection and let the
search continue.

**Locations.** `RouteAnchorJoins.cpp:1285–1297, 1369–1438, 1455–1534`
(anchor lookup, ownership and compact or typed ingress),
`RouteAnchorJoins.cpp:1538–1546` (single and multiple anchors);
`FastBackwardSearch.cpp:420–466, 630–675, 1031–1056, 1109–1126`
(retained bounds, acceptance and work sharing).

#### 3.3.11.2. Retrying a retained Landing during Moving

Moving considers only supplied DST anchors that are still busy. It
selects them separately for each destination Tile:

- A same-Crossbar probe requires an anchor on that Tile.
- A short detour excludes that Tile and looks for a nearby anchor.
  For a held fanout, the selected set can also include remote detours
  once the nearby eligibility check passes.
- A remote probe selects anchors outside the retained Landing radius.
- A typed probe skips pins with a usable free compact entry.

For a short detour or remote probe, the closest eligible anchor supplies
the source hint. The hint does not replace the anchor set.

Moving has two ways to search the selected arrivals. The general
anchors-only call passes the retained map to `visitLanding()` with the
Moving source depth and the remaining docking work. A bounded probe instead configures
`TraceRouteBackward` directly. Its allowance is the smaller of the
remaining docking work and the following limit:

- For a short detour or short return, `full_search_states_per_hop`.
- For other bounded probes, `2 * initial_moving_placement_states`.

The initial expansion cap cannot exceed `full_search_states_per_hop`.
The allowance covers the retries as well as the first attempt.

For a held fanout detour with more than
`full_search_states_per_hop / 16` states available, Moving first scans
the ingresses with half the allowance and that smaller expansion cap.
This gives later ingresses a chance before deepening the first approach.
Moving deducts the work already spent. If the scan fails, a deeper
probe is warranted only if the expansion limit was reached or the scan
used at least the initial cap. The typed Landing walk itself can spend
that much work. Without the initial scan, Moving goes directly to the
ordinary bounded probe.

A short return allows four levels, enough for three JUMPs and one
intermediate node. A short detour normally allows two levels, or four
for a held fanout detour. Further attempts depend on the failed search:

- If the Backward trace saw an anchor beyond the original overshoot
  allowance, retry with the wider corridor. For a short detour with a
  held input, this retry allows four levels.
- For a moving fanout on a short detour with a retained arrival on the
  sink Crossbar, try a four-level Backward return with ordinary
  overshoot. This attempt does not require a previous wider retry.
- For a moving fanout on a short detour that qualified for the wider
  retry, a failed reverse search can lead to a Forward search from
  nearby retained starts. It uses the wider corridor and a six-hop cap.
  Each start must pass the eligibility check and lie within the direction
  switch window of the sink. If a separate Forward expansion limit is
  active, the attempt must fit both allowances.

These attempts share the remaining work and respect cancellation. Moving
deducts the work actually spent from the docking budget. For a short
detour it records a wider retry separately from an unsuccessful search
that consumed the entire allowance.

A retained join must finish at an anchor and return a nonempty suffix
ending in a Tile pin. Moving replaces that pin with the mapped endpoint
and leases the suffix with `commitPreparedRoute()`. For a nonzero prefix
length, Moving then checks that the selected storage still exists,
contains at least that many wires and reaches the selected Tile and DST
at the requested position. A failed check releases the suffix leases.

There are two ways to attach a retained suffix:

- **The repaired binding owns the prefix.** Truncate the binding if it
  extends past the selected arrival. If truncation fails, release the
  suffix leases. Otherwise `leaseRebuiltArrival()` reconciles the arrival
  with the first suffix wire, and Moving appends the suffix in place.
  Forking from the binding being replaced would lose the parent.
- **Another branch owns the prefix.** Insert `forkAfter()` for the last
  retained wire and attach the suffix as a separate binding. The original
  branch keeps the shared arrival.

Both paths register the resulting route on its Tiles. Moving then marks
progress, clears the task's search state and invalidates the cached
fanout branch indexes.

**Locations.** `RouteMoving.cpp:3721–3802` (retained arrivals and pin
selection), `RouteMoving.cpp:3804–3869, 3870–3942` (bounded Backward
trace, wider retry, alternatives and suffix lease),
`RouteMoving.cpp:5289–5344` (prefix validation, attachment and cleanup).

### 3.3.12. Landing completion and failure

**Problem.** Reaching an ingress, stopping a search and accepting a route
are different events. A failed search can also leave a useful fragment
that must not be installed as a route.

**Solution.** For a direct arrival, the Boolean result reports whether
the suffix was appended. For a join, check `success` before using the
returned fragments. For free ingress, inspect the continuation's result:
a stop request ends enumeration without implying acceptance. If the continuation
rejects an ingress without stopping the search, try the next candidate
against the current occupancy. The caller attaches an accepted suffix
to the route.

#### 3.3.12.1. Interpreting an unsuccessful search

| Observation | Interpretation |
| --- | --- |
| A possible free ingress | The terminal search has not ruled out an arrival. The source may still be unable to reach it. |
| `free_terminal_ingress_disconnected` | The free-ingress checks ruled out a connection under their search conditions. A path through occupied resources may still exist. |
| A depth cutoff | A longer path may fit a deeper STEP. |
| `expansion_limit_reached` | The shared search allowance was exhausted. This is not a connectivity result. |
| A local work limit or cancellation | Exploration can stop without proving disconnection or setting the shared expansion-limit flag. |

The free-ingress resolver distinguishes the absence of a possible
ingress from rejection by a continuation. A compact
entry can establish a possible ingress when it reaches the continuation.
An eligible typed walk can establish that possibility before the walk
has found a usable suffix.

After the compact pass, success or a stop returns immediately. At the
end of the typed pass, `visitFreeLanding()` sets
`free_terminal_ingress_disconnected` only when all four conditions hold:

- No LOCAL predecessor was excluded by the corridor.
- Neither a compact continuation nor an eligible typed walk established
  a possible ingress.
- There is no depth cutoff in the current depth context.
- `searchStopped()` is false.

**Locations.** `RouteLanding.cpp:301–351, 357–449`
(`TerminalSearch::enter()` and `run()`), `RouteLanding.cpp:822–910`
(`visitFreeLanding()` and free-ingress result);
`RouteAnchorJoins.cpp:739–750, 787–802` (incomplete reverse searches).

#### 3.3.12.2. Preserving diagnostic evidence

The typed walk can retain a blocked predecessor or an exhausted path
in `diagnostic_fragments`. `retainTypedDiagnostic()` keeps a longest
fragment sequence reached by the walk. It records the failure Tile and
records a DST number only when the failure node is a DST.

If the search has not succeeded or stopped and has no diagnostic
fragments, `visitFreeLanding()` asks `retainBlockedPhysicalIngress()`
to examine only pins outside the extended reachable set. It can
reconstruct a suffix to a recorded physical blocker. This diagnostic
walk can reach the blocker without treating it as an available route
node. It is bounded by the remaining search work and cancellation.

Diagnostic fragments explain where a search stopped. They are neither
accepted suffixes nor a list of leases to acquire.

**Locations.** `RouteLanding.cpp:99–116` (`retainTypedDiagnostic()`),
`RouteLanding.cpp:700–757` (`retainBlockedPhysicalIngress()`),
`RouteLanding.cpp:822–910` (diagnostic fallback and result).

### 3.3.13. Regression coverage

**Problem.** A successful connection alone does not show which Landing
was used or whether the search respected its limits.

**Solution.** Use the family 3 fixtures to check the relevant boundary.
The examples below identify the assertions to inspect when changing a
Landing operation. Test numbers refer to `src/tests/routing/`, not to
subsections of this chapter.

| Tests | What the assertions distinguish |
| --- | --- |
| 3.5, 3.6 | A leased predecessor or a reserved JOINT blocks a compact Landing. After release, an exact arrival can succeed without clearing the learned JOINT mark. |
| 3.7, 3.8 | A compact reverse search does work and completes the task. A short join must use the expected departure and Landing without claiming the arrival twice. |
| 3.9, 3.11 | A failed Landing need not end the parent Forward search. Exhausting the allowance and finding a later approach are separate outcomes. |
| 3.12, 3.13 | Short reverse searches must check both windows. A LOCAL relay at the anchor works only when the transit resource is available. |
| 3.20, 3.21 | A reverse join must respect the sink window. A reverse probe must not prevent a subsequent direct Landing. |
| 3.22 | At the shallow STEP, reaching a compact DST consumes work without starting a Backward attempt. Repeated approaches must not charge the same last arrival again. |
| 3.23, 3.24 | Equivalent rejected departure bridges should not multiply the search work. Local traversal shares STEP depth with the physical trace, and a shorter prefix can make a previously rejected continuation fit. |

**Locations.** Under `src/tests/routing/`:
`3.5_landing_checks_released_joint_lease.cpp:42–69`,
`3.6_landing_rechecks_exact_arrival.cpp:49–83`,
`3.7_reverse_search_compact_landing.cpp:16–24`,
`3.8_reverse_search_short_landing.cpp:35–55`,
`3.9_forward_resumes_after_landing_failure.cpp:42–57`,
`3.11_landing_preserves_later_approach.cpp:46–47`,
`3.12_reverse_landing_checks_both_short_windows.cpp:39–44`,
`3.13_reverse_landing_through_local_transit.cpp:61–66`,
`3.20_reverse_landing_keeps_sink_window.cpp:28–30, 61–70`,
`3.21_forward_checks_direct_landing_after_reverse_probe.cpp:66–71`,
`3.22_reverse_landing_checks_each_last_arrival_once.cpp:23–32, 94–95`,
`3.23_landing_skips_equivalent_departure_bridges.cpp:72–80, 94–95`
and `3.24_local_search_shares_step_depth.cpp:129–147, 171–180, 225–233`.
