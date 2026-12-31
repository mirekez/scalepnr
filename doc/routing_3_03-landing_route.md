## 3.3. Landing route (test family 3)

Landing is the input end of a route. It connects an arrival to a LOCAL
mapped to the destination input. The router can build this suffix from
either end, but it always stores the wires in signal order, toward the
input.

A free path from a DST to a mapped input LOCAL does not by itself prove
that the source can reach the DST or that a retained prefix can use it.

Callers use `visitLanding(target, start, limits)`. The target describes
the input, the start describes what is already known about the route,
and the limits bound the work. The start type determines the result at
compile time. There is no search-mode argument.

For example, if [Forward](routing_3_02-forward_trace.md) has reached
a particular DST, the following call asks whether that exact arrival
can reach one of the mapped input LOCALs:

```cpp
auto join = visitLanding({to, pins, reserved_joints},
                         LandingAnchor{.tile = arrival, .node = dst});
```

Here `to` is the input Tile, `pins` is its mapped LOCAL mask and
`reserved_joints` protects the other packed inputs. A caller sharing a
search allowance passes its remaining limits in the third argument.
Only `join.success` proves the connection; the caller can then use
`join.fragments`.

| What is known at the start | What `visitLanding()` establishes |
| --- | --- |
| `LandingArrival`: a reached LOCAL or DST with a terminal resolver | The target borrows the resolver and the current path. The call returns `true` after appending a legal suffix; rejection leaves the path unchanged (§3.3.1). |
| `FreeLandingIngress`: a source hint and a continuation | The call lends each eligible ingress to the continuation under temporary leases. The [Backward trace](routing_3_01-backward_trace.md) still has to connect the source. The call returns `void`; the continuation records the result and can stop enumeration (§§3.3.2–6). |
| `LandingAnchor`: an exact Forward DST or source LOCAL | The returned `ReverseJoinResult` distinguishes a proved connection from a blocked candidate or an interrupted search (§§3.3.7–8). |
| `RouteAnchorOffsets`: one or more eligible retained arrivals | A successful `BackwardTakeoffRoute` identifies the matched prefix and supplies its suffix. The caller validates the prefix before attachment (§3.3.9). |

Free ingress borrows the enclosing trace's result, stop flag and
expansion counter. A retained search uses the caller's depth and radius.
The visitor, path and anchor data need only remain valid for the
synchronous call.

When preemption is enabled and the caller supports it, Landing can
retain evidence of an occupied connection. That evidence is not a
successful route. The router first tries free connections and can
consider a replacement only with the complete candidate path. Search
does not release another route's resources. See Route Preemption,
[§3.5.1.1](routing_3_05-preempt_route.md#3511-identifying-the-exact-conflict)
and [§3.5.1.2](routing_3_05-preempt_route.md#3512-proving-and-applying-a-replacement).

For both compact and general paths, Landing leases the nodes of each
free ingress while the continuation runs (§3.3.6). The list of nodes
to lease and the suffix wires to append need not have the same length.

**Locations.** `RouteEndpoints.h:410–418, 740–828, 830–900` (ingress,
targets, starts, limits and `visitLanding()`); `RouteEndpoints.cpp:136–204`
(direct append); `RouteLanding.cpp:822–910` (free ingress);
`RouteAnchorJoins.cpp:818–864, 1590–1598` (exact and retained joins);
`RouteDesign.cpp:2533–2553` (fixed Forward requests and shared work).

### 3.3.1. Direct Landing inside a Crossbar

**Problem.** A signal may already reach the input Crossbar without
reaching the input node. A new JUMP is unnecessary if a legal local
path exists.

**Solution.** Exclude busy LOCALs and leased pins from the mapped inputs.
If the starting LOCAL is an eligible input, no local edge is needed.
Otherwise, the starting LOCAL must be available as a relay. Landing uses
[Local Search (§3.12.12)](routing_3_12-local_search.md#31212-extending-a-branch-and-checking-a-component)
to find a path to an eligible input. Landing records one route edge per
local connection, and the caller's callback supplies the terminal.

With a `LandingArrival`, `visitLanding()` collects the callback's result
in a separate buffer. A DST must pass `canProbeSink()` before the sink callback
runs. A LOCAL needs a local-terminal callback and must have neither a
LOCAL lease nor a pin lease. Other node types cannot finish here.

In terminal-only mode, a wire with both ends at the current Crossbar is allowed. A wire
with another coordinate must be a Tile pin whose endpoints belong to
that Crossbar. A JUMP to another Crossbar therefore cannot escape through
a terminal callback.

If the first suffix edge leaves the DST of the preceding
JUMP, the matching JUMP takes ownership of that anchor. If the path was
empty and the first edge leaves a retained DST opened by a cut, the edge
instead sets `owns_from` when `root_dst` is false. These checks match
both the Tile and the DST; the node number alone is not sufficient.

**Locations.** `RouteHelpers.cpp:109–163` (both `appendLocalLanding()`
forms and the call to `findLocalInputPath()`); `RouteEndpoints.cpp:99–103,
118–128, 136–204` (sink eligibility, reserved transit and append checks);
`RouteEndpoints.h:387–408` (route edges).

### 3.3.2. Compact Landing entries

**Problem.** When the arrival is not yet known, several DSTs can feed the
same input. Even a single DST can have more than one connection to it.

**Solution.** Landing skips leased input pins and orders candidate DSTs
for each remaining pin by the direction of the source. The incoming DST
mask or the Backward resolver must confirm an incoming connection.

Landing uses [Local Search (§3.12.9)](routing_3_12-local_search.md#3129-compact-takeoff-and-landing-paths)
to find compact paths from each candidate DST to the pin. Landing checks
each entry against reservations and live occupancy. For an eligible
entry, the continuation receives a transit wire and an input-pin wire.

**Locations.** `RouteLanding.cpp:39–74, 584–598`
(`visitLandingEntriesByAngle()`, compact wires and `compactIngress()`),
`RouteLanding.cpp:822–860` (pin and entry selection) and
`RouteLanding.cpp:527–553` (live checks and visitor).

### 3.3.3. Checking physical ingress reachability

**Problem.** A chain of dedicated LOCAL connections can reach the input
without any incoming JUMP feeding the chain. Conversely, an input with no
physical ingress on its own Tile can have one on a neighboring Tile.

**Solution.** `terminalNodesReachableFromIngress()` first records the
pins and JOINTs reachable from free physical arrivals on the target Tile.
It saves the physical blockers for diagnostics before extending the
reachable set with dedicated arrivals. A pin reached only by that
extension still needs a physical ingress somewhere along the chain.

For such a pin, `localIngressMayReachJump()` checks the component before
the general path search begins (§3.3.4). It follows dedicated LOCAL
predecessors inside the index window and applies the overshoot rule
at Tile boundaries.
An incoming DST bit identifies a physical arrival. If the Tile has no
incoming mask, the probe can use a nonempty backward source list instead.

When the pin also has a same-Tile arrival, `TerminalSearch::run()` waits
until the first eligible step off the target Tile to ask about external
ingress. It caches the answer for that walk. This probe requires a path
that actually crosses a Tile boundary: finding the same local arrival
again would not answer the question. The probe tracks visits before and
after crossing separately.

An interrupted component check cannot rule out an ingress (§3.3.10).

**Locations.** `RouteLanding.cpp:602–696` (physical and extended masks),
`RouteLanding.cpp:761–818` (component probe), `RouteLanding.cpp:375–406,
866–907` (deferred external check and pin selection).

### 3.3.4. General Landing paths

**Problem.** A compact entry cannot represent a path through another
LOCAL, through more than two JOINTs or from a DST on another Tile.

**Solution.** Landing uses [Local Search (§3.12.7)](routing_3_12-local_search.md#3127-backtracking-through-a-pin-path)
to search backward from the mapped input LOCAL to an incoming DST.
For a dedicated link to another Tile, it uses the
[linked search (§3.12.10)](routing_3_12-local_search.md#31210-crossing-a-dedicated-local-link).

On the input Tile, Landing skips only paths already tried as compact
entries for this pin. A different path from the same DST remains eligible.
If the continuation declines a marked DST, that branch ends. An
unmarked DST can still lead to another predecessor.

**Locations.** `RouteLanding.cpp:75–97, 121–162` (path representation,
`triedCompactPath()` and availability), `RouteLanding.cpp:301–351,
357–449` (`TerminalSearch::enter()` and `run()`); `LocalSearch.cpp:1629–1720`
(`visitLocalPath()`).

### 3.3.5. Reservations and marked JOINTs

**Problem.** A node can be idle but reserved for a packed input. A JOINT
can also carry a learned dead-end mark. These conditions have different
effects on an exact terminal connection.

**Solution.** Protect the LOCALs and JOINTs needed by other packed inputs.
The selected input can use its own reserved terminal resources, but this
exception does not clear a live lease. A general path cannot use another
input's reserved LOCAL as a relay. On the destination Tile the search
uses the JOINT reservation mask prepared for the request. On another Tile
it checks that Tile's packed input reservations.

A [JOINT dead-end mark (§3.12.11)](routing_3_12-local_search.md#31211-deciding-whether-a-joint-can-reach-a-dst)
is not a lease. For an exact compact entry, Landing checks the specified
connection. For general paths, when dead-end filtering and the physical
JOINT mask are active, Landing permits a marked JOINT only if a free
physical DST can reach it. This exception does not clear the mark or
override reservations and leases.

**Locations.** `RouteLanding.cpp:121–162, 378–393, 426–442, 843–860`
(availability, reservations and physical JOINT mask);
`LocalSearch.cpp:1693–1713` (marked predecessor filtering);
`RouteLanding.cpp:527–546` (LOCAL checks before leasing).

### 3.3.6. Leasing the active Landing path

**Problem.** The continuation can start another routing operation before
it knows whether the selected Landing will be used. If the terminal path
still appears free, Takeoff can try to use the same resources.

**Solution.** Before claiming any resource, `visitLeasedIngress()` checks
the input LOCAL, all intermediate nodes and the ingress DST. It leases
the entire path while the continuation runs. The recursive trace leases
its own hops separately.

Placement approval must see live occupancy. `TracePathLeases::withLiveLeases()`
releases the current scope before its parents and suspends the temporary
driver occupancy changes. If approval fails, recover the parents first.
The Landing scope then reapplies the driver view to the current state
and checks all the busy bits before reacquiring any node. If a node
is now busy, the search cannot resume with that Landing.

On callback exit, the lease scope releases any remaining temporary
claims. Acceptance preserves the selected route fragments, not a second
set of temporary claims on the route.

**Locations.** `RouteLanding.cpp:454–524, 527–580` (driver view,
terminal lease scope and `visitLeasedIngress()`); `RouteEndpoints.h:363–380`
(`TracePathLeases::withLiveLeases()`).

### 3.3.7. Screening arrivals for a reverse join

**Problem.** A Forward prefix can stop short of a mapped input. Searching
every possible input path first can spend the available work on DSTs
that the prefix cannot reach. Conversely, reaching a DST in a Forward
probe does not establish a legal terminal path.

**Solution.** With a `LandingAnchor`, `visitLanding()` searches from the
mapped input LOCALs back to that exact arrival. The anchor is a DST unless
the caller identifies it as the source LOCAL. The helper prepares the
supplied reverse index or obtains one from the device. Forward screening and
Backward proof share the caller's search allowance.

A same-Crossbar anchor DST is already a known arrival. Landing checks
it first. A mapped source LOCAL, by contrast, still needs a physical
connection to an arrival.

For a mapped output on another Tile inside the sink window, Landing
uses [Takeoff (§3.4.4)](routing_3_04-takeoff_route.md#344-selecting-the-first-physical-jump)
to inspect direct departures. It prefers a JUMP to a free sink DST
that can feed the input directly. If none is found, a connection
through one intermediate Tile can supply a preferred sink DST and
a preferred predecessor for the reverse trace. These preferences
do not reserve resources or prove a route. They apply only to this
attempt. A Forward probe can still discover other arrivals.

For a known arrival, Landing tries direct compact entries first.
A mapped source LOCAL or the held sink DST can also use a compact
relay immediately. For another arrival discovered from a DST anchor,
Landing tries general paths before compact relays so that the suffix
can retain the individual route edges.

If no known arrival succeeds, Landing tries free compact entries from
all eligible DSTs. It can also try general paths when the request and
the anchor's departure options permit them.

If free search fails and work remains, Landing can check occupied compact
entries. A blocked candidate is not a free connection.

**Locations.** `RouteAnchorJoins.cpp:286–312, 593–663` (root and entry
selection), `665–799` (`exact_arrivals()`, `prefer_mapped_arrival()`
and the order of attempts), `818–864` (`proveExactLanding()`);
`FastBackwardSearch.cpp:1200–1216` (preferred predecessor).

### 3.3.8. Proving the exact join

**Problem.** Reaching the anchor's Tile does not prove that its LOCAL or
DST can drive the required departure.

**Solution.** Exact and retained joins lease each admitted compact entry
for the duration of the recursive join. Unlike the free-ingress leases
in §3.3.6, these leases need not be suspended for placement approval.

If the ingress is the anchor DST, Landing can finish there. Otherwise
the Backward trace must find an incoming JUMP. At that JUMP the join
checks the source Tile and the connection from the **specified anchor
node** to the proposed SRC. If no direct or JOINT-mediated connection
exists, an eligible DST can instead drive `DST → LOCAL → SRC`. This
relay is not a fallback for a source LOCAL, a busy anchor or a busy SRC.

The reverse walk enforces the reverse index's search window where
applicable. It restricts overshoot toward the anchor, with a sink-window
exception when the anchor and both ends of the JUMP are inside that
window. If the caller supplies a Forward origin, both ends must also
respect the original corridor and the JUMP must respect the Forward
overshoot rule. The optional departure check records whether the search
inspected the previous Forward hop and whether it was interrupted.

Fixed docking and Moving choose their own initial search allowances.
If an ordinary approach fails, the caller can retry without a depth
limit using the work left from the first request. Moving does not widen
a held-driver or short probe. Both callers count the work of both
requests, and cancellation prevents a retry.

Before reporting success, the join marks graph arrivals and validates
the route's combinatorial visits. It records a blocked Takeoff bridge or
a reachable occupied terminal separately from successful fragments. A
stopped, unsuccessful search discards these blocked candidates because
it may have missed a free entry. Expiry of the root timer also invalidates
a successful candidate.

**Locations.** `RouteAnchorJoins.cpp:33–127` (limits, `visitCompactJoin()`
and `traceFromLanding()`), `198–282, 621–647` (general entries),
`343–420` (completion and bounds), `422–542` (departure and Backward
callbacks), `544–591` (compact entries), `800–811, 850–864` (stops
and expiry); `RouteDesign.cpp:2533–2553` and `RouteMoving.cpp:2476–2505`
(caller retries and shared work).

### 3.3.9. Landing from retained branches

**Problem.** A source-connected branch can already reach the destination
Crossbar or pass closer to it than the driver. Rebuilding its incoming
path would duplicate a connection that the net already owns. Conversely,
finding a wire on the same net does not establish that the wire is an
eligible fork.

**Solution.** Search against the retained arrivals supplied by the caller.
An anchor identifies a Tile and a DST. Its associated identifier tells
the caller which retained prefix the new suffix can use. A coordinate
alone cannot identify the fork.

#### 3.3.9.1. Selecting and reaching an anchor

A retained DST on the destination Crossbar can feed the input without
another incoming JUMP. For remote anchors, start at the mapped input
and search backward against the supplied set of arrivals.

`visitLanding()` borrows a `RouteAnchorOffsets` map from the caller.
A single retained arrival is a one-entry map. Unlike an exact Forward
anchor, each entry identifies a prefix that can be extended or shared.
In the anchors-only search, a compact Landing is tried first. If it does
not finish the search, the caller has not supplied a separate state view
and the pin remains free, the search can also try general Landing paths.
The path search and the remaining physical trace share one allowance.

The retained search checks an exact arrival before continuing toward
another predecessor. A match needs no additional JUMP.
For remote alternatives the Backward trace can reserve work for other
direct predecessors instead of spending the whole allowance on the first
branch.

The way the suffix records ownership depends on the state of the
arrival:

- An occupied retained DST stays leased by the prefix. A compact suffix
  starts with a fork and does not own the DST. A general path leaves
  `owns_from` clear on its first edge.
- In the anchors-only predecessor callback, an opened DST can instead
  become an owned transit or the owned start of a route edge. A suffix
  cannot borrow an occupied DST and use that same DST again farther
  along the path.

The search checks the candidate's combinatorial visits before accepting
it. When the caller supplies an acceptance callback, reaching an anchor
is still provisional: the caller can reject the connection and let the
search continue.

**Locations.** `RouteAnchorJoins.cpp:1338–1353, 1435–1558`
(anchor selection, ownership and compact or general paths),
`RouteAnchorJoins.cpp:1590–1598` (single and multiple anchors);
`FastBackwardSearch.cpp:497–540, 658–681, 1028–1062, 1137–1204`
(retained predecessor selection, acceptance and work sharing).

#### 3.3.9.2. Retrying a retained Landing during Moving

Moving considers only supplied DST anchors that are still busy. It
selects them separately for each destination Tile:

- A same-Crossbar probe requires an anchor on that Tile.
- A short detour excludes that Tile and looks for a nearby anchor.
  For a held fanout, the selected set can also include remote detours
  once the nearby eligibility check passes.
- A remote probe selects anchors outside the retained Landing radius.
- A probe for general paths skips pins with a usable free compact entry.

For a short detour or remote probe, the closest eligible anchor supplies
the source hint. The hint does not replace the anchor set.

Moving either passes the retained map to `visitLanding()` or configures
`TraceRouteBackward` directly for a bounded probe. It can retry with a
wider corridor or try a Forward connection from a nearby retained start.
Moving supplies the search limits and deducts the work spent on all
attempts from the same docking allowance.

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

**Locations.** `RouteMoving.cpp:3746–3953` (`join_retained_landing()`,
anchor selection, bounded probes, retries and suffix lease);
`RouteMoving.cpp:5313–5365` (prefix validation, `leaseRebuiltArrival()`,
`forkAfter()`, attachment and cleanup).

### 3.3.10. Landing completion and failure

**Problem.** Reaching an ingress, stopping a search and accepting a route
are different events. A failed search can also leave a useful fragment
that must not be installed as a route.

**Solution.** A continuation can stop enumeration without accepting an
ingress. If it rejects an ingress without stopping, Landing checks the
next candidate against current occupancy. Only the caller can attach
an accepted suffix to the route.

#### 3.3.10.1. Interpreting an unsuccessful search

| Observation | Interpretation |
| --- | --- |
| A possible free ingress | The terminal search has not ruled out an arrival. The source may still be unable to reach it. |
| `free_terminal_ingress_disconnected` | The free-ingress checks ruled out a connection under their search conditions. A path through occupied resources may still exist. |
| `expansion_limit_reached` | The shared search allowance was exhausted. This is not a connectivity result. |
| A local work limit or cancellation | Exploration can stop without proving disconnection or setting the shared expansion-limit flag. |

A compact entry establishes a possible ingress when it reaches the
continuation. For a general path, eligibility to start the search is
enough. Neither condition implies that the continuation accepted a route.

After the compact pass, success or a stop returns immediately. At the
end of the general search, `visitFreeLanding()` sets
`free_terminal_ingress_disconnected` only when all four conditions hold:

- No LOCAL predecessor was excluded by the corridor.
- Neither pass established a possible ingress.
- There is no depth cutoff in the current depth context.
- `searchStopped()` is false.

**Locations.** `RouteLanding.cpp:301–351, 357–449`
(`TerminalSearch::enter()` and `run()`), `RouteLanding.cpp:822–910`
(`visitFreeLanding()` and free-ingress result);
`RouteAnchorJoins.cpp:800–811, 850–864` (incomplete reverse searches).

#### 3.3.10.2. Preserving diagnostic evidence

When a general path reaches a blocked predecessor or runs out of
alternatives, Landing keeps a longest sequence of diagnostic fragments.
It records the failure Tile and, only for a DST, the node number.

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

### 3.3.11. Regression coverage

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
| 3.22 | Repeated approaches must not charge the same last arrival twice. A newly discovered arrival from a DST anchor must retain both local route edges through the JOINT. |
| 3.23, 3.24 | Equivalent rejected departure bridges should not multiply the search work. A shorter prefix can make a previously rejected continuation fit. |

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
