## 3.3. Landing route (test family 3)

Landing completes the route from the end `P` of a source-connected
prefix to a mapped input LOCAL. The prefix can have **zero edges**:
then `P` is the source LOCAL. The caller keeps the prefix and asks
Landing to find only the missing connection.

```text
Source ── prefix (0 or more edges) ── P ── ? ── DST ── input LOCAL
                                      ←──── Backward ──────┘
```

[Backward tracing](routing_3_01-backward_trace.md) starts at the mapped
input and searches back to `P`. Landing stores the new wires in signal
order, from `P` toward the input. A free path from a DST to the input
does not by itself prove that `P` can feed that DST.

A caller that has already chosen a speculative departure can reopen
that choice before requesting Landing (§3.3.1). The search in §3.3.2
does not depend on how much of the route the caller kept. When several
retained branches are eligible, the caller must also identify which
prefix owns the selected endpoint (§3.3.3).

When preemption is enabled and the caller supports it, Landing can
retain evidence of an occupied connection. That evidence is not a
successful route. The router first tries free connections and can
consider a replacement only with the complete candidate path. Search
does not release another route's resources. See Route Preemption,
[§3.5.1.1](routing_3_05-preempt_route.md#3511-identifying-the-exact-conflict)
and [§3.5.1.2](routing_3_05-preempt_route.md#3512-proving-and-applying-a-replacement).

The nodes leased for a free ingress (§3.3.2.3) and the wires in its
suffix need not have the same count.

**Locations.** `RouteEndpoints.h:410–418, 740–900` (ingress, targets,
limits and `visitLanding()`); `RouteEndpoints.cpp:136–204` (direct
append); `RouteLanding.cpp:822–910` (ingress discovery);
`RouteAnchorJoins.cpp:818–864, 1590–1598` (endpoint and retained
connections); `RouteDesign.cpp:2533–2553` (shared work).

### 3.3.1. If route already enters destination crossbar

**Problem.** A Forward route has already entered the destination
Crossbar, but it has not yet reached the mapped input LOCAL. Should
Landing keep that arrival and search only for a local connection?

Keeping the arrival also fixes the departure from the preceding Tile.
Even when the two Tiles are neighbors, another SRC on the preceding
Tile may lead to a different DST with a better path to the input.
A search confined to the destination Crossbar cannot reconsider that
choice.

**Solution.** When the last approach is still speculative, the proposed
policy is to **step back out of the destination Crossbar before Landing**
and let Backward tracing choose the final approach.

```text
                         preceding Tile       destination Crossbar

                         ┌─ SRC A ── JUMP ──→ DST A ──┐
Source ── prefix ── P ──┤                             ├──→ input LOCAL
                         └─ SRC B ── JUMP ──→ DST B ──┘
                    ↑                                      ↑
             keep the prefix                      start Backward here
```

Suppose Forward entered through `DST A`. Keeping `SRC A` and removing
only `DST A` would still restrict the search to that departure. Instead:

1. Backtrack to `P`, the last source-connected node on the preceding
   Tile **before** selecting the exit. Undo the speculative departure
   path and its JUMP, releasing only their temporary leases. Keep the
   prefix through `P` and its ownership intact.
2. Call [Backward Landing (§3.3.2)](#332-landing-by-backward-tracing)
   once with the prefix ending at `P` and the remaining search allowance.

There is just one prefix. Backward tracing can recover `SRC A`, select
`SRC B` or use a path through neighboring Tiles. Stepping out means
**backtracking the search**, not adding a JUMP out of the destination
Crossbar to the finished route.

**Current implementation.** Forward can still accept a direct Landing
before requesting a reverse search. The step-out policy above changes
that ordering for a speculative approach; it is not performed by the
direct terminal callback.

When the arrival must remain fixed, for example because it belongs to
a retained branch, there is no speculative departure to undo. A
terminal-only request must also finish locally or backtrack. For a
direct completion, Landing uses
[Local Search (§3.12.12)](routing_3_12-local_search.md#31212-extending-a-branch-and-checking-a-component)
to obtain the local connection. It appends the suffix only if the
terminal callback accepts it. Otherwise the existing route is unchanged.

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

**Locations.** `FastForwardSearch.cpp:448–565, 648–950` (current
terminal ordering, speculative departures and backtracking);
`TraceRouteBackward.cpp:549–599` (Backward Landing handoff);
`RouteHelpers.cpp:109–163` (both `appendLocalLanding()` forms and the
call to `findLocalInputPath()`); `RouteEndpoints.cpp:99–103, 118–128,
136–204` (sink eligibility, reserved transit and direct append checks);
`RouteEndpoints.h:387–408, 745–824` (route edges and Landing contracts).

### 3.3.2. Landing by Backward tracing

**Problem.** The route is known through `P`. Which path connects `P`
to a mapped input LOCAL without changing the prefix?

**Solution.** Start at the mapped input LOCALs and search backward to
`P`. A route with no wires yet already has a starting node: its source
LOCAL. It needs the same search as a route that has reached a DST.
The endpoint includes the Tile, node type and node number. A heading
toward the source is not an endpoint.

1. Use [Local Search](routing_3_12-local_search.md) to find paths from
   eligible ingress DSTs to the input. Give promising arrivals priority
   (§3.3.2.4), without committing to any of them.
2. Hold the selected path's resources while tracing backward from its
   DST. If the DST is already `P`, no incoming JUMP is needed. Otherwise
   prove a physical connection back to `P` (§3.3.2.5).
3. Return the new wires only for a complete, accepted connection. On
   rejection, release the temporary claims and try the next path while
   depth and work remain. Another path can use the same DST.

The search owns these alternatives. The caller supplies one prefix,
not a list of suffixes. Screening, local traversal and the recursive
trace share the caller's work allowance. Count each Landing relay
once against the current STEP depth.

**Locations.** `RouteLanding.cpp:39–97, 121–162, 301–449, 527–598,
822–910` (terminal paths, checks and leases);
`TraceRouteBackward.cpp:259–428, 542–631` (depth and work);
`RouteAnchorJoins.cpp:482–542, 593–811` (arrival order and connection).

#### 3.3.2.1. Checking physical ingress reachability

**Problem.** A chain of dedicated LOCAL connections can reach the input
without any incoming JUMP feeding the chain. Conversely, an input with no
physical ingress on its own Tile can have one on a neighboring Tile.

**Solution.** `terminalNodesReachableFromIngress()` first records the
pins and JOINTs reachable from free physical arrivals on the target Tile.
It saves the physical blockers for diagnostics before extending the
reachable set with dedicated arrivals. A pin reached only by that
extension still needs a physical ingress somewhere along the chain.

For such a pin, `localIngressMayReachJump()` checks whether the
component has a physical ingress before Landing offers a candidate
to Backward tracing. This check also applies when §3.3.1 reopens the
approach. It is unnecessary for a
direct append from an already reached LOCAL or DST.

An incoming DST bit identifies a physical arrival. If the Tile has no
incoming mask, the probe can use a nonempty backward source list instead.

When the pin also has a same-Tile arrival, `TerminalSearch::visitTerminal()` waits
until the first eligible step off the target Tile to ask about external
ingress. It caches the answer for that walk. This probe requires a path
that actually crosses a Tile boundary: finding the same local arrival
again would not answer the question. The probe tracks visits before and
after crossing separately.

An interrupted component check cannot rule out an ingress (§3.3.4.1).

**Locations.** `RouteLanding.cpp:602–696` (physical and extended masks),
`RouteLanding.cpp:761–818` (component probe), `RouteLanding.cpp:375–406,
866–907` (deferred external check and pin selection).

#### 3.3.2.2. Reservations and marked JOINTs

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

#### 3.3.2.3. Leasing the active Landing path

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

#### 3.3.2.4. Selecting promising arrivals

**Problem.** Several DSTs can feed the mapped input, but `P` may
reach only some of them. Trying the wrong arrivals first
can consume the shared search allowance before a usable one is tried.

**Solution.** Give priority to DSTs that `P` may reach. Screening
determines the order of attempts; it does not establish a legal terminal
path or prove the complete connection (§3.3.2.5).

A same-Crossbar anchor DST is already a known arrival. Landing checks
it first. A mapped source LOCAL, by contrast, still needs a physical
connection to an arrival.

For a mapped output on another Tile inside the sink window, Landing
uses [Takeoff (§3.4.1.2)](routing_3_04-takeoff_route.md#3412-inspecting-direct-arrivals)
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

#### 3.3.2.5. Proving the connection to P

**Problem.** A promising arrival can have a legal path to the input
without being reachable from `P`. Even reaching the right Tile does
not prove that `P` can feed the proposed departure.

**Solution.** Prepare the supplied reverse index or obtain one from
the device. If the ingress matches `P` by Tile, type and node, the
local suffix already completes the connection. A source LOCAL cannot
match a DST merely because they have the same node number.

Otherwise follow incoming JUMPs and check whether `P` can feed the
proposed SRC on its Tile. If no direct or JOINT-mediated connection
exists, an eligible DST can instead drive `DST → LOCAL → SRC`. This
relay is not a fallback for a source LOCAL, a busy DST or a busy SRC.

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
and `visitBackwardFromLanding()`), `198–282, 621–647` (general entries),
`343–420` (completion and bounds), `422–542` (departure and Backward
callbacks), `544–591` (compact entries), `800–811, 850–864` (stops
and expiry); `RouteDesign.cpp:2533–2553` and `RouteMoving.cpp:2476–2505`
(caller retries and shared work).

### 3.3.3. Landing from retained branches

**Problem.** A source-connected branch can already reach the destination
Crossbar or pass closer to it than the driver. Rebuilding its incoming
path would duplicate a connection that the net already owns. Conversely,
finding a wire on the same net does not establish that the wire is an
eligible fork.

**Solution.** Search against the retained arrivals supplied by the caller.
An anchor identifies a Tile and a DST. Its associated identifier tells
the caller which retained prefix the new suffix can use. A coordinate
alone cannot identify the fork.

#### 3.3.3.1. Selecting and reaching an anchor

**Problem.** Several retained branches can supply the same input.
Which arrival can the new suffix reach, and which resources must
remain owned by the retained prefix?

**Solution.** `visitLanding()` borrows a `RouteAnchorOffsets` map from
the caller. Each entry associates an eligible Tile and DST with the
retained prefix that can be extended or shared. A single retained
arrival is a one-entry map.

A retained DST on the destination Crossbar can feed the input without
another incoming JUMP. For remote anchors, start at the mapped input
and search backward against the supplied set of arrivals.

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

#### 3.3.3.2. Retrying a retained Landing during Moving

**Problem.** A retained branch may survive a placement change even
when its old connection to the input no longer works. Moving must
find a new suffix within the docking allowance and verify that the
selected prefix still exists before attaching it.

**Solution.** Moving considers only supplied DST anchors that are
still busy. It selects them separately for each destination Tile:

- A same-Crossbar probe requires an anchor on that Tile.
- A short detour excludes that Tile and looks for a nearby anchor.
  For a held fanout, the selected set can also include remote detours
  once the nearby eligibility check passes. The short probe has six
  depth units. A Landing with two JOINTs uses two of them, leaving
  four JUMPs to reach a retained DST. Regression 8.53 covers this
  return and the three-JUMP path through a LOCAL.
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

### 3.3.4. Landing completion and failure

**Problem.** Reaching an ingress, stopping a search and accepting a route
are different events. A failed search can also leave a useful fragment
that must not be installed as a route.

**Solution.** A continuation can stop enumeration without accepting an
ingress. If it rejects an ingress without stopping, Landing checks the
next candidate against current occupancy. Only the caller can attach
an accepted suffix to the route.

#### 3.3.4.1. Interpreting an unsuccessful search

**Problem.** A search can return without an accepted suffix because
no free ingress exists, because the source could not reach a possible
ingress or because the search stopped early. Which conclusions can
the caller draw?

**Solution.** Interpret the ingress and search-limit indicators
separately. Report disconnection only when the free-ingress checks
have ruled out every eligible alternative under the search conditions.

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
end of the typed search, the ingress walk sets
`free_terminal_ingress_disconnected` only when all four conditions hold:

- No LOCAL predecessor was excluded by the corridor.
- Neither pass established a possible ingress.
- There is no depth cutoff in the current depth context.
- `searchStopped()` is false.

**Locations.** `RouteLanding.cpp:301–351, 357–449`
(`TerminalSearch::visitTerminalIngress()` and `visitTerminal()`), `RouteLanding.cpp:822–910`
(ingress traversal and free-ingress result);
`RouteAnchorJoins.cpp:800–811, 850–864` (incomplete reverse searches).

#### 3.3.4.2. Preserving diagnostic evidence

**Problem.** A failed search can leave the caller without an accepted
suffix or any indication of where the connection failed. A physical
blocker can even prevent the general path search from starting.

**Solution.** When a general path reaches a blocked predecessor or
runs out of alternatives, Landing keeps a longest sequence of diagnostic
fragments. It records the failure Tile and, only for a DST, the node
number.

If the search has not succeeded or stopped and has no diagnostic
fragments, the ingress walk asks `retainBlockedPhysicalIngress()`
to examine only pins outside the extended reachable set. It can
reconstruct a suffix to a recorded physical blocker. This diagnostic
walk can reach the blocker without treating it as an available route
node. It is bounded by the remaining search work and cancellation.

Diagnostic fragments explain where a search stopped. They are neither
accepted suffixes nor a list of leases to acquire.

**Locations.** `RouteLanding.cpp:99–116` (`retainTypedDiagnostic()`),
`RouteLanding.cpp:700–757` (`retainBlockedPhysicalIngress()`),
`RouteLanding.cpp:822–910` (diagnostic fallback and result).

### 3.3.5. Regression coverage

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
