## 3.3. Landing route (test family 3)

Landing connects a signal to one of the LOCALs mapped to the destination
input. If the signal already reaches a suitable LOCAL or DST, Landing can
finish the route inside the destination Crossbar. Otherwise the router can
start at the input and look for a DST that an incoming JUMP can reach.
This DST is the ingress from which the terminal path feeds the input.
The router must still connect the source or an existing branch to it.

The Landing suffix runs in signal order, toward the input, even when the
search visits its nodes in the opposite order. A candidate suffix becomes
part of the route only when the caller accepts the connection.

### 3.3.1. Direct Landing inside a Crossbar

**Problem.** The signal and the destination input can share a Crossbar
without sharing a node. Sending the signal through another JUMP would miss
a possible local connection.

**Solution.** Check the starting node against the mapped input LOCALs. If
the starting LOCAL itself is an eligible input, no Crossbar edge is needed.
Otherwise try to reach an eligible input through available LOCALs and
JOINTs. For a DST arrival, test the terminal connections from that DST,
rather than selecting a new incoming JUMP.

Construct each edge with the types and numbers of both endpoints. For
example, a path from a LOCAL through a JOINT to the input needs a
LOCAL-to-JOINT edge and a JOINT-to-LOCAL edge. The starting LOCAL belongs
to the existing path; the first new edge leaves it.

`appendTerminal()` calls the terminal callback for the current node type.
It checks the returned path against the remaining depth before appending
it. In terminal-only mode a Tile pin connection to the same Crossbar is
allowed, but a JUMP to another Crossbar is not. A failed direct attempt
can leave the caller free to try a reverse join.

**Locations.** `RouteEndpoints.cpp`: `RouteEndpoints::appendTerminal()`.
`RouteDesign.cpp` and `RouteMoving.cpp`: calls to `appendLocalLanding()`.

### 3.3.2. Compact Landing entries

**Problem.** When the arrival is not yet known, several DSTs can feed the
same input. Even a single DST can have more than one connection to it.

**Solution.** `visitBackwardTerminals()` first visits the mapped input
LOCALs, skipping leased pins. For each pin, `visitLandingEntriesByAngle()`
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
JOINT. `compactIngress()` constructs the nodes and suffix for the exact
entry. `visitLeasedIngress()` calls the continuation while that entry is
active. If the caller rejects it and the search can continue, check the
next entry against the current state.

**Locations.** `RouteLanding.cpp`: `RouteEndpoints::visitBackwardTerminals()`,
`compactIngress()` and `visitLeasedIngress()`.

### 3.3.3. Typed Landing paths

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

On entering a physical DST, `enter()` constructs the suffix and calls the
continuation without first collecting a list of arrivals. The Landing
depth is the number of nodes between the DST and the mapped input. Thus a
direct entry costs zero and a path through two JOINTs costs two. For an
external DST the current STEP must also leave enough depth to reach the
driver. If it does not, the search records a cutoff.

**Locations.** `RouteLanding.cpp`: `RouteEndpoints::TerminalSearch::run()`,
`triedCompactPath()`, `available()` and `enter()`.

### 3.3.4. Checking physical ingress reachability

**Problem.** A chain of dedicated LOCAL connections can reach the input
without any incoming JUMP feeding the chain. Conversely, an input with no
physical ingress on its own Tile can have one on a neighboring Tile.

**Solution.** `terminalNodesReachableFromIngress()` identifies the nodes
that can participate in Landing and separately records pins and JOINTs
reachable from physical arrivals on the destination Tile. It also records
blockers for diagnostics. The typed search uses the node masks to skip
predecessors that cannot lead to an ingress.

For a pin without a same-Tile arrival, `localIngressMayReachJump()` checks
whether the dedicated connections can lead to an incoming JUMP before
starting the typed walk. If the pin also has a same-Tile arrival, the walk
defers the external check until it first tries to leave the Tile. A local
arrival does not prove that the external component has an ingress.

On later depth passes, `buildDepthBounds()` supplies lower bounds for the
walk. A pin with no reachable ingress can be skipped. A finite lower bound
above the current STEP instead records a cutoff, since a deeper pass might
reach the ingress.

A positive reachability check does not prove a route. For example, a
physical DST can feed the pin even though no legal path connects the
driver to that DST.

Set `free_terminal_ingress_disconnected` only if all of the following
conditions hold:

- No compact entry reached the continuation.
- No pin remained a possible starting point for a typed ingress.
- The overshoot restriction excluded no LOCAL predecessor.
- No depth cutoff occurred and the search was not stopped.

**Locations.** `RouteLanding.cpp`: `terminalNodesReachableFromIngress()`,
`localIngressMayReachJump()`, `TerminalSearch::buildDepthBounds()` and
`RouteEndpoints::visitBackwardTerminals()`.

### 3.3.5. Reservations and marked JOINTs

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

A free Landing must pass the live resource checks. An occupied Landing
must identify the owners of contested resources and prove their
replacement. Neither check permits taking a reserved input from another
connection.

**Locations.** `RouteLanding.cpp`: `TerminalSearch::available()`,
`TerminalSearch::run()` and `visitBackwardTerminals()`.
`LocalSearch.cpp`: `visitLocalPath()`.
`RouteAnchorJoins.cpp`: `reverseFastSearchToAnchor()`.

### 3.3.6. Leasing the active Landing path

**Problem.** The continuation can start another routing operation before
it knows whether the selected Landing will be used. If the terminal path
still appears free, Takeoff can try to use or preempt its own Landing.

**Solution.** Keep the nodes of the candidate together with its suffix.
Before continuing the trace, lease the input LOCAL, the intermediate
nodes and the ingress DST. Use the busy mask for each node's type on its
own Tile. A LOCAL and a JOINT with the same number are different resources.

`visitLeasedIngress()` checks every node before claiming any of them.
The continuation runs with the entire Landing leased. Nested searches
therefore see this path as busy. The recursive trace leases its own hops
separately.

When the caller needs to approve a reached driver placement, the check
must see live occupancy. `TracePathLeases` lets the caller release the
Landing leases and suspend the temporary changes to driver occupancy.
After a rejected placement, reapply those changes to the current state
and check every Landing node again. If any node is now busy, the search
cannot resume with that Landing.

On callback exit, the lease scope releases any remaining temporary
claims. Acceptance preserves the selected route fragments, not a second
set of temporary claims on the route.

**Locations.** `RouteLanding.cpp`: `visitLeasedIngress()`,
`DriverStateScope::release()`, `DriverStateScope::reapply()`,
`TerminalLeaseScope::release()` and `TerminalSearch::enter()`.

### 3.3.7. Reverse search to a Landing anchor

**Problem.** A Forward prefix can stop short of the input. A reverse path
to the same Tile is insufficient: it must connect to the exact anchor
and must be compatible with the prefix that reached it.

**Solution.** `fastSearchToLandingAnchor()` sets a work allowance for the
join. `reverseFastSearchToAnchor()` tries known arrivals and terminal
connections before extending the search. It considers compact entries
and typed paths, including an exact mapped anchor in the destination
Crossbar. A selected ingress passes to the blocking Backward trace with
the depth already spent on Landing. A compact entry must leave room
for at least one incoming JUMP unless it reaches the anchor DST itself.
If the JOINTs consume that last level, count the reached DST against
the current allowance and request a deeper STEP without starting the
Backward trace. When the JUMP fits, the trace counts the DST itself.
Regression 3.22 checks this boundary.

At the final hop, test the exact anchor before expanding unrelated
predecessors. A matching coordinate alone cannot substitute for the
required node. For a departure from the anchor, check that the existing
arrival can feed the selected SRC and that the suffix does not conflict
with the prefix. The departure check lets the caller distinguish a
conflict with the previous Forward hop from a failure to reach the sink.

Keep reverse JUMPs within the sink window or the permitted overshoot
toward the anchor. When the caller supplies the original Forward corridor
and per-JUMP restriction, apply those restrictions to the proposed join
as well. Reversing the direction of search does not relax the route's
constraints.

A probe can deepen while its caller still has time, depth and search
states available. Exhausting the allowance for one anchor does not prove
that every Forward arrival fails.

**Locations.** `RouteAnchorJoins.cpp`: `fastSearchToLandingAnchor()`,
`reverseFastSearchToAnchor()`, `visitTypedLandingEntries()` and
`traceFromLanding()`.

### 3.3.8. Landing from retained branches

**Problem.** A source-connected branch can already reach the destination
Crossbar or pass closer to it than the driver. Rebuilding the path from
the driver would duplicate a connection that the net already owns.

**Solution.** First check retained arrivals on the destination Crossbar.
If a retained DST can feed the requested input, start the suffix there.
The retained branch keeps its incoming JUMP and ownership of the DST.
Only the edges leaving the fork toward the new input belong to the new
connection.

For remote branches, start at the input and search backward toward the
eligible retained anchors. As each reverse JUMP is followed, restrict
the possible origins to branches that can still satisfy the route
constraints. Check a reached retained DST before taking another JUMP.
A match can therefore finish the last STEP even when no further hop is
available.

The nearest connected DST can serve as the search hint without being
the only acceptable fork. Try nearby branches before continuing toward
the source hint. If the depth bound prevented a join, a deeper pass can
admit more distant branches. Share the available work between alternative
predecessors so that a difficult first branch does not consume every
attempt.

When Moving also needs an independent driver probe, it can reserve part
of the Landing allowance for that probe. Exhausting the retained search
does not establish that the driver cannot reach the input.

**Locations.** `RouteAnchorJoins.cpp`: `routeBackwardToAnchor()` and
`routeBackwardToAnchors()`. `FastBackwardSearch.cpp`:
`TraceRouteBackward::fastBackwardSearch()`. `RouteMoving.cpp`: retained
Landing probes.

### 3.3.9. Landing through occupied resources

**Problem.** A valid terminal path can be blocked at the ingress DST or
at a JOINT after the arrival. Cutting the incoming connection in both
cases would unnecessarily disconnect a usable branch.

**Solution.** Identify the occupied resources on the exact path. If the
DST is occupied by another route, its arrival is part of the conflict.
If the DST is free or is a retained arrival of this net, check the
following JOINTs separately. For example, on `DST -> JOINT -> LOCAL`,
a contested JOINT alone does not require replacing a retained JUMP into
the DST.

Recheck the terminal edges, live leases and packed input reservations
before attempting a cut. An occupied or reserved destination LOCAL cannot
be acquired by preempting the Landing. For a typed path, validate the
actual edges rather than substituting a different path with the same
endpoints.

`preemptLandingTerminal()` checks the affected owners and requires a
complete replacement for each displaced connection. If any proof fails,
the proposed Landing cannot be accepted. The replacement procedure
belongs to Preemption.

**Locations.** `RoutePreemption.cpp`: `validLandingEdges()`,
`RouteDesign::preemptLandingTerminal()` and `tryLandingReplacement()`.
`RouteMoving.cpp`: `occupiedHeldLandingJoints()`.

### 3.3.10. Landing completion and failure

**Problem.** Reaching an ingress, stopping a search and accepting a route
are different events. A failed search can also leave a useful fragment
that must not be installed as a route.

**Solution.** Build the suffix from the ingress toward the mapped input.
For example, a reverse walk from the input through JOINT B and JOINT A to
a DST produces `DST -> JOINT A -> JOINT B -> LOCAL`. Join the first edge
to the existing arrival without adding another incoming JUMP or claiming
a retained DST again.

Pass the candidate to the continuation. On rejection, unwind the temporary
leases and try another path while the search is allowed to continue.
Inspect the result rather than interpreting a callback's request to stop
as proof of success:

- `success` records acceptance of the connection.
- `free_terminal_ingress_disconnected` rules out free physical ingress
  under the checks in 3.3.4. It does not rule out occupied Landing.
- A depth cutoff leaves open the possibility of a longer connection.
- `expansion_limit_reached` reports exhaustion of the shared expansion
  allowance. A local work limit or cancellation can also stop exploration
  without proving disconnection.

The typed walk can retain a blocked predecessor or an exhausted path in
`diagnostic_fragments`. If no fragment is available, the physical ingress
check can supply evidence of a blocker. These fragments explain failure;
they are not an accepted suffix.

**Locations.** `RouteLanding.cpp`: `TerminalSearch::enter()`,
`retainTypedDiagnostic()`, `retainBlockedPhysicalIngress()` and
`RouteEndpoints::visitBackwardTerminals()`. `RouteEndpoints.cpp`:
`RouteEndpoints::appendTerminal()`.
