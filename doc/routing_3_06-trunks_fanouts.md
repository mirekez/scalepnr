## 3.6. Trunks and Fanouts (test family 6)

A driver can supply several sink inputs from one physical output port.
The router connects these inputs by building a routing tree. The first
completed connection establishes the trunk. Each additional connection
is a Fanout which can branch from the trunk or from a previously
completed Fanout.

```text
                           +---------- Sink B
                           |
Driver ===== Fork 1 =======+========== Sink A
                |
                +-------- Fork 2 ----- Sink C
                             |
                             +-------- Sink D
```

Suppose the router connects Sink A first. The route to Sink B borrows
the part of the trunk leading to its fork. The route to Sink C branches
earlier, at Fork 1. Once that connection is complete, the router can reach
Sink D by branching at Fork 2 instead of tracing another path from the
driver.

The **shared prefix** runs from the driver to the branch point. The
**private suffix** runs from that point to the new sink. Part of this
suffix can become a shared prefix when another sink is connected.

The trunk is not necessarily the shortest routable path to any sink.
The router chooses a connection to try first, then searches for its
route. If the source tree loses its last complete exit, another connection
can become the trunk candidate.

### 3.6.1. Selecting the trunk

**Problem.** Several connections can leave the same physical output.
Routing each one independently would make them compete for the same driver
resources. The router must decide which connection will establish the first
exit.

**Solution.** The router groups connections by physical driver instance and
output port. The RTL net name alone does not identify a source tree.
Several RTL nets can refer to the same physical output, while different
output ports of one driver can supply independent trees.

For a source without a routed exit, the router schedules one connection
as a Generic task. It compares the placement of the candidate sinks using
the Manhattan distance between the driver Tile and the sink Tile:

```text
distance = abs(driver.x - sink.x) + abs(driver.y - sink.y)
```

A nearer sink replaces the current Generic candidate. The displaced
connection becomes a Fanout. Equal distances do not justify replacing
the current candidate. A connection with missing endpoint placement
receives the maximum distance, so a placed alternative takes preference.

For example, if a driver at `(2, 3)` supplies inputs at `(7, 3)` and
`(3, 5)`, their distances are five and three. The second connection
becomes the initial trunk candidate. This comparison does not inspect
the available Crossbar paths, count JUMPs or reserve any resources.

Distributed constants have a separate routing queue. Their physical
roots are available at the target Crossbars, so they do not require a
Generic trunk followed by Fanout branches.

**Locations.**

- `src/pnr/route/RouteDesign.cpp:8799-8820` — source key and distance.
- `src/pnr/route/RouteFanouts.h` — `selectNearestGenericSeeds()`.
- `src/pnr/route/RouteDesign.cpp:9143-9148` — distributed constants.

### 3.6.2. Routing trunks before Fanouts

**Problem.** A Generic task in the queue does not yet provide a route from
which another connection can branch. Conversely, incremental routing can
start with a usable source tree even when its original trunk task is absent
from the queue.

**Solution.** Basic routing normalizes its pending tasks before routing the
seeds. It identifies the physical source of each task and checks both the
retained routes and the candidates already selected for this pass.

- If the source has a complete routed exit, the new connection can
  use that tree. The router defers it to the Fanout queue.
- If the source has no complete exit, the router keeps one Generic
  candidate in Basic. A pending Fanout can take this role when no
  Generic candidate has yet been selected.
- Once the pass has a candidate for that source, the router defers its
  remaining connections, including duplicate Generic candidates.

The router deduplicates the resulting queues. Deferring a connection
does not create a route binding with a usable exit. The actual route
must be established before a sibling can use it.

Unresolved trunk work can require Moving Trunks before the Fanouts
stage starts. At the handoff, the earlier routing queue must be empty.
The router activates the deferred Fanout queue, resets the pass state
and starts the Fanouts stage with Fanout preemption enabled.

The source tree can change between scheduling and execution. When
Fanout routing finds no usable seed, it changes the task to Generic.
A caller requiring a complete connection immediately tries the Generic
route instead of treating the role change as a completed connection.

**Locations.**

- `src/pnr/route/RouteDesign.cpp:9044-9141` — Basic normalization.
- `src/pnr/route/RouteDesign.cpp:10365-10374` — Fanouts handoff.
- `src/pnr/route/RouteFanouts.cpp:843-867` — missing seed recovery.
- `src/pnr/route/RouteFanouts.cpp:1870-1909` — complete exit lookup.

### 3.6.3. Building and maintaining the shared routing tree

**Problem.** A source tree connects many sinks, but each sink must retain
an identifiable route. The router needs to find the physical branch points
of that tree without treating each occurrence of a shared path as a
different routing resource.

**Solution.** A `NetRouteBinding` identifies one connection and refers to
the route storage through its owner and route index. The stored route
contains the Wire fragments describing the connection. The router attaches
the binding to the net and registers the Tiles used by the route.

A binding can describe incomplete work. Such a route may be useful for
continuing its own connection, but the router collects completed source
exits as the seeds for other connections.

The router uses two indexes for different purposes:

1. `source_route_nets` identifies the nets belonging to a physical
   source. The router inspects their bindings for matching source ports
   with routed exits.
2. `fanout_branch_indexes` records the reusable arrivals and endpoints
   found on those routes. It also records the number of existing forks
   on each Tile for branch selection.

When no source index entry exists, the router can discover bindings by
examining the module. For a generated passthrough, this lookup can also
find the upstream trunk or a compatible sibling passthrough supplied by
the same upstream source.

The router excludes the binding being routed. For every other eligible
binding it identifies the connected driver output, terminal pins and
physical arrivals. An arrival can be represented by a typed edge ending
at a DST or by a Crossbar fragment with a JUMP. Where necessary, the
router resolves the JUMP to determine the receiving Tile and DST.

The branch index records the route owner, route index and prefix length
needed to reach each arrival. It indexes each physical `(Tile, DST)`
only once, even when the arrival appears in several sink routes.

The index is local to a routing pass. Before using a stored prefix, the
router checks its owner, bounds and route completeness again. Removing
a binding can invalidate references, so the router reacquires the
binding before examining surviving siblings.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:31-167` — source and passthrough seeds.
- `src/pnr/route/RouteFanouts.cpp:198-264` — indexed seed lookup.
- `src/pnr/route/RouteFanouts.cpp:803-850` — retained route discovery.
- `src/pnr/route/RouteFanouts.cpp:880-1073` — physical branch index.
- `src/pnr/route/RouteFanouts.cpp:1542-1561` — prefix validation.
- `src/pnr/route/RouteFanouts.cpp:1853-1918` — source and pass indexes.

### 3.6.4. Selecting a branch point

**Problem.** The nearest retained arrival may have no usable outgoing
connection. Always branching from the original trunk can also exhaust its
available exits while newer branches still have free resources.

**Solution.** The router considers arrivals on every completed connection
of the source tree. For each arrival it measures the Manhattan distance to
the nearest Crossbar mapped to the new sink input. If there is no mapped
candidate, it uses the placement of the sink Tile for this distance.

A fork normally starts at a connected DST. The router checks that the
DST is busy and counts the free SRC nodes accessible from it. An SRC
without a physical destination does not contribute to this count.
The router counts direct exits first. When none are available, it
examines exits reachable through free internal transit.

The router collects branch candidates in the following order:

1. Visit increasing distances from the sink.
2. At the same distance, visit Tiles with fewer existing forks first.
3. Within each such group, prefer arrivals with more than two free
   exits. Keep arrivals with one or two free exits as fallbacks.
4. Preserve the existing tree order for otherwise equivalent choices.

An arrival on a destination Crossbar is a special case. It can provide
a local Landing without any further outgoing JUMP, so it remains a
candidate even when its free-exit count is zero.

Away from the destination, a saturated arrival is normally rejected.
If the preemption policy permits an occupied Takeoff check and the
Crossbar provides the appropriate SRC mapping, the router can retain
the arrival behind the candidates with free exits.

The task's branch offset rotates the ordinary candidate list between
attempts. Occupied candidates are appended after this rotation. The
connected driver output comes last, allowing another Takeoff when a
short trunk has no expandable downstream arrival. Rotation cannot
move this last resort ahead of the ordinary forks.

For example, an arrival with one free exit can be tried before a more
distant arrival with four exits. The free-exit preference applies within
a distance and fork-count group, not across the entire source tree.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:266-292` — available fork exits.
- `src/pnr/route/RouteFanouts.cpp:829-842` — sink distance.
- `src/pnr/route/RouteFanouts.cpp:907-953` — connected source starts.
- `src/pnr/route/RouteFanouts.cpp:1091-1180` — arrival eligibility.
- `src/pnr/route/RouteFanouts.cpp:1184-1252` — ranking and rotation.
- `src/pnr/route/RouteFanouts.cpp:1361-1372` — target rotation.

### 3.6.5. Reusing existing routing resources

**Problem.** A retained route already occupies the resources that carry its
signal. The router must distinguish a legal continuation of that signal
from an attempt to use a resource driven by another output.

**Solution.** A retained branch is an electrical connection, not simply a
location on the device. The router must identify the connected node and the
source that supplies it. Reaching the same Tile through a different node is
not sufficient.

For a downstream branch, the retained prefix ends at the selected
arrival. The router can describe the new connection by a fork after
that arrival followed by the new suffix. It does not need to acquire
a second independent route from the driver to the fork.

When another Takeoff is needed, the router retains the source endpoint
rather than copying the first trunk's inter-Tile hops. It rejects a
source LOCAL owned by a different endpoint. This also allows a complete
LOCAL-to-LOCAL trunk to supply the driver start for a remote Fanout.

At the destination the router distinguishes several forms of reuse:

- **Exact LOCAL.** The retained terminal LOCAL must be among the
  mapped input nodes for the new sink. A foreign physical source
  owning that LOCAL prevents this reuse.
- **Common Landing.** A different free input pin can share an existing
  compact Landing when its legal input path uses the same terminal
  DST and JOINT sequence.
- **Partial Landing.** The router can reuse a live DST and first JOINT
  owned by the same source, then complete the Landing through an
  available continuation. An additional JOINT must not be busy or
  reserved for another packed input.
- **Typed Landing.** The router can inspect an existing local edge
  sequence and branch from an eligible retained DST, JOINT or LOCAL
  whose owners match the physical source. The new local path must
  still reach a mapped input.

Shared fragments do not grant a new independent lease on the retained
prefix. When a compact terminal continuation differs from the original
fragment, the router records the appropriate claims for the reused
nodes and the new continuation. Removing that connection must not
release resources still required by the original Landing.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:907-953` — source LOCAL ownership.
- `src/pnr/route/RouteFanouts.cpp:1563-1605` — fork and route storage.
- `src/pnr/route/RouteFanouts.cpp:1931-2023` — exact LOCAL reuse.
- `src/pnr/route/RouteFanouts.cpp:2025-2111` — compact Landing reuse.
- `src/pnr/route/RouteFanouts.cpp:2115-2142` — typed Landing starts.
- `src/pnr/route/RouteFanouts.cpp:2151-2174` — terminal claims.

### 3.6.6. Routing a new Fanout branch

**Problem.** Selecting a branch point establishes where the new connection
can start. It does not establish that a legal path exists from that point
to the requested sink input.

**Solution.** The router first checks whether the sink connection is
already complete. If so, it refreshes its binding and Tile registration
without starting another search.

For a new branch, the router first tries to share an existing terminal
as described in section 3.6.5. If this succeeds, it records a completed
connection without tracing another branch.

Otherwise, the router checks each mapped destination Crossbar for a
live retained arrival. It excludes leased and busy input pins, busy
JOINTs, JOINTs reserved for packed inputs and known dead ends. If an
arrival can reach a remaining pin, the router puts both that arrival
and its destination Crossbar first. This changes the search order;
it does not yet commit the Landing.

For example, suppose the route to Sink C already passes through the
Crossbar of Sink D. If its DST can reach the input of Sink D, the
new branch needs only a local path. Counting free outgoing SRCs
would miss this opportunity on a saturated Crossbar.

If no such local path is available, the router can also check an
occupied direct JUMP under the conditions described in section 3.6.8.

For a remote connection the router pairs each candidate start with a
mapped destination Crossbar. It retrieves the retained prefix, resolves
the input pins on the selected Crossbar and supplies these constraints
to `traceFixedConnection()`.

The search can connect the endpoints in either direction:

- [Backward tracing](routing_3_01-backward_trace.md) works from the
  sink towards an eligible retained start. The resulting connection
  must join the actual retained node.
- [Forward tracing](routing_3_02-forward_trace.md) works from an
  eligible start towards the sink. Reaching the destination Tile
  still requires a valid [Landing](routing_3_03-landing_route.md).

A branch which leaves from the driver endpoint also requires a legal
[Takeoff](routing_3_04-takeoff_route.md). The retained output does not
make every outgoing SRC or physical JUMP available.

When the search returns a nonempty route, the router revalidates the
prefix. For a retained arrival it inserts a fork after the last
retained fragment. For a driver start it prepends the source endpoint.
It then installs the new route in the sink's storage, attaches the net
binding and registers the route Tiles.

When replacing an existing route, the router preserves any surviving
source prefix before releasing the old fragments. If the new route
cannot be installed, the router releases the newly traced fragments.

An accepted partial route records progress but does not complete the
task. A completed route can supply branch points for later Fanouts.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:528-552` — completed connections.
- `src/pnr/route/RouteFanouts.cpp:1404-1412` — terminal reuse.
- `src/pnr/route/RouteFanouts.cpp:1414-1454` — local Landing priority.
- `src/pnr/route/RouteFanouts.cpp:1542-1647` — route installation.
- `src/pnr/route/RouteFanouts.cpp:1685-1802` — fixed branch tracing.
- `src/pnr/route/RouteFanouts.cpp:1806-1838` — alternatives and retry.

### 3.6.7. Continuing and backtracking a partial branch

**Problem.** A branch can make useful progress without reaching its sink.
Starting again from the driver loses that progress. Removing too much of
the partial route can also disconnect a working sibling.

**Solution.** The router continues from the retained private end using
`extendPartialRoute()`. The task's search levels preserve alternatives at
earlier decisions, so that returning to a parent does not require repeating
every choice at that parent.

Completing the route or extending its private suffix resets the
branch retry count. A continuation which makes no progress can instead
consume a retry. The branch retry limit is four.

When continuation fails, the router distinguishes a blocked frontier
from an attempt that has not established that the frontier is blocked.
The action depends on the blocked state and the number of remaining
private Crossbar fragments.

A backstep removes the last private route step. The router can then
resume the preceding decision, including the shared fork when the last
private child has been removed. Incremental routing can yield after
the backstep. A completion-only caller can immediately continue
unwinding the private path.

A shared-only prefix with suspended search levels is still an active
branch root. The router must try its remaining alternatives. Without
suspended search levels, a shared-only replica is stale and can be
discarded without consuming another branch rotation.

When the branch is exhausted or reaches its retry limit, the router
can discard the private suffix and its shared-prefix replica. It clears
the suspended search and advances the branch selection state. The
shared prefix's owner retains its route.

A task which acquires the Fanout role after a sibling completes may
still own its original trunk prefix. During Fanout routing, the router
protects that prefix instead of applying the ordinary borrowed-branch
backstep and rotation rules.

Outside Moving, a shortened Fanout can be resumed recursively by
`routeNetTask()`. The wrapper permits at most 15 task levels. It
recurses only when a failed attempt shortened the retained route and
the task is still a Fanout. This is a limit on task resumption, not a
limit of 15 physical JUMPs.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:408-442` — rotation and retry limit.
- `src/pnr/route/RouteFanouts.cpp:562-613` — shared and owned prefixes.
- `src/pnr/route/RouteFanouts.cpp:614-712` — continuation and progress.
- `src/pnr/route/RouteFanouts.cpp:714-800` — backsteps and rotation.
- `src/pnr/route/RouteDesign.cpp:5380-5405` — task resumption depth.

### 3.6.8. Handling blocked Fanouts and shared search budgets

**Problem.** A large source tree can offer many branch points for the same
blocked input. Giving every branch a full independent search allowance can
repeat expensive work without improving the chances of reaching the sink.

**Solution.**

**Free and occupied entries**

A sink with no free compact Landing may still have a free typed path.
The router therefore distinguishes failure of the compact check from
failure of the wider ingress search.

A special check applies during completion-only Fanout routing when
there is one target Crossbar, no preferred same-Tile Landing and a
non-IOB sink. Both route and Fanout preemption must be enabled.

1. Inspect the compact Landing entries for the free mapped input pins.
   Ignore paths through unavailable JOINTs. If any eligible entry has
   a free DST, keep the ordinary search order.
2. Otherwise, collect the occupied entry DSTs. Look for a saturated
   branch on another Tile within the search window whose JUMP reaches
   one of those exact DSTs. Check whether the Takeoff can be preempted.
3. Before giving this branch priority, run the Backward terminal
   search for a free typed ingress. A free ingress preserves the
   ordinary order. So does an interrupted search or an exhausted
   allowance. Only a finished negative check with work left moves the
   occupied candidate to the front.

This exception changes which branch is tried first. It does not
authorize a cut merely because the compact entries are busy.

**Branch attempts and search depth**

The router limits the number of ordinary branch and destination pairs
examined during a placed Fanout attempt. The limit is 64 pairs, not
64 branches for each destination. The router ranks the candidates
before applying this limit. Synchronous reconnection outside the
limited case can examine the complete branch tree.

For one pair, let `d` be the distance between its selected start and
destination Crossbars. The fixed-connection depth passed to the search
is calculated separately from the number of candidate pairs:

```text
depth = min(64, max(iteration_limit, d + 4, 2 * d + 8))
```

The maximum search depth and the maximum number of candidate pairs
are independent limits even though both use the value 64.

**Shared Landing work**

For completion-only Fanout routing with multiple candidate pairs, the
router shares a Landing allowance between the alternatives. The
initial allowance is the full search work per hop multiplied by the
search hop limit for the diagnostic radius.

The unit of work here is `full_search_states_per_hop`, equal to ten
times `fixed_trace_budget`. The initial Moving placement allowance
is two such units. The disconnected Landing allowance is twice the
initial Moving placement allowance, or four units.

With more than four candidate pairs and an eligible movable, non-IOB
sink, the router can first check whether the free component of the
sink reaches a retained start. The check consumes work from the same
allowance. If the component is disconnected, the router caps the
remaining work for occupied endpoint checks at four units less the
work already spent on the component check.

The router sets aside half the remaining Landing allowance for a
short first pass. It divides this work among the remaining pairs and
caps each short search at one full hop's work. Each search charges
the states it actually spends.

A failed short search which consumed its entire allowance can qualify
for a deeper attempt. After the first pass the router returns to these
pairs while shared work remains. A failed search that returned with
unused work does not qualify merely because it failed.

When the ordinary alternatives are exhausted, the router can try the
Moving connection tracer. If that also fails, the task's branch offset
advances by the number of attempted pairs, or by one if no attempt was
possible. A later attempt can therefore examine different starts.

Exhausting an allowance is not proof that the source and sink are
physically disconnected. It ends the applicable search or passes the
connection to another routing operation.

**Locations.**

- `src/pnr/route/TraceRouteCommon.h:75-77` — search work units.
- `src/pnr/route/RouteFanouts.cpp:1076-1089` — candidate collection.
- `src/pnr/route/RouteFanouts.cpp:1456-1499` — exact occupied entry.
- `src/pnr/route/RouteFanouts.cpp:1500-1531` — free typed ingress.
- `src/pnr/route/RouteFanouts.cpp:1533-1540` — branch and target pairs.
- `src/pnr/route/RouteFanouts.cpp:1651-1684` — shared Landing work.
- `src/pnr/route/RouteFanouts.cpp:1693-1700` — short search allowance.
- `src/pnr/route/RouteFanouts.cpp:1724-1767` — depth and work charging.
- `src/pnr/route/RouteFanouts.cpp:1806-1838` — deeper work and handoff.

### 3.6.9. Preserving trunks and Fanouts during rerouting

**Problem.** Repairing a single failed sink connection should not
disconnect the other sinks of the same driver. A different recovery is
needed when the damaged resource supplies the source tree itself.

**Solution.** The router distinguishes removing a private suffix from
displacing a source tree. In the example at the beginning of this chapter,
a failure beyond Fork 2 on the way to Sink D need not disturb Sink C.
Removing the path from Fork 1 to Fork 2, however, can affect both
connections.

For a failed Fanout, `trimFailedFanout()` locates the binding for that
specific connection and requests removal of its failed suffix. After
a successful trim it records the route change and clears the cached
branch indexes.

A route which starts at a retained fork can be repaired as a Fanout.
Its retained connection to the source separates the resources which
must remain in use from the suffix which can be replaced.

[Preemption](routing_3_05-preempt_route.md) must account for the
connections that still use a shared resource. Removing one binding
does not make every node described by that binding available to a
different signal. The router must preserve the surviving route or
establish a valid replacement for the affected connections.

When recovery requires source-tree removal, the router examines the
nets associated with the physical source. It checks the driver and
output port of each binding, skips explicitly retained routes and
collects the affected physical routes and their replacement tasks.

Basic routing already has deferred tasks for empty sibling connections.
The source-tree recovery operation can therefore omit such empty
bindings when rebuilding work for routes which actually owned physical
state.

If another usable exit survives, subsequent connections can branch
from it. Otherwise, queue normalization establishes one Generic seed
candidate and defers its siblings. The selected seed need not be the
connection which originally established the trunk.

**Locations.**

- `src/pnr/route/RouteDesign.cpp:6320-6378` — affected source bindings.
- `src/pnr/route/RouteDesign.cpp:9044-9141` — seed normalization.
- `src/pnr/route/RouteDesign.cpp:10604-10615` — failed suffix removal.
- `src/pnr/route/RouteFanouts.cpp:1583-1589` — surviving prefix.
- `src/pnr/route/RouteFanouts.cpp:1911-1926` — indexes and retained fork.
- `src/pnr/route/RoutePreemption.cpp:4475` — retained repair role.

### 3.6.10. Reconnecting trunks and Fanouts during Moving

**Problem.** Moving a sink can invalidate its private Landing without
invalidating the source tree. Moving a driver can affect several
connections at once. The router must determine which existing paths remain
useful before replacing the affected connections.

**Solution.** Moving checks whether another completed binding can supply
the source exit. The connection being detached cannot serve as its own
seed. When a sibling supplies the exit, the router can reconnect the input
as a Fanout. Without a usable retained tree, it must establish a connection
from the driver.

Moving traces a replacement suffix while keeping the retained tree
intact. The ordinary Fanout backstep can remove a sole Takeoff
after a failed continuation, so it is not an appropriate way to reject
a recursive Moving attempt.

**Reconnecting a held input**

Before relocating a cell, Moving can try to reconnect the input at
its existing placement. For a Fanout, the retained tree may offer
several starts. Failure at one of them is not a reason to detach
the other branches or immediately move the driver.

For a trunk without a retained branch, Moving examines the mapped
driver Takeoffs. The first JUMP determines an arrival from which
the remaining path must reach the input. A legal departure alone
does not establish that this suffix exists.

**Nearby and remote departures**

The ordinary placed Takeoff probe uses a depth of eight. A probe
which has already selected the first JUMP can use seven further
hops. The short in-corridor check uses three suffix hops. These
are limits on particular probes, not on every Moving connection.

A remote held trunk can require a wider search from its first
arrivals. In that case the suffix allowance can grow with the span
between endpoints:

```text
suffix_hops = 8 + max(8, span_hops)
```

This gives the wider check at least 16 suffix hops. It is distinct
from the separate 20-hop check for a remote held suffix. Neither
limit applies to ordinary Fanout branch selection.

A failed reconnection does not authorize removal of an unrelated
sibling. The remaining source exits determine whether subsequent work
continues as Fanout routing or requires a new Generic connection.

**Locations.**

- `src/pnr/route/RouteFanouts.cpp:170-189` — excluding the current route.
- `src/pnr/route/RouteFanouts.cpp:554-558` — Moving connection tracer.
- `src/pnr/route/RouteMoving.cpp:1778-1786` — placed Takeoff depth.
- `src/pnr/route/RouteMoving.cpp:1920-1926` — short suffix probe.
- `src/pnr/route/RouteMoving.cpp:2205-2208` — held Fanout work.
- `src/pnr/route/RouteMoving.cpp:3687-3780` — held input detours.
- `src/pnr/route/RouteMoving.cpp:5052-5199` — remote driver checks.
- `src/pnr/route/RouteMoving.cpp:14634-14698` — remote held suffix.
