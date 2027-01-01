## 3.10. Clock routing

A clock can drive many instances through a single physical output. The
router builds a shared tree for that output and stores a complete route for
each connected input. These two representations serve different purposes:
the tree lets the search reuse existing branches, while the individual
routes identify the resources needed by each sink.

Clock routing runs before [constant routing](routing_3_09-const_routing.md)
and ordinary signal routing. A later placement change can invalidate a
clock input. The router then repairs the clock network in a separate pass,
rather than treating the affected branch as an ordinary signal route.

### 3.10.1. Dedicated clock routing stage and resource protection

**Problem**

A clock network can require dedicated connections between Tiles as well
as resources in their Crossbars. If ordinary signals acquire these
resources first, a clock input may become unreachable. Conversely,
releasing a clock route to make room for another signal could disconnect
several sinks that share its trunk.

**Solution**

`RouteDesign::routeDesign()` starts the clock stage before the Const stage
and the four ordinary routing stages. It constructs `RouteClocks` with the
technology and device and passes the technology's clock collection to
`RouteClocks::routeDesign()`.

The two classes have different responsibilities:

- `RouteDesign` controls stage order, accounts for execution time and
  handles a failed stage. It also schedules a separate clock repair if
  later placement changes invalidate clock routes.
- `RouteClocks` identifies physical driver and sink pairs, places missing
  clock buffers, searches the device graph and installs the resulting
  routes. It reports statistics and failure information to the caller.

Protection operates at two levels. For a clock task with a logical net,
the router marks that net `route_protected`. Ordinary routing cannot
select it for preemption. At the device level, the clock router leases
the Crossbar nodes and endpoint pins used by the connection. Subsequent
searches see those occupied resources even though they do not participate
in clock-tree construction.

Protection does not prevent the clock router from adding a branch to its
own tree. The existing nodes are legal starting points for that operation.
Nor does protection mean that the route can never change: dedicated clock
cleanup can release branches when the placement no longer matches their
endpoints.

**Locations**

- `src/pnr/route/RouteDesign.cpp:8647-8683` — initial clock stage.
- `src/pnr/route/RouteClocks.cpp:1188-1527` — batch tree protection.
- `src/pnr/route/RouteClocks.cpp:1601-1859` — individual tree routing.
- `src/pnr/route/RouteDesign.cpp:10414-10462` — deferred clock repair.

### 3.10.2. Clock discovery and physical driver grouping

**Problem**

The name of a declared clock identifies a logical clock network, but does
not necessarily identify a single physical driver. A clock can feed a
register directly, enter a buffer or split across several buffers. The
router must recognize all of these connections without combining the
outputs of different physical drivers into one tree.

**Solution**

`RouteClocks::routeDesign()` resets its statistics and failure state,
activates deferred Crossbar types and collects the leaf instances of the
design. It examines the declared clocks and the eligible inputs of those
instances. Pending and completed sinks are skipped.

The router considers clocked inputs and the inputs of clock buffers. It
uses `findClock()` with the technology's clock-buffer information to
determine which declared clock reaches an input. It then answers a
different question with `input.follow()`: which output connection drives
this input immediately?

Only a physical blackbox driver can supply the source of a routing task.
A top-level logical port by itself does not identify a placed physical
output pin. For each physical connection the router builds a `ClockTask`
containing the source and sink, their ports, an optional logical net and
a name.

The grouping key is the driver's actual output connection, an
`rtl::Conn *`. Neither the declared clock name nor the driver instance
alone is sufficient. For example, consider the following connections:

```text
                  +--> register A.CK
input pad.O ------+--> buffer B.I
                  +--> buffer C.I

buffer B.O -------+--> register D.CK
                  +--> register E.CK

buffer C.O ----------> register F.CK
```

All six inputs can belong to the same declared clock. The pad output and
the two buffer outputs nevertheless require three physical trees. Buffer B
is a sink of the pad tree at `I` and a source of another tree at `O`.
Registers D and E can share a route from B, but cannot start a branch on
the tree driven by C.

The router skips an unused clock. A clock for which it counts sinks but
finds no physical fanout is a failure, not a successfully routed empty
tree. For a clock with physical work, it places the unplaced sources before
routing the groups. This also establishes the locations of buffer inputs
that must be reached by upstream trees.

**Locations**

- `src/pnr/route/RouteHelpers.cpp:315-335` — logical net lookup.
- `src/pnr/route/RouteHelpers.cpp:635-660` — leaf instance collection.
- `src/pnr/route/RouteClocks.cpp:984-992` — `ClockTask`.
- `src/pnr/route/RouteClocks.cpp:1911-2009` — discovery and grouping.

### 3.10.3. Clock buffer placement and site selection

**Problem**

A clock buffer needs both an input that the upstream driver can reach
and an output from which the downstream clock tree can start. An unused
site of the correct type is not sufficient if either port has no mapping
to the routing graph.

**Solution**

`placeClockBuffer()` preserves an existing placement. For an unplaced
buffer it identifies the input and output connections and establishes a
preferred source position. It uses the input driver's coordinates when
available and otherwise uses the center of the device.

The site search combines physical compatibility, connectivity and distance:

1. Examine Tiles with routing access and look for compatible sites that
   are not already occupied.
2. Check the site's input and output pin mappings. The site must support
   the required clock-buffer connections.
3. Temporarily assign the candidate Tile and site position to the buffer.
   Resolve numeric endpoints for its input and output using the same
   `endpointNodes()` lookup that the clock router uses during routing.
4. Restore the trial placement. Reject candidates that cannot provide the
   required routing endpoints.
5. Compare the scores of the remaining candidates and retain the first
   candidate with the lowest score.

The placement metric is:

```text
score = source_distance + 4 * average_sink_distance
```

`source_distance` is the Manhattan distance between the candidate and the
preferred source. For `average_sink_distance`, the router sums Manhattan
distances from the candidate to the placed fanout sinks and divides by
the number of those sinks using integer division. With no placed sinks,
the second term is zero.

For example, a site at distance 3 from the source and at distances 2, 4
and 5 from the placed sinks receives a score of `3 + 4 * 3 = 15`. The
integer average is computed before multiplication. A candidate that ties
this score does not displace the earlier candidate.

The factor of four favors proximity to the downstream sinks. It does not
estimate path delay, balance clock insertion delays or minimize skew.
Likewise, resolving both endpoints establishes that they exist, not that
a free path between each driver and sink has already been found.

The router commits the selected Tile and site position and increments
`buffers_placed`. If it cannot place the buffer, it reports the failure
with information about the examined sites rather than starting a tree
from an unplaced source.

**Locations**

- `src/pnr/route/RouteHelpers.cpp:781-835` — occupancy and site pins.
- `src/pnr/route/RouteClocks.cpp:996-1175` — `placeClockBuffer()`.
- `src/pnr/route/RouteClocks.cpp:268-438` — trial endpoint resolution.

### 3.10.4. Physical clock pins and routing endpoints

**Problem**

A logical port such as `CK` is not a Crossbar node number. Its physical
pin depends on the cell and site, and the Crossbar that serves the pin
can reside in a different Tile. Using only the placement coordinates or
only a LOCAL number can connect the wrong endpoint.

**Solution**

`endpointNodes()` takes a placed instance, a logical port and a pin
direction. It returns an empty list if the instance has no resource Tile
or cell reference. Each candidate `Endpoint` records:

- `resource_tile` — the Tile containing the placed resource.
- `route_tile` — the Tile whose Crossbar exposes the routing endpoint.
- `local` — the LOCAL node number in that Crossbar.
- `resource_node` — the node number for the resource-side pin.
- `physical_pin` — the pin name used to describe the physical endpoint.

For each candidate routing Tile, the router computes the coordinate
difference from the resource Tile. That difference distinguishes mappings
to Crossbars of the same type at different relative positions.

Direct matching against site pins is valid only when the placed cell is
compatible with the modeled site. For each matching pin and direction,
the router tries the routing Tile type and then the Crossbar type, using
the relative position. If these give no nodes and the two Tiles are
colocated, it also tries the site pin without a route-type constraint.

The router additionally queries the resource's cell-specific port mapping
with `getPinNodesForRouteType()`. This lookup uses the cell type, logical
port, placed position, direction, route type and relative position. It
tries the routing Tile type before the Crossbar type.

The search for routing Tiles proceeds in the following order:

1. Try `device.routeTile(*resource)`.
2. If no endpoint was found, examine physical Tiles on successive
   Manhattan rings around the resource. For a ring of radius `d`, use
   every offset satisfying `abs(dx) + abs(dy) == d` and resolve the
   routing Tile of each existing physical Tile.
3. Finish the first ring that supplies candidates, then stop. The outer
   limit is six Tiles. The router does not collect candidates from all
   six rings once a nearer ring succeeds.
4. If the result is still empty, use `getOutputPinNodes()` for an output
   or `getPinNodes()` for an input, with the resource's normal routing
   Tile. Resolve the resource node with `getResourceNodeNum()`.

For mapped pins, each set bit in the node mask identifies a possible
LOCAL. The pin map supplies its resource node through `findResourceNode()`.
The router rejects missing Crossbars and out-of-range LOCAL numbers. It
deduplicates candidates by routing Tile, LOCAL and resource node.

The routing graph uses a narrower identity: a target is the exact LOCAL
on the exact routing Tile. Different resource mappings may therefore
refer to the same graph node. Root selection and sink selection use the
graph identity; route construction also needs the resource-side fields.

The six-Tile radius applies to endpoint discovery only. It is not a limit
on the length of the clock tree or on the distance from a driver to its
sinks.

**Locations**

- `src/pnr/route/RouteClocks.cpp:98-105` — `Endpoint`.
- `src/pnr/route/RouteClocks.cpp:268-306` — candidate validation.
- `src/pnr/route/RouteClocks.cpp:308-383` — site and cell pin mappings.
- `src/pnr/route/RouteClocks.cpp:385-438` — rings and fallback lookup.
- `src/pnr/route/RouteClocks.cpp:523-528` — graph target identity.

### 3.10.5. Clock routing graph and forward traversal

**Problem**

A clock route may cross several nodes within one Crossbar, follow a
dedicated LOCAL connection to another Tile or use a physical jump. A
search based only on Tile adjacency would miss the internal connections
and could accept an unrelated LOCAL on the destination Tile.

**Solution**

The clock router uses `TreeSearchNode` as its `RouteNode`. A lookup key
contains the Tile coordinates, node type and node number. Equal numeric
values in different node types do not identify the same resource.

| Node type | Role in the routing graph |
|---|---|
| `LOCAL` | Pin access, local connectivity or a dedicated LOCAL link |
| `JOINT` | Intermediate connection within a Crossbar |
| `SRC` | Source of a physical forward jump |
| `DST` | Destination of a physical forward jump |

`visitAllClockTreeEdges()` enumerates outgoing edges in two steps. First,
`visitAllAdjacentLocalNodes()` supplies the adjacent nodes in the same
Crossbar. `visitAllLocalForward()` exposes one edge at a time. Next, a
LOCAL can follow an explicit LOCAL target, or an SRC can follow a forward
jump to its physical DST. A dedicated LOCAL transition does not require
an intermediate SRC-to-DST jump.

Both individual and batch searches enter `visitAllClockTreePaths()` with a set
of starting nodes and two callbacks:

- `reached(current)` inspects the current node. It can finish the search,
  stop expansion of that node or allow expansion to continue.
- `admit(current, next)` examines a proposed edge. On acceptance it
  records the child's first predecessor and its path history.

`visitAllClockTreePaths()` passes a clock layer to `visitAllFastForward()`. Every
starting node is at distance zero. The engine checks stack space,
processes one distance layer and collects admitted children for the next
recursive call. The layers exist only for the duration of this blocking
search.

Distance counts graph edges. Three successive edges within one Crossbar
cost three layers, and a single inter-Tile jump costs one. The clock
search does not use the angle-ordered Takeoff requests of ordinary
[Forward tracing](routing_3_02-forward_trace.md). The first endpoint
reached is not necessarily the one with the shortest physical wire or
lowest delay.

**Occupancy and directional deadends**

`nodeBusy()` reads the busy mask corresponding to the node type:
`local_busy`, `joint_busy`, `src_busy` or `dst_busy`. A node occupied by
another route is not free for a new branch. Nodes already in the clock
tree are available as starting points.

A forward SRC deadend is different from an occupied SRC. In `extendTree()`
the router checks `src_deadend` and asks `TraceRouteForward::isDeadend()`
about the routing coordinates of the possible targets. It rejects the
marked SRC only if none of those targets permits its use. The check applies
both to a current node and to a proposed child.

A direct destination anchor does not require an outgoing jump beyond the
destination. A dedicated LOCAL-only path has no SRC to mark. Learning a
forward mark belongs to `TraceRouteForward` and requires its complete
next-Tile SRC-mask condition. A busy node or a failed clock connection
alone does not establish that condition. The batch admission callback
does not repeat the target-specific deadend predicate of `extendTree()`.

**Path-local Tile visits**

`CombinatorialTileVisits` stores counts in a persistent numeric tree.
The initial Tile counts once. Crossing into a different Tile appends a
visit; another edge within the current Tile does not. Entering a Tile
whose count has already reached `COMBINATORIAL_TILE_VISIT_LIMIT` rejects
that candidate transition.

A parent edge stores the root of the corresponding history. Incrementing
a count copies the affected part of the history while alternative paths
share the unchanged parts. Thus two branches can use the same Tile
without spending each other's visit allowance. A branch added to an
existing tree inherits the history from the physical root to its starting
node, even though that node starts the new search at distance zero.

**Locations**

- `src/pnr/route/RouteClocks.cpp:36-72` — typed node keys.
- `src/pnr/route/RouteClocks.cpp:107-255` — persistent visit histories.
- `src/pnr/route/RouteClocks.cpp:442-514` — busy masks and node leases.
- `src/pnr/route/RouteClocks.cpp:530-601` — individual search callbacks.
- `src/pnr/route/FastSearchDevice.cpp:85-114` — clock edges and entry.
- `src/pnr/route/FastForwardSearch.cpp:276-299` — distance layers.
- `src/pnr/route/LocalSearch.cpp:895-930` — local adjacency.

### 3.10.6. Shared clock trees and incremental sink connection

**Problem**

Routing each sink independently from the driver repeats work and can make
the router encounter its own occupied trunk. A subsequent sink may be
only one edge away from an established branch even though it is many
edges away from the source.

**Solution**

A `ClockTree` contains the selected graph root and its physical endpoint,
a set of node keys, a parent map and the Tile visit histories. Each
`ParentEdge` contains a predecessor, a flag indicating whether that
predecessor is valid and an index into the visit histories.

For an individual search, `routeTaskTree()` resolves the candidate
source endpoints and the first sink's input endpoints. It first tries to
recover a retained tree. If there is no usable tree, it must choose a
root that can actually serve the first sink:

1. Examine candidate source LOCALs in endpoint order. Skip busy roots.
2. Initialize the trial tree with the candidate root and its initial
   Tile visit. Lease the root provisionally.
3. Call `extendTree()` with the first sink's possible endpoints.
4. Keep the first successful root. Release the provisional root after
   an unsuccessful attempt before trying another candidate.

`extendTree()` constructs a set of target LOCAL keys and a temporary
search parent map. It puts every existing tree node into the starting
layer, together with that node's original Tile visit history. These
starting entries have no predecessor in the temporary search. Their
actual predecessors remain in the clock tree.

The search stops at the first eligible target. It does not revisit a key
already in the search map, enter a busy node outside the tree or exceed
the path-local Tile visit limit. The first admitted edge to a new node
determines its temporary parent.

On success, the router walks backward from the selected target until it
finds a node already in the tree. It reverses the newly discovered suffix,
copies its parent entries into the tree, inserts the new node keys and
leases the added nodes. It does not lease every node explored during the
search. If the target is already a tree node, the suffix is empty.

For example, after the first sink has been connected, the tree might be:

```text
root --> P --> Q --> sink A
```

If the next search reaches sink B through `Q --> R --> sink B`, it adds
only the new suffix:

```text
root --> P --> Q --> sink A
               |
               +--> R --> sink B
```

The search for a third sink can start at `R`, `Q`, the root or any other
tree node. Neither the first route nor the common trunk needs to be
routed again. Section 3.10.8 explains why the stored route for B still
contains the path from the root through P and Q.

**Locations**

- `src/pnr/route/RouteClocks.cpp:107-112` — `ParentEdge`.
- `src/pnr/route/RouteClocks.cpp:257-264` — `ClockTree`.
- `src/pnr/route/RouteClocks.cpp:518-601` — start set and search.
- `src/pnr/route/RouteClocks.cpp:603-626` — suffix reconstruction.
- `src/pnr/route/RouteClocks.cpp:1601-1859` — root trials and sink loop.

### 3.10.7. Batch routing of high-fanout clock networks

**Problem**

With individual extension the router starts another search for each new
sink. A high-fanout clock can make those searches visit the same region
of the device repeatedly. A retained tree with many starting nodes can
also make repeated initialization expensive.

**Solution**

`routeTaskTree()` selects a strategy for the task group belonging to one
physical output. The decision uses the number of tasks to route and
whether the first task's net already has route bindings.

| Tasks | Existing bindings on first net | Strategy |
|---|---|---|
| 1 | No | Individual extension from a new root |
| 1 | Yes | Individual extension with retained-tree seeding |
| 2–31 | No | Individual extension |
| 2–31 | Yes | Batch construction |
| 32 or more | Either | Batch construction |

The threshold applies to the current group, not to the total number of
sinks on all physical outputs of a declared clock. Existing bindings
select the batch strategy for multiple tasks; whether those bindings can
actually seed a tree is checked separately.

`routeTaskTreeBatch()` resolves the source candidates and all sink
endpoints before traversal. A sink with no physical endpoint is a mapping
failure. The router builds an index from target LOCAL keys to tasks.
Several endpoints can serve one task, and the same physical LOCAL can
satisfy several tasks.

For a retained tree, the starting layer contains its existing nodes and
their visit histories. Otherwise each trial starts from a free candidate
source LOCAL with a provisional lease. The batch search then:

1. Checks each reached LOCAL against the target index. It records the
   first endpoint reached for each task that has no selection yet.
2. Continues the traversal while other tasks still need endpoints. It
   can finish as soon as all targetable tasks have been reached.
3. Admits previously unseen free nodes subject to the Tile visit limit
   and records the first predecessor for each admitted node.

One traversal can therefore supply paths for many sinks. Unlike
individual extension, the batch search does not restart at distance zero
from each newly selected branch as soon as a sink is reached.

A retained tree fixes the root. For a new tree, the router accepts the
first trial root that reaches task zero. A trial that cannot reach that
task releases its provisional root. The router does not compare candidate
roots by the total number of reachable sinks.

After selecting the root, the router processes the chosen paths in task
order. It walks back along the recorded predecessors until it encounters
the tree built so far. It merges and leases only the missing suffix, then
stores the route for that sink. Later paths can meet an earlier path and
reuse its nodes.

A missing endpoint and an unreachable endpoint are different failures.
The former can be detected before traversal. The latter can be reported
when the router processes a later task for which the selected search
found no path. A successful connection to task zero is not proof that
every sink is reachable, and a late failure is not an automatic rollback
of all previously stored routes.

**Locations**

- `src/pnr/route/RouteClocks.cpp:1188-1527` — `routeTaskTreeBatch()`.
- `src/pnr/route/RouteClocks.cpp:1411-1520` — merge and publication.
- `src/pnr/route/RouteClocks.cpp:1601-1635` — strategy selection.
- `src/pnr/route/FastSearchDevice.cpp:106-114` — shared search entry.

### 3.10.8. Clock route commitment and shared resource ownership

**Problem**

Only the newly added branch needs new Crossbar leases, but the sink must
retain enough information to reconstruct its entire physical connection.
Storing only the suffix would lose the identity of the driver and the
shared resources on which the sink depends.

**Solution**

`treePath()` starts at the selected sink node and follows the committed
tree parents back to the root. It reverses the result to obtain the
complete source-to-sink node sequence. This walk continues through the
branch point at which the search backtrace stopped.

`materializePath()` converts the sequence into wire fragments:

1. An output `WIRE_TILE_PIN` describes the physical source pin.
2. One `WIRE_ROUTE_EDGE` describes each adjacent pair of typed routing
   nodes, including edges within a Crossbar and transitions between Tiles.
3. An input `WIRE_TILE_PIN` describes the physical destination pin.

`endpointWire()` uses the resource Tile coordinates, resource node,
direction, cell type and pin name. The routing edges identify nodes in
the routing Tiles. Keeping these representations distinct matters when
the Crossbar is remote from the placed resource.

In the example from section 3.10.6 the two stored routes describe:

```text
A: output pin, root -> P -> Q -> A,      input pin A
B: output pin, root -> P -> Q -> R -> B, input pin B
```

Both vectors describe `root -> P -> Q`. There is only one physical
trunk. Its nodes were leased when the router established the tree, not
allocated a second time when it stored B's complete route.

The router leases the physical endpoint pins through their pin state,
separately from the typed Crossbar busy masks. It stores the resulting
wire vector in the destination instance. The remaining bookkeeping
depends on whether the task has a logical net:

- For a bound task, `attachNetRoute()` associates the stored route with
  the net and `registerNetRouteTiles()` records the Tiles used by the
  connection.
- Without a net binding, the router still stores the physical route,
  applies the long-route handling and records an unbound route name when
  available.

The router increments `routed` after storing the connection. The counter
measures completed sink routes, not the number of new tree branches or
the number of newly leased nodes.

**Locations**

- `src/pnr/route/RouteClocks.cpp:466-489` — typed node leases.
- `src/pnr/route/RouteClocks.cpp:893-981` — path and wire construction.
- `src/pnr/route/RouteClocks.cpp:1411-1520` — batch route storage.
- `src/pnr/route/RouteClocks.cpp:1752-1857` — individual route storage.

### 3.10.9. Retained clock trees and repair after placement changes

**Problem**

An incremental routing pass can add sinks to a clock network whose
earlier routes remain valid. A placement change presents a different
problem: an existing branch can terminate at the old site of an input.
Releasing the entire tree unnecessarily can disrupt completed sinks,
while keeping every branch would leave stale endpoints in the design.

**Solution**

**Reconstructing a retained tree**

`seedExistingClockTree()` recovers the search structure from the complete
routes stored for earlier sinks. It filters the route bindings by source,
source port, route owner and valid route storage. The initial retained
root must match one of the current source endpoints.

The router replays typed route edges from the stored paths. It needs an
existing parent before it can add a child. It skips duplicate children
and invalid transitions, reconstructs the parent relationships and
rebuilds the Tile visit histories. A shared prefix that occurs in several
stored routes becomes one set of tree nodes.

The resulting tree supplies both the legal starting nodes and the
root-to-node visit histories for new searches. The router can attach
new sinks without rewriting the wire vectors of retained sinks or
treating the retained trunk as an unrelated obstruction.

**Deferring repair**

When a placement change invalidates a clock connection, the routing flow
can set `clock_routes_dirty`. The old clock resources remain leased while
ordinary routing finishes its deferred work. The router does not insert
a protected clock connection into the ordinary rerouting queues.

Once ordinary deferred work is exhausted, `RouteDesign` checks the dirty
flag and the availability of the technology. It invokes clock cleanup
before running the dedicated clock router again. This gives the router
the final placement and prevents ordinary routing from taking a shared
clock trunk during the intervening work.

**Choosing what to release**

`RouteClocks::releaseDirtyRoutes()` excludes distributed constant nets
and distinguishes two cleanup policies:

- With `preserve_routes` enabled, collect the bindings whose sinks are
  absent or not completed. For each affected protected net, release the
  selected routes together with `unrouteNetRouteTree()`. Completed sinks
  retain their routes, including shared nodes they still use.
- With `preserve_routes` disabled, collect all bindings of the affected
  protected, nondistributed nets. Submit them together to
  `unrouteSourceRouteTree()` before clearing the corresponding net
  bindings. The release must account for a physical source tree that
  spans more than one logical net.

In the two-sink example, removing B while preserving A can free the
branch through R. It must not free P or Q, which still carry the clock
to A. A subsequent search can start at Q and connect B at its new site.
If preservation is disabled, the router instead releases the physical
tree and chooses a new route for the required connections.

After cleanup the clock router rediscovers the work and routes it using
the same individual and batch strategies as the initial stage. The
caller accounts separately for cleanup and search time and incorporates
the repair work into the clock-stage report. The following final check
for distributed constant tasks is not a second clock-tree traversal.

**Locations**

- `src/pnr/route/RouteClocks.cpp:1533-1597` — retained-tree seeding.
- `src/pnr/route/RouteClocks.cpp:1876-1907` — `releaseDirtyRoutes()`.
- `src/pnr/route/RoutePreemption.cpp:3670-3719` — tree release policies.
- `src/pnr/route/RouteDesign.cpp:10414-10462` — clock repair.
- `src/pnr/route/RouteDesign.cpp:10464-10480` — constant task check.

### 3.10.10. Failure diagnostics, statistics and regression coverage

**Problem**

A failed clock connection can indicate a placement problem, a missing
pin mapping or an unreachable node in the physical graph. A count of
failed sinks alone cannot distinguish these cases or explain which part
of a dedicated connection is missing.

**Solution**

Start with the operation that failed:

- **Discovery:** a declared clock has counted sinks but no physical
  driver group. Check the immediate output connections and whether their
  owners represent physical resources.
- **Placement:** no suitable clock-buffer site was found. Inspect the
  candidate counts and sampled site types, then check occupancy and the
  pin mappings for both directions.
- **Endpoint resolution:** the source or sink has no candidate LOCAL.
  Check the placed site, port direction, route type and relative Tile
  position before investigating graph traversal.
- **Root selection:** a source endpoint exists but is busy or cannot
  connect the first sink. A failed trial releases its provisional root.
- **Tree extension:** the target exists but no admissible path reaches
  it. Check typed resource occupancy, directed connectivity, Tile visit
  rejections and, for individual extension, forward SRC deadends.

On an unsuccessful individual search, `extendTree()` can emit a detailed
graph report. A static guard limits this report to the first such graph
failure. It groups the reached nodes by Crossbar type and samples up to
32 terminal nodes with no outgoing graph edge. A terminal in this report
is not simply a node whose neighbors were busy.

The diagnostic also examines predecessors of the target and labels them
as reached or unreached. Nearby LOCALs, predecessor levels and mismatched
LOCAL connectivity help distinguish a missing physical transition from
a search that stopped before it reached that transition. Node descriptions
include the Crossbar, Tile coordinates, node type, physical name when
available and numeric identity.

`RouteClocks` returns failure information to `RouteDesign`. The caller
uses the available net, coordinate and typed node to describe the failed
routing task and invokes `failRouting()`. Both initial routing and
deferred repair use this failure path.

**Statistics**

`RouteClocks::routeDesign()` resets its statistics on entry. The clock
report contains the following counters:

| Counter | Meaning |
|---|---|
| `clocks` | Declared clocks counted by the clock pass |
| `buffers_placed` | New buffer placements committed by this pass |
| `nets` | Physical driver groups counted for routing |
| `sinks` | Clock input connections counted by discovery |
| `routed` | Sink routes successfully stored |
| `failed` | Failures recorded by the clock router |
| `graph_nodes` | Graph nodes processed by clock searches |
| `tile_visit_rejects` | Transitions rejected by the Tile visit check |

Graph work is not a count of distinct leased resources. Repeated searches
can process the same node, and a batch search can connect several sinks
during one traversal. Similarly, a failed root trial need not mean that
the whole clock stage fails if another candidate succeeds. Stage timing
is recorded by `RouteDesign`, separately from these counters.

`RouteDesign` translates the pass statistics into its stage report:

| Stage field | Initial value |
|---|---|
| `start_tasks`, `attempted` | `sinks` |
| `remaining_tasks` | `failed` |
| `completed`, `active` | `routed` |
| `searches` | `nets` |
| `pops` | `graph_nodes` |
| `seconds` | Elapsed time for the initial clock stage |

In particular, `searches` counts physical driver groups. It is not the
number of calls to `extendTree()` or the number of trial roots. One
group can require several such calls.

During deferred repair, `RouteDesign` adds the repair pass's sink,
route, group and graph-node counts to `attempted`, `completed`,
`searches` and `pops`, respectively. It adds both cleanup and routing
time to `seconds` and replaces `remaining_tasks` with the repair pass's
failure count. The cumulative counters therefore describe work across
passes, not necessarily distinct physical sinks.

**Regression coverage**

Clock routing belongs to test family 11. The chapter number is 3.10;
the test identifiers have not changed.

- `src/tests/fpga/clock_routing_test.cpp` checks the exact target LOCAL,
  the correct anchor Tile and dedicated LOCAL transitions. Reaching the
  right number on another Tile is not sufficient.
- `src/tests/placing/multi_clock.cpp` exercises multiple-clock routing,
  conflict and incremental configurations, and the integrated flow.
- [Clock SRC deadends](../src/tests/pnr/clock_src_deadend.md) covers
  directional marks, legal terminal completion, occupancy and the leases
  left by an unsuccessful attempt.
- [Clock branch cleanup][11.1] exercises a tree with 14 branches
  and two retained sinks. It checks shared trunk ownership, a single
  cleanup update and registration of the surviving routes.

[11.1]: ../src/tests/routing/11.1_clock_repair_batches_released_branches.md

**Locations**

- `src/pnr/route/RouteClocks.cpp:74-96` — physical node descriptions.
- `src/pnr/route/RouteClocks.cpp:628-885` — failed graph diagnostics.
- `src/pnr/route/RouteClocks.cpp:996-1175` — placement diagnostics.
- `src/pnr/route/RouteClocks.cpp:1911-2009` — pass statistics.
- `src/pnr/route/RouteDesign.cpp:8647-8683` — initial stage failure.
- `src/pnr/route/RouteDesign.cpp:8911-8919` — stage report fields.
- `src/pnr/route/RouteDesign.cpp:10414-10462` — repair failure and time.
- `src/tests/fpga/clock_routing_test.cpp:50-134` — endpoint tests.
- `src/tests/placing/multi_clock.cpp:355-436` — routing and flow tests.
