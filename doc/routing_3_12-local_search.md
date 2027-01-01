## 3.12. Local search inside one Crossbar

A local search follows directed arcs inside one Crossbar. For example,
a Tile may have the following connections in signal order.

```text
DST_4 -> JOINT_2 -> LOCAL_8 -> SRC_7
                       |
                       +-----> LOCAL_9  (input pin)
```

From `DST_4`, `visitAllLocalForward()` can find the path to the exit
`SRC_7` or extend an existing route to the input `LOCAL_9`. From the
input, `visitAllLocalBackward()` can follow the predecessors of `LOCAL_9`
to find the arrival `DST_4`. From `SRC_7` it can check whether that
same DST can drive the exit.

The caller determines which of these questions to ask. The local
engines use directed connectivity, node availability and the depth left
by the caller. [Fast search](routing_3_11-fast_search.md) supplies the
angle order when the route must continue through a JUMP.

### 3.12.1. Choosing a local search

**Problem.** A trace needs a path through the Crossbar. A placement
check may need several alternatives for the same input. A connectivity
check may need only the set of reachable exits. Which information does
the local search return?

**Solution.** The caller submits a request to the directional entry
point. Some requests offer a path to a callback while the search is
running. Others return a mask or fill a path supplied by the caller.

| Request | Direction | Question answered |
|---|---|---|
| `ForwardRelays` | Forward | Which indirect SRCs are reachable, and which relays lead to the selected SRC? |
| `BackwardRelays` | Backward | Can the selected DST drive this SRC through available relays? |
| `TakeoffViaLocal` | Backward | Which predecessor DSTs can drive this SRC through at least one LOCAL? |
| `MappedPinSearch` | Either | Which available endpoints can a mapped LOCAL reach at successive depths? |
| `LocalPinWalk` | Either | Can the caller complete its work while this particular path is active? |
| `CompactPinSearch` | Either | Is there a direct path or a path through one or two JOINTs? |
| `InputExtension` | Forward | Which path from the supplied roots reaches an input first? |
| `ReachableSources` | Forward | Which SRCs can this DST reach under the supplied exclusions? |
| `LocalReachability` | Either | Which nodes or arcs belong to the component admitted by the caller? |

For example, a Fanout can count the exits of a possible branch using
`freeTransitSources()`. When the trace actually tries an exit, it needs
the relay path so it can hold the right nodes while following the JUMP.

**Locations.** `LocalSearch.h` (`ForwardLocalRequest`,
`BackwardLocalRequest`) and `LocalSearch.cpp` (`visitAllLocalForward()`,
`visitAllLocalBackward()`). See `countAvailableForkExits()` in
`RouteFanouts.cpp` for the branch check.

### 3.12.2. Reading the Crossbar in either direction

**Problem.** A LOCAL and a JOINT can have the same number. Also, an
arc from a JOINT to a LOCAL does not imply that the signal can travel
from that LOCAL to the JOINT.

**Solution.** A node is identified by its Tile, type and number.
`CrossbarTraversal::visitAllSuccessors()` reads the outgoing rows for the
given type. For example, the `joint_local` row for `JOINT_2` identifies
the LOCALs it can drive. In the example it contains `LOCAL_8`.

`CrossbarTraversal::visitAllPredecessors()` reads the ordered incoming entries
for the requested node when the derived tables are valid. Otherwise
it checks the corresponding forward rows for the requested destination.
At `LOCAL_8` it can return `JOINT_2` because that JOINT feeds the LOCAL.
This is the same arc viewed from its other end.

The typed pin walk records visits in two banks for each Crossbar.
One bank contains LOCALs and JOINTs, the other SRCs and DSTs.
`bankNodeNumber()` maps the type and number to the bit within its bank.
Each bank has 256 bits on a small Crossbar and 1,024 on a large one.
A node missing from an older capture's bank table is tracked separately
by its type and number.

**Locations.** `LocalSearch.cpp` (`CrossbarTraversal::visitAllSuccessors()`,
`CrossbarTraversal::visitAllPredecessors()`, `forwardSearchMasks()`) and
`LocalPathTraversal.h` (`CrossbarVisits::visit()`).

### 3.12.3. Finding indirect SRCs in Forward transit

**Problem.** After the direct departures fail, several JOINT and LOCAL
chains can lead to the same SRC. Exploring every chain would repeat the
same JUMP search. Following the first long chain could also hide a
shorter path to that SRC.

**Solution.** `visitAllRelaysToSrcs()` starts with the blocked LOCALs and JOINTs
and excludes the starting node if it belongs to either group.
`reachableTransitExits()` adds the available adjacent relays at depth
one. `tryJoint()` expands all relays at the current depth before it
recurses to the next depth. The discovery masks keep a cycle or a second
parent from adding a relay again. Only an eligible SRC may request
a deeper STEP. Until that cutoff is known, the selector must be able to
exclude blocked or overshooting exits before the depth check. Once another
path has already requested a deeper STEP, or no cutoff is requested, the
current scan stops adding relays at its depth limit.

For each newly reached SRC the search records the relay that first
reached it. The parent links lead back towards the arrival. Direct SRCs
are removed from the indirect set because they already had their turn.
The fast engine's selector now tries the remaining exits in angle order.
For each eligible SRC, the local search checks the depth of its path
and offers the SRC together with that path.

In the example, `JOINT_2` is at depth one and `LOCAL_8` at depth two.
If another JOINT connected `DST_4` directly to `SRC_7` through just
that JOINT, the one-relay path would supply the parent of `SRC_7`.
The fast engine would still decide when to try `SRC_7` relative to
the other exits.

**Locations.** `FastSearch.cpp` (`visitAllForwardTransit()`) and
`LocalSearch.cpp` (`visitAllRelaysToSrcs()`, `reachableTransitExits()`,
`appendTransitNodes()`, `tryJoint()`, `ExitParents`).

### 3.12.4. Checking a selected DST in Backward transit

**Problem.** Backward tracing has followed a JUMP to its upstream SRC.
The fast engine has selected a possible predecessor DST by angle.
Can this DST reach that SRC with the current leases and remaining depth?

**Solution.** `visitAllBackwardTransit()` handles direct DSTs separately.
For each indirect candidate it asks `visitAllLocalBackward()` to check
that specific pair. `visitAllRelaysToDst()` reads the LOCALs and JOINTs driven
by the selected DST and the predecessor rows leading into the SRC.

For example, suppose `DST_4` drives `JOINT_2` and `LOCAL_8` feeds
`SRC_7`. The search first checks for a relay common to both ends.
If there is none, it can follow the predecessors of `LOCAL_8` and find
`JOINT_2`. It now has the full path from `DST_4` to `SRC_7` and calls
the predecessor visitor while the chain is still available.

The recursive search excludes blocked and already explored relays. It
also skips a relay the parent could have taken directly. If a subtree
was cut off by depth, the search records the level at which that happened.
A shorter approach to that relay can leave enough depth to finish.
Once the visitor has decided on the path to this DST, the ordinary scan
can move on to the next DST.

Regression `1.2_trace_backward_bridge_depth` puts six JOINTs in each
of six layers between one DST and one SRC. The 36 JOINTs give 46,656
possible paths. When the caller rejects the only exit, it must receive
one callback for that exit. A second case reaches `JOINT_3` with too
little depth left. A shorter approach through `JOINT_9` must reach the
same node and finish within the original four-relay limit.

An endpoint search can reserve paths containing a LOCAL for a separate
`TakeoffViaLocal` request. That walk offers a DST only after crossing a
LOCAL. It distinguishes a JOINT reached before the first LOCAL from
the same JOINT reached afterwards, since only the latter path can now
finish at a DST.

**Locations.** `FastBackwardSearch.cpp` (`follow`, `visit_predecessor`),
`FastSearch.cpp` (`visitAllBackwardTransit()`) and `LocalSearch.cpp`
(`visitAllRelaysToDst()`, `visitAllTakeoffLocalRelays()`).

### 3.12.5. Charging local paths to the same STEP

**Problem.** A single JUMP may reach the sink Tile and still require
several internal nodes to connect to the input. Counting only JUMPs
would admit a long Landing during a short attempt.

**Solution.** The enclosing search supplies a `LocalSearchDepth` with
the remaining depth and, when needed, a reference to the pass cutoff.
`allows()` compares the intermediate node count with that remainder.
If a path needs more depth it reports the cutoff to the enclosing pass.
The local search cannot start a deeper JUMP pass on its own.

In `3.24_local_search_shares_step_depth`, two paths from the same arrival
reach the same input. They share the JOINT next to the pin.

| Available Landing | JUMPs | Intermediate nodes | First successful depth |
|---|---:|---:|---:|
| Short path through two JOINTs | 1 | 2 | 3 |
| Longer path through three JOINTs and a LOCAL | 1 | 4 | 5 |

The test first runs each case one level short and checks that no partial
route remains. It then supplies the required depth. The reverse case
uses one JOINT for Takeoff and one for Landing. With the JUMP between
them it also requires depth three. The terminal input pin adds no level.

**Locations.** `LocalSearch.h` (`LocalSearchDepth`), `LocalSearch.cpp`
(`visitAllRelaysToSrcs()`, `visitAllRelaysToDst()`, `visitAllMappedPinNodes()`, `visitAllLocalPaths()`)
and `TraceRouteCommon.h` (`routeSearchDepth()`).

### 3.12.6. Searching from a mapped pin

**Problem.** A physical pin maps to a LOCAL. The router may accept any
reachable JUMP node or require a particular endpoint. A long path must
not claim a shared relay before a shorter path reaches it.

**Solution.** `visitAllMappedPinPaths()` requests an SRC for an output and a
DST for an input. `visitAllLocalEndpoints()` can instead specify the type
and number of the endpoint. A negative endpoint number matches any
node of the requested type.

`visitAllMappedPinNodes()` starts with the mapped LOCAL. Each call processes
one depth and builds the next level from the available nodes. It keeps
the parent paths alive while processing their children. A checked mask
for each node type prevents a later path from processing the same node
again. The visitor sees a matching endpoint before the search tests
whether it can afford another intermediate node.

This works when reaching a node by its first available path is sufficient.
When a later input can force the caller to change an earlier assignment,
the router needs the path-dependent check in the next section.

**Locations.** `LocalSearch.cpp` (`visitAllMappedPinPaths()`,
`visitAllLocalEndpoints()`, `visitAllMappedPinNodes()`) and `LocalSearch.h`
(`MappedPinSearch`, `LocalNodePath`).

### 3.12.7. Backtracking through a pin path

**Problem.** Two inputs can each have a usable Landing in isolation,
yet both may need the same JOINT. How can Moving change the first path
when the second input cannot be connected?

**Solution.** `LocalPinWalk` keeps a parent link for every node of the
current path. The caller checks each proposed arc with `available` and
examines an admitted path with `enter`. The result controls the next
action for that path.

| Result of `enter` | Action |
|---|---|
| `SearchStep::done` | End the walk successfully. |
| `SearchStep::stop` | End this branch and let the parent consider another choice. |
| `SearchStep::expand` | Follow the available arcs from the current node. |

Suppose input I0 can use either `JOINT_2` or `JOINT_5` and I1 can use
only `JOINT_2`. The callback for I0 first holds `JOINT_2` and tries
I1. When I1 fails, the callback releases that choice. I0 must be able
to try `JOINT_5` even if both paths to I0 reach the same DST. I1 can
then use `JOINT_2`.

The ordinary walk can keep an explored node marked across alternatives.
When more inputs remain, Moving sets `assign_sibling_inputs` so that the
walk clears those marks on return. A node already on the active path
remains excluded during descent in both cases. A nested search can run
inside the DST callback before the outer walk resumes. When requested,
the outer walk pauses its own timer for this callback. An interrupted
walk reports the interruption to the caller.

**Locations.** `LocalSearch.cpp` (`visitAllPinPaths()`, `visitAllLocalPaths()`),
`LocalPathTraversal.h` (`CrossbarVisits`) and `RouteMoving.cpp`
(`ground_next`, `try_paths`). Regression `3.2_landing_via_local_relay`
checks both sibling reassignment and refusal of a repeated ordinary exit.

### 3.12.8. Holding relays while the next JUMP is tried

**Problem.** A callback can start a new search which returns to the
same Tile. It must see the resources already used by the current path.
A later alternative must still be able to use them after rejection.

**Solution.** Visit masks identify nodes explored by a local walk.
Temporary leases make the selected relays visible as occupied to the
continuation. `withTransitLeases()` follows the parent links of a
`CrossbarPath` and holds each LOCAL or JOINT in the supplied Crossbar
state. The innermost call runs the continuation with the whole path
held. Each lease restores its previous bit as the corresponding call
returns.

For example, a trace using `JOINT_2` and `LOCAL_8` to reach `SRC_7`
holds both relays while it tries the JUMP. If that choice fails, a
different departure can use them. When the Landing specifically
depends on a relay held by the rejected chain, the Forward trace can
exclude one such relay at a time and request another path to the same
SRC. An ordinary rejection proceeds to the next departure.

**Locations.** `LocalSearch.cpp` (`withTransitLeases()`),
`EndpointNodeLease.h`, `FastForwardSearch.cpp` (`depart`,
`visitAllForwardCrossbarPaths`) and `FastBackwardSearch.cpp`
(`visit_predecessor`).

### 3.12.9. Compact Takeoff and Landing paths

**Problem.** A caller with a known pair of endpoints often needs only a
direct connection or a short path that fits in a compact wire. How can
it check the alternatives and distinguish them in the returned path?

**Solution.** A compact representation stores the connection between
the two endpoints in one transit wire with zero, one or two JOINT
identifiers. Paths with intermediate LOCALs or more than two JOINTs
require individual route edges.

`visitAllCompactPinPaths()` tests the direct connection first.
It excludes blocked JOINTs from the sets adjacent to the two ends.
Their intersection gives the one-JOINT paths. An arc from a JOINT in
the first set to one in the second gives a two-JOINT path.

| Path in signal order | `LocalPath::joint2` | `LocalPath::joint` |
|---|---:|---:|
| `DST_4 -> LOCAL_9` | -1 | -1 |
| `DST_4 -> JOINT_2 -> LOCAL_9` | -1 | 2 |
| `DST_4 -> JOINT_2 -> JOINT_5 -> LOCAL_9` | 2 | 5 |

In shortest-first order the one-JOINT alternatives precede the two-JOINT
ones. The caller can also request order by first JOINT. The ordinary
visitor consumes a terminal JOINT before calling the continuation.
`visitAllCompactLandingEntries()` requests all paths for a selected DST,
so two alternatives can share their last JOINT. The caller checks the
leases and can refuse one alternative while accepting the next.

`selectTakeoffPath()` first excludes busy and previously rejected JOINTs.
If the caller permits a replacement attempt, it can then consider busy
JOINTs while still excluding rejected ones. A candidate that uses an
occupied resource requires [preemption](routing_3_05-preempt_route.md)
before the route can take it.

**Locations.** `LocalSearch.h` (`LocalPath`, `LocalPathOrder`) and
`LocalSearch.cpp` (`visitAllCompactPinPaths()`, `visitAllLocalPinPaths()`,
`findLocalPinPath()`, `visitAllCompactLandingEntries()`, `selectTakeoffPath()`).
See [Landing](routing_3_03-landing_route.md) and
[Takeoff](routing_3_04-takeoff_route.md) for endpoint selection.

### 3.12.10. Crossing a dedicated LOCAL link

**Problem.** A mapped pin may depend on a LOCAL in a neighboring Tile.
The two LOCALs can even have the same number. How does the search check
the link without confusing the two Crossbars?

**Solution.** A local engine can finish only the part inside its
Crossbar. After the local alternatives at a node fail, the linked walk
can ask the device for an outgoing target or the reverse index for an
incoming source. The link must exist at these actual Tiles and the
next Tile must lie within the radius measured from the original Tile.

Each crossing starts another directional local walk with the parent
path, remaining depth, timer and state allowance still active. Each
Tile has its own visit masks. Returning to a Tile reuses those masks.
A link within the same Tile consumes no additional Tile entrance.

The arrival LOCAL can reach the start of a dedicated link through
other LOCALs or JOINTs. With a finite STEP, a shorter prefix may
revisit a relay reached earlier by a detour. Regression
`3.24_local_search_shares_step_depth` checks this in both directions.

Regression `8.118_moving_checks_dedicated_input_source` uses this path.

```text
(3,5)/DST_66 -> (3,5)/LOCAL_74
                     |
                     | dedicated link
                     v
                (3,4)/LOCAL_74 -> (3,4)/LOCAL_78 -> input LOCAL
```

The isolated local walk stops at the boundary. With the link enabled,
the input still needs a real source. When the test removes the JUMP
feeding the relay, Moving must choose the other placement. A link
listed for a different neighboring Crossbar type must not start a
search at all.

**Locations.** `FastSearchDevice.cpp` (`visitAllDedicatedOutputs()`,
`visitAllDedicatedInputs()`, `visitAllLinkedCrossbars()`),
`FastForwardSearch.cpp` (the neighbor check) and `LocalSearch.cpp`
(`visitAllLocalPaths()`).

### 3.12.11. Deciding whether a JOINT can reach a DST

**Problem.** The backward walk has exhausted the paths it could try
through a JOINT. Another search may have a larger radius, more depth
or different temporary leases. When can it skip this JOINT?

**Solution.** A linked backward walk can request a check when the JOINT
led to no DST and work remains. `markJointDstDeadend()` requires complete
incoming topology. It follows the local predecessors and dedicated
links, including sources outside the radius of the original walk.
The check has its own visited masks and takes no additional Tile
entrances.

Reaching a DST prevents the mark even if the route beyond that DST
would fail. The check also leaves the JOINT unmarked when it runs out
of stack space or time. It accounts for the active route's earlier
Tile visits so that a lease held by that path cannot establish a
persistent blockage. The starting JOINT's own reservation cannot prove
that its predecessors are unavailable.

Only an exhausted check sets the bit in `joint_dst_deadend`. Ordinary
backward pin walks can exclude marked JOINTs. Landing can supply the
JOINTs reached from free physical arrivals for a live check. Moving
can also disable the exclusion when testing sibling assignments.

**Locations.** `FastSearchDevice.cpp` (`visitAllLinkedCrossbars()`,
`markJointDstDeadend()`), `LocalSearch.cpp` (`visitAllLocalPaths()`),
`RouteLanding.cpp` and `RouteMoving.cpp`.

### 3.12.12. Extending a branch and checking a component

**Problem.** A retained branch may already reach several nodes in the
sink Crossbar. A constant input can also have several local sources.
How can a caller check these choices without starting a JUMP search?

**Solution.** `findLocalInputPath()` starts all supplied roots of one
type at depth zero. It accepts LOCAL, JOINT or DST roots. It follows
available LOCAL and JOINT successors one layer at a time, records the
parent of each new node and returns the first path to a target input
in signal order. The caller can extend the branch from the chosen root
without copying its existing prefix.

For a component check the caller supplies the admission and stopping
rules. `visitAllLocalArcs()` exposes the parent chain.
`visitAllLocalNodes()` passes just the node type and number.
`visitAllAdjacentLocalNodes()` limits the visit to the immediate neighbors.
A caller exploring a cyclic component must exclude already visited
nodes in its admission callback.

For example, `findConstantInputPath()` admits only LOCALs and JOINTs,
keeps separate visited masks and prefers LOCAL successors. Once it
reaches a target, it can return the JOINTs on the accepted path.
JOINTs explored on rejected branches are left out.

**Locations.** `LocalSearch.cpp` (`reachNearestInput()`, `visitAllLocalComponentArcs()`,
`visitAllLocalRow()`, `findConstantInputPath()`) and `LocalSearch.h`
(`InputExtension`, `LocalReachability`). See
[Trunks and Fanouts](routing_3_06-trunks_fanouts.md) and
[Const routing](routing_3_09-const_routing.md).
