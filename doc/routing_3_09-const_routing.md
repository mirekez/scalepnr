## 3.9. Consts and VCC routing (test family 9)

VCC and GND each have one logical value, but the FPGA can supply that
value at many physical locations. The router connects each constant
input to a suitable source in a local Crossbar. It does not route a
Trunk from one placed driver to all the inputs that need the value.

The Const stage establishes these connections before Basic routing.
Packing must leave a way to reach the inputs, subsequent routing must
respect their leases and Moving must reconnect the inputs whose
placement changes.

### 3.9.1. Distributed constant sources and routing principles

**Problem**

An ordinary net identifies a driver output from which the router can
build a routing tree. A constant can drive inputs on many Tiles without
having a single physical output from which all those routes originate.

How can the router represent these connections as routes of one net
without requiring a common physical Takeoff?

**Solution**

The router separates the identity of a constant net from the physical
root of each of its routes.

`RouteVCC` prepares both values. The generated source instance and its
output `O` identify the source in route tasks and net bindings. The
actual starting nodes are LOCALs declared by the Crossbar type:

- `constant_one_nodes` supplies logical one, or VCC.
- `constant_zero_nodes` supplies logical zero, or GND.

Each mask can contain several roots. A Crossbar can offer a different
set of roots for each value. The existence of a VCC root says nothing
about whether the same Crossbar can supply GND.

For example, two inputs on different Tiles can belong to `VCC_NET`.
One route starts at a VCC LOCAL in the first Tile's Crossbar and ends
at its input pin. The other starts at a VCC LOCAL in the second
Crossbar and ends at the other input pin. Neither route needs a JUMP
between the two Tiles.

Even within one Crossbar, two loads of the same value need not use
the same root. They can share resources where ownership permits it,
but the router does not require the second load to branch from the
first route.

This differs from the routing tree described in
[Trunks and Fanouts](routing_3_06-trunks_fanouts.md). The constant net
provides common ownership and polarity, not a common physical prefix.

**Locations**

- `src/fpga/Crossbar.h:333-335` — distributed source masks.
- `src/pnr/route/RouteVCC.cpp:60-102` — generated source identity.
- `src/pnr/route/RouteVCC.cpp:159-180` — physical net and polarity.
- `src/pnr/route/RouteDesign.cpp:3875-3878` — independent physical roots.
- `src/pnr/route/RouteDesign.cpp:4863-4875` — root mask selection.

### 3.9.2. Discovery of constant signals and their destinations

**Problem**

A constant input can occur anywhere in the instance hierarchy. Its
connection need not directly name the constant, and an incremental run
must not prepare every previously completed instance again.

**Solution**

`prepareDesign()` supplies `tech_.design.VCC` and the value `true` to
`prepareConstantDesign()`. `prepareGroundDesign()` supplies
`tech_.design.GND` and `false` to the same function.

For each value, `collectConstantSinks()` starts at the top instance and
walks the eligible hierarchy. At each instance it performs the following
checks:

1. Return without visiting the instance or its children if the requested
   constant is absent, or if the instance has `pnr_pending` or
   `pnr_completed` set.
2. Examine connections with a valid port reference and an input port.
3. Follow each connection with `conn.follow()` and compare the result
   with the requested RTL constant.
4. Record the instance and input port name for each match.
5. Repeat the collection for each child instance.

The unit of discovery is an input, not a cell. A cell with two inputs
driven by VCC contributes two sinks to the VCC collection. A cell with
one VCC input and one GND input contributes a sink to each collection.

The first collection establishes `logical_sinks`. If it is empty,
preparation returns immediately without creating a source or a net and
without requiring the device to supply that value.

If there are loads, the device must declare a distributed source of the
requested polarity on at least one Tile. The design must also have a
top module in which the physical net can be represented.

This device-wide check is only a prerequisite. It does not establish
that the Crossbar serving a particular placed input has a suitable
root or that a path from the root to the input is free.

**Locations**

- `src/pnr/route/RouteVCC.cpp:25-58` — sink record and recursive walk.
- `src/pnr/route/RouteVCC.cpp:123-135` — VCC and GND entry points.
- `src/pnr/route/RouteVCC.cpp:137-157` — sink count and prerequisites.
- `src/pnr/route/RouteHelpers.cpp:423-435` — device source lookup.

### 3.9.3. Creation of constant nets and preparation of physical endpoints

**Problem**

The logical constant and its original destination are not necessarily
the endpoints that should appear in a physical route binding. Packing
can require a passthrough between a fabric-facing input and the cell
that consumes the value.

The router must also recognize an existing constant source and net on
a later incremental run.

**Solution**

For a nonempty sink collection, `prepareConstantDesign()` looks up the
generated source of the requested polarity. If none exists, it creates
a `LUT2` cell with one output `O` and instantiates it under the top
instance.

The cell carries the `scalepnr_constant` attribute, the role `source`
and the requested `scalepnr_constant_value`. Its instance starts with
`pos = -1`. The router does not need to place this generated source
to obtain a physical root.

A new source receives a generated designator. When the existing source
has a valid output connection, its output designator is reused.

The router looks up `VCC_NET` or `GND_NET` in the top module and
creates the net if it is missing. It sets three properties on the
resulting net:

- `route_protected` protects the net from ordinary route removal by
  preemption.
- `distributed_source` selects distributed local routing rather than a
  route from a placed driver.
- `distributed_one` distinguishes the VCC roots from the GND roots.

The router then prepares the endpoints of every original connection.
`preparePassthroughRouteEndpoints()` receives the generated source and
port, the candidate destination and port and the physical net. It can
change the destination, but the router checks that it has not changed
the distributed source or the owning net.

Consider a cell input that can only be reached through a predecessor.
After insertion, the predecessor's input can be the point at which
the distributed route must terminate. Routing to the original cell
input would describe the wrong physical connection.

For this reason the router clears the first sink collection and walks
the hierarchy again after all endpoint preparation. It uses the new
collection to construct `PreparedRoutes`:

- The source and net are common to the prepared loads of this value.
- Each sink supplies its current instance and port.
- Each route name combines the net name, full instance name and port.

`prepared_sinks` counts the resulting destinations. It describes the
work presented to the router, whereas `logical_sinks` describes the
connections found before endpoint preparation.

**Locations**

- `src/pnr/route/RouteHelpers.cpp:374-403` — constant source lookup.
- `src/pnr/route/RouteVCC.cpp:60-112` — source cell, instance and net.
- `src/pnr/route/RouteVCC.cpp:159-180` — reuse and net properties.
- `src/pnr/route/RouteVCC.cpp:182-209` — endpoint preparation.
- `src/pnr/route/RouteVCC.cpp:211-240` — physical sink collection.
- `src/fpga/Tile.cpp:3161-3186` — literal identity through a passthrough.

### 3.9.4. Constant input requirements during packing and placement

**Problem**

A free cell position does not guarantee that all its constant inputs
can be connected. The position may require a predecessor that is
already occupied, or the only route to an input may use a JOINT held
by an existing route.

There is also a period in which the cell is packed but its constant
input has no route binding yet. An unrelated route must not consume
the only JOINT through which the constant can reach that input.

**Solution**

Packing recognizes the logical constants by their designators:

- `-1` denotes logical zero.
- `-2` denotes logical one.

These designators identify the logical drivers before `RouteVCC`
creates the physical nets. Inserting a passthrough must preserve the
logical constant on its input. Replacing the literal with an unrelated
ordinary driver would prevent subsequent constant discovery.

The packing checks distinguish three questions.

1. **Which input must be supplied?** If the selected element and port
   require a predecessor, the packer must find compatible predecessor
   capacity and determine the predecessor's input LOCALs. Otherwise it
   can check the LOCALs of the selected input directly.
2. **Can a root of the required polarity still reach that input?**
   `constantInputPathAvailable()` checks local reachability against
   the current resource state. A free predecessor position is not
   sufficient if the route to its input is blocked.
3. **Which JOINTs must remain available until routing?** The packer
   identifies JOINTs that every possible constant path to the packed
   input needs. These reservations protect future access independently
   of the leases of already committed routes.

During the live path check, the driver used by packing may still be
the RTL literal while an existing lease belongs to a generated
distributed net. Comparing those two driver objects would incorrectly
reject compatible ownership. The check recognizes a distributed owner
of the same polarity. An opposite-polarity owner cannot supply the
requested value.

Both packing checks use `findConstantInputPath()`. It follows LOCAL
and JOINT successors, trying LOCALs first. It tracks visited LOCALs
and JOINTs separately. When the search reaches a target, it can walk
the parent chain back to the root and return just the JOINTs on the
accepted path, not every JOINT visited during the search.

`mandatoryConstantInputJoints()` takes those JOINTs one at a time
and repeats the search with that JOINT excluded.

If there is another path, that JOINT is not mandatory. If there is no
alternative, the packed input needs that JOINT even though the router
has not yet acquired its lease.

For example, suppose VCC can reach an input through either JOINT 4 or
JOINT 7. A path through JOINT 4 does not justify reserving it if a path
through JOINT 7 remains possible. If both paths must first traverse
JOINT 2, JOINT 2 is mandatory.

The placement check and the reservation serve different purposes.
The former can reject a candidate whose input cannot presently be
supplied. The latter prevents later routing from destroying access to
an already packed input. Neither operation commits the constant route.

Placement changes repeat the relevant availability checks for the
proposed position. A candidate that works for the connection being
moved can still fail because another input of the cluster needs VCC
or GND.

**Locations**

- `src/fpga/Tile.cpp:2176-2240` — mandatory JOINTs and reservations.
- `src/pnr/route/LocalSearch.cpp:822-857` — packing path and JOINT mask.
- `src/fpga/Tile.cpp:2320-2354` — availability and owner polarity.
- `src/fpga/Tile.cpp:3009-3040` — predecessor and input path checks.
- `src/fpga/Tile.cpp:3161-3186` — logical constant designators.
- `src/fpga/Tile.cpp:3991-4011` — placement-time constant inputs.
- `src/pnr/route/RouteMoving.cpp:8369-8370` — sink placement check.
- `src/pnr/route/RouteMoving.cpp:12902-12903` — driver placement check.

### 3.9.5. Construction and scheduling of Const routing tasks

**Problem**

A constant net with many destinations resembles an ordinary high
fanout net. Scheduling its loads as Fanouts would require the router
to find and extend a shared physical tree that need not exist.

Allowing unfinished constant loads to enter Basic routing would also
let ordinary connections acquire resources before the constant inputs
have been connected.

**Solution**

`routeDesign()` builds a separate `distributed_route_tasks` vector.
It appends the prepared VCC loads first and then the prepared GND
loads. Empty preparation results contribute no tasks.

Each prepared sink produces a `RouteTask` containing:

- `from` and `from_port` for the generated source and `O`.
- `to` and `to_port` for the prepared physical input.
- `net` for the physical distributed net.
- `net_name` for the individual route name.
- `distributed_one` for the required polarity.
- `fanout = false`, regardless of the number of other loads.

A task reconstructed from a binding need not have passed through the
original task constructor. The router therefore restores its polarity
from `task.net->distributed_one`. The stable net, rather than the
route name or a default value in a temporary task, determines which
root mask to use.

The Const stage starts with a working copy of the prepared tasks.
The original vector remains available for the final completeness
check.

For each pass the scheduler resets `remove_after_pass`, checks that
every task belongs to a distributed net and calls `routeTaskBatch()`
in `RouteTaskMode::Constant`. It removes the tasks marked for removal
and records the remaining count.

A failed attempt at one input does not immediately fail the entire
stage. Other tasks can complete or change the routing state during
the same pass. The scheduler retries the remaining work while the
stage satisfies its progress and time limits.

Const routing is a completion barrier. The router does not pass an
unresolved load to an ordinary Trunk, Fanout, Moving Destinations or
Moving Trunks queue. Basic routing starts only after the Const work
queue is empty.

This restriction concerns stage scheduling. A later placement change
can still require immediate local reconnection of an already routed
constant input, as described in section 3.9.9.

**Locations**

- `src/pnr/route/RouteDesign.cpp:7126-7147` — distributed task dispatch.
- `src/pnr/route/RouteDesign.cpp:8741-8771` — VCC and GND task creation.
- `src/pnr/route/RouteDesign.cpp:9143-9166` — Const stage setup.
- `src/pnr/route/RouteDesign.cpp:9168-9217` — queue and retry policy.
- `src/pnr/route/RouteDesign.cpp:9218-9275` — progress and termination.

### 3.9.6. Local path search from distributed sources to input pins

**Problem**

A placed sink identifies a resource Tile, cell position and input
port. These do not necessarily identify a unique route Tile, input
LOCAL or constant root. An existing route may also have survived an
incremental run or a placement repair.

The router must determine whether any new search is needed and, if
it is, which physical endpoints can be connected.

**Solution**

`routeDistributedLocalTask()` first looks up the net binding using
the source, destination, both ports and the individual route name.

If its route storage is complete, the task succeeds without acquiring
new resources. If nonempty storage is incomplete, the router removes
that binding before searching again. For example, Moving can leave a
remnant containing only shared resources. A distributed route has no
ordinary Trunk prefix from which to continue such a remnant.

A new search requires a placed destination with a cell reference.
It does not require a placed generated source.

The router resolves the endpoint in the following order:

1. Take the Tile containing the placed destination as the resource
   Tile and obtain its canonical route Tile.
2. Try that route Tile first. It must have a Crossbar type and a
   nonempty source mask for the requested value.
3. Look up the numeric input LOCALs for the destination and port.
   If the canonical route Tile has no such mapping, try the resource
   Tile's pin lookup using the cell type, port and position.
4. Examine the candidate input LOCALs. Skip a leased pin unless the
   corresponding LOCAL belongs to the same net.
5. For each eligible input, search for a local path from the selected
   root mask to that input. Accept the first input with a path.
6. If the canonical route Tile fails, obtain the other route Tile
   candidates for this endpoint and try them without repeating the
   canonical Tile.

`findDistributedLocalPath()` calls `findLocalInputPath()` with the
root mask, the chosen input and a node availability check that accounts
for existing leases.

Unlike the packing feasibility check, the routing search starts all
eligible roots at depth zero. It advances one layer at a time, with
each same-Tile edge costing one STEP. At equal depth it prefers a
LOCAL to a JOINT. Parent links preserve the sequence of typed nodes
needed to construct the route and acquire its leases.

The search therefore considers short paths from all eligible roots
for the selected input before trying deeper paths. It does not compare
every possible input mapping or optimize all loads together. The outer
loop accepts the first eligible input for which the search succeeds.

For example, a route may start at a VCC LOCAL, traverse a JOINT and
terminate at an input LOCAL. A second input in the same Crossbar may
need GND and have access to a different root but only one usable
JOINT. The path chosen for the first input can therefore affect the
second, even though the roots are distinct.

Trying another endpoint Tile does not turn the constant route into
an inter-Tile trace. Each candidate is searched within its own
Crossbar. The resource coordinates of the cell and the coordinates
of the selected routing Crossbar can differ.

**Locations**

- `src/pnr/route/LocalSearch.cpp:21-83` — root layer and STEP ordering.
- `src/pnr/route/RouteDesign.cpp:3903-3918` — local search and availability.
- `src/pnr/route/RouteDesign.cpp:4863-4903` — complete and partial bindings.
- `src/pnr/route/RouteDesign.cpp:4909-4952` — placement and path search.
- `src/pnr/route/RouteDesign.cpp:4954-5020` — input LOCALs and pin leases.
- `src/pnr/route/RouteDesign.cpp:5022-5042` — alternative endpoint Tiles.
- `src/pnr/route/RoutePreemption.cpp:4292-4306` — local ownership queries.

### 3.9.7. Resource acquisition and constant route commitment

**Problem**

Finding a sequence of nodes does not establish ownership of those
nodes. Some may already belong to another load of the same constant,
and a lease conflict must not cause the router to release a resource
that it did not acquire.

The resulting route must also identify the destination resource even
when the routing Crossbar is on a different Tile.

**Solution**

After finding a path, `routeDistributedLocalTask()` acquires the
local routing resources before publishing a binding.

The acquisition loop starts at index 1. The first path node is the
distributed root, not a node that this loop leases as the destination
of an edge.

For each subsequent node, the router selects the lease mask for its
node type and checks the bit for its numeric value.

- If the bit is free, the router sets it and records the node in
  `newly_leased`.
- If the bit is set and the node belongs to the same net, the router
  records the use as shared.
- If the bit is set and the node does not belong to the same net,
  the router clears only the bits acquired by this attempt and fails.

The terminal pin has a separate lease. If the pin was not already
shared, the router calls `leasePinNode()`. Failure at this point also
releases only the newly acquired local nodes.

The router then converts the path into wires. Each consecutive pair
of nodes produces a `WIRE_ROUTE_EDGE` containing the source and
destination node types and numbers. Both coordinates are those of
the selected route Tile. The edge records whether its destination
node was already shared.

A final `WIRE_TILE_PIN` identifies the input LOCAL and the position
of the destination. Its endpoint metadata records the resource Tile,
resource node number, input direction, cell type and port.

For example, a root-to-JOINT-to-input sequence produces two route
edges followed by one Tile pin. The pin describes the physical cell
input; the preceding edges describe the local Crossbar connection.

The router stores the wire vector on the sink instance. It then calls
`attachNetRoute()` with the storage index, net, source, destination,
ports and route name, and registers the route Tiles with the binding
index.

Only after this installation does the router mark the route as
changed, record progress and count a newly completed task. A later
lookup can recognize the complete binding and avoid leasing the same
resources again.

**Locations**

- `src/pnr/route/RouteDesign.cpp:5101-5129` — node leases and sharing.
- `src/pnr/route/RouteDesign.cpp:5131-5141` — pin lease and cleanup.
- `src/pnr/route/RouteDesign.cpp:5143-5157` — local route edges.
- `src/pnr/route/RouteDesign.cpp:5159-5174` — physical input endpoint.
- `src/pnr/route/RouteDesign.cpp:5176-5197` — storage and registration.

### 3.9.8. Protection and preemption of constant routes

**Problem**

A Takeoff or Landing can require a JOINT that is already carrying a
constant. Removing the constant route would disconnect a load that
the Const stage has already completed.

A different path may exist, but reaching the same logical value from
another physical root is not necessarily a valid replacement for the
existing branch.

**Solution**

The router distinguishes two kinds of protection.

Before a constant route exists, packed-input reservations protect
mandatory JOINTs. At that point there may be no route binding from
which to discover a victim.

After commitment, the distributed net is protected from ordinary
preemption. A local replacement is possible only if the router can
prove another route for the affected branch under the required
endpoint and ownership restrictions.

`preemptLocalConstBranch()` handles a single local victim. Its cuts
must be nonempty and consist of JOINTs on the requester's Tile.
The requester must actually use the contested JOINTs. The cuts must
identify one distributed victim whose route uses the contested nodes.

The router then calls `proveConstCanUseOtherWay()`. The proof starts
with the stored route, not with the set of all possible roots:

1. Require a complete local branch with a LOCAL root, route edges on
   the selected Tile and an input `WIRE_TILE_PIN` at the end.
2. Read the original root from the first edge and the original input
   LOCAL from the terminal pin.
3. Check that this root belongs to the net's polarity mask. Reject a
   requester that needs the root itself.
4. Search from a mask containing only that root to a mask containing
   only the original input LOCAL.
5. Exclude nodes used by the requester and JOINTs reserved for other
   packed inputs.
6. Permit an occupied node only when the victim route uses it and the
   ownership lookup identifies this binding as its sole user.

The last condition is stricter than same-net sharing during initial
routing. Another branch of `VCC_NET` can own a resource that the victim
is not entitled to release or reuse as a private resource.

Suppose a VCC branch runs from LOCAL 3 through JOINT 4 to LOCAL 8.
A requester needs JOINT 4. A bypass from LOCAL 3 through JOINT 7 to
LOCAL 8 can satisfy the proof if all ownership and reservation checks
pass. A path from another VCC root to LOCAL 8 does not satisfy it.

The replacement contains the newly proved edges and the original
terminal pin. A successful preview reports the cuts that can be
released without publishing the replacement. The committing operation
publishes the proved replacement. A request involving several victims
must also account for conflicts between their proposed replacements.

If the proof fails, the requester cannot obtain the contested resource
through this operation. The protected constant must not simply be left
for a later ordinary routing queue.

See [Preemption](routing_3_05-preempt_route.md) for the surrounding
victim selection and replacement procedure.

**Locations**

- `src/fpga/Tile.cpp:2176-2240` — protection before route commitment.
- `src/pnr/route/RouteVCC.cpp:171-180` — protected distributed net.
- `src/pnr/route/RoutePreemption.cpp:6745-6771` — proof requirements.
- `src/pnr/route/RoutePreemption.cpp:6772-6793` — original root and pin.
- `src/pnr/route/RoutePreemption.cpp:6794-6814` — exclusion and ownership.
- `src/pnr/route/RoutePreemption.cpp:6816-6833` — replacement wires.
- `src/pnr/route/RoutePreemption.cpp:6835-6875` — preview and publication.

### 3.9.9. Reconnection of constant inputs after placement changes

**Problem**

Moving a cell can change the Crossbar, position and physical input
through which it receives a constant. The previous route may still
exist in the net's bindings, but it no longer describes the required
connection at the candidate placement.

The logical input can also lead back to an unplaced top-level constant.
Treating that alias as another ordinary driver would create a duplicate
routing request for the same input.

**Solution**

Moving treats distributed nets differently from other protected
infrastructure nets. The physical constant source remains distributed,
but the affected load belongs to the movement transaction.

The router collects the physical nets incident on the moved instances.
For a literal input it can recover the distributed net of the required
polarity. An existing physical binding supplies the source, destination,
ports and route name of the affected connection.

The logical alias is not another physical task. For example, consider
an input whose literal refers to an output of the unplaced top
instance. Before a physical binding exists, `movingInputTasks()` must
not create a task from that top instance. Once the binding exists,
the same input contributes exactly one task, from the generated
constant source to the physical input. This applies to both values.

When constructing candidate tasks, Moving includes distributed nets
even though ordinary preemption is prohibited for them. It collects
the affected bindings, avoids duplicate requests and does not classify
a distributed branch as a Fanout.

A distributed input does not require a placed source instance. Its
value can be recovered from the physical net, and the candidate's
input access must be checked against the appropriate root mask and
current leases.

Once a placement change requires reconnection,
`routeConstantTasksImmediately()` processes the affected distributed
tasks locally:

1. Save the current Moving and preemption settings.
2. Disable both settings while reconnecting the constants.
3. Skip ordinary tasks in the supplied vector.
4. Clear the Fanout flag, restore the value from the physical net and
   call `routeDistributedLocalTask()` for each distributed task.
5. Stop on the first failure and report the route name to the caller.
6. Restore the caller's settings on either outcome.
7. Remove distributed tasks from the supplied vector only if all
   immediate constant reconnections succeeded.

A failed reconnection is a failure of the placement candidate, not a
request to start recursive movement of the constant source. The
enclosing move is responsible for accepting the new placement or
restoring its saved state.

For Tile-local Const routes, placement restoration retains the affected
Crossbars and their Const peers. Restoration must recover the relevant
route identities and ownership as well as the original cell position.
A remote branch that was not displaced must not be mistaken for a new
connection of the moved cell.

This operation differs from the fixed-endpoint replacement in section
3.9.8. When the load moves, the router can select a root appropriate
to its new physical input. When only an intervening path is replaced,
the original root and input must remain unchanged.

See [Moving sinks](routing_3_07-moving_sinks.md) and
[Moving drivers](routing_3_08-moving_drivers.md) for the enclosing
placement and recovery procedures.

**Locations**

- `src/pnr/route/RouteDesign.cpp:2933-2988` — incident physical nets.
- `src/pnr/route/RouteMoving.cpp:1184-1186` — retained distributed storage.
- `src/pnr/route/RouteMoving.cpp:5354-5376` — distributed input source.
- `src/pnr/route/RouteMoving.cpp:5815-5816` — physical net polarity.
- `src/pnr/route/RouteMoving.cpp:5959-5971` — input lease compatibility.
- `src/pnr/route/RouteMoving.cpp:7281-7355` — affected binding tasks.
- `src/pnr/route/RouteMoving.cpp:11437-11500` — literal alias handling.
- `src/pnr/route/RouteDesign.cpp:5199-5239` — immediate reconnection.
- `src/tests/pnr/pnr.cpp:903-952` — unbound and bound literal aliases.

### 3.9.10. Completion conditions, failure diagnostics and regression tests

**Problem**

Discovering every constant input does not prove that the router has
connected it. Completing the Const stage does not prove that subsequent
preemption or placement changes have preserved every connection.

A failure can originate in preparation, endpoint selection, local
routing, resource acquisition or later repair.

**Solution**

The router checks completion at several levels.

For an individual task, an existing complete route or a successfully
installed new route satisfies the request. Finding an endpoint or a
candidate path alone is insufficient.

For the Const stage, the working queue must become empty. Three
different conditions can terminate an unsuccessful stage:

- **No progress.** Unresolved tasks remain after a pass and the
  completed, active and changed counts are all zero. The router reports
  the first unresolved route. The advanced count is recorded but does
  not independently prevent this failure.
- **Insufficient progress over time.** The progress watchdog limits
  prolonged low progress across routing passes.
- **Stage timeout.** The stage deadline limits the total elapsed time,
  including work that continues to report activity.

The pass report records the work before and after the pass and the
completed, active and changed counts. The stage report also accumulates
attempts, advances, local searches and visited nodes.

After the later routing stages, `routeDesign()` checks the originally
prepared distributed tasks again. This can reveal a missing binding or
an incomplete route that was lost during subsequent work. The check
does not compare the current root with its historical value before a
preemption. Original-root preservation must therefore be proved at the
time of replacement.

The following observations help distinguish failure causes:

- If preparation finds loads but no device source of the requested
  polarity, check the device's distributed source declarations.
- If the original and prepared inputs differ, inspect passthrough
  insertion. `SCALEPNR_VCC_DEBUG` reports the endpoint changes and the
  resulting physical tasks.
- If the destination has no placement or cell type, local endpoint
  resolution cannot start.
- If no candidate has both the required roots and numeric input nodes,
  check the route Tile mapping, polarity and input pin mapping.
- If a candidate exists but no path is available, inspect the reported
  roots, targets, pin leases and occupied local resources.
- If acquisition fails after a path was found, distinguish the local
  node conflict from failure to lease the terminal pin.
- During Moving, `constant reroute failed for '<route>'` identifies
  the first failed immediate reconnection when a failure reason was
  requested. Inspect the physical input at the candidate placement.

The regression cases exercise different parts of these requirements:

- `pnr.moving_constant_alias` reproduces the erroneous unplaced-top
  task and requires exactly one physical task for an existing binding,
  for both VCC and GND.
- `pnr.constants` verifies that both values actually route to
  completion across incremental runs. It does not merely check task
  discovery.
- `9.1_const_preemption_replacement` checks replacement of a private
  branch, blocked and shared cuts, preservation of the original root
  and sibling routes, packed-input reservations and restoration of
  detached route identity.
- `9.2_transit_preserves_pending_const` checks that forward and backward
  transit avoid a mandatory JOINT of a packed constant input before
  its route has acquired the lease.
- `10.1_const_competing_local_paths` checks a case in which a compact
  VCC path leaves the only usable GND JOINT available. This example
  does not establish global optimization across all constant loads.
- `incremental_constant_packing` checks predecessor capacity, live
  routing conflicts, same and opposite polarities, alternative paths,
  missing roots and ownership that cannot be established.

**Locations**

- `src/pnr/route/RouteVCC.cpp:142-157` — preparation prerequisites.
- `src/pnr/route/RouteVCC.cpp:191-236` — endpoint diagnostics.
- `src/pnr/route/RouteDesign.cpp:4909-4923` — missing placement or cell.
- `src/pnr/route/RouteDesign.cpp:5044-5099` — endpoint and path failures.
- `src/pnr/route/RouteDesign.cpp:9218-9275` — reports and stage failures.
- `src/pnr/route/RouteDesign.cpp:10467` — final distributed task audit.
- `src/tests/pnr/pnr.cpp:867-901` — incremental VCC and GND routing.
- `src/tests/pnr/pnr.cpp:903-952` — Moving task identity for both values.
- `src/tests/pnr/pnr.cpp:1088-1089` — PnR regression dispatch.
- `src/tests/routing/9.1_const_preemption_replacement.cpp` — replacement.
- `src/tests/routing/9.2_transit_preserves_pending_const.cpp` — transit.
- `src/tests/routing/10.1_const_competing_local_paths.cpp` — competition.
- `src/tests/fpga/incremental_constant_packing.cpp:217-375` — packing.
