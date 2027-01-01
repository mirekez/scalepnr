## 3.7. Moving sinks (test family 7)

Moving a sink changes the physical input that a route must reach. It can
also change the starting point of every route driven by the same cell.
For example, moving a two-input cell may shorten the unfinished Trunk to
its first input, disconnect a Fanout at its second input and leave two
downstream sinks without their common driver.

Moving Trunks, Moving Fanouts and Moving Destinations can all encounter
this problem. The router distinguishes three results:

1. A Forward trace reaches a place where the sink can be packed.
2. A route connects the triggering signal to its exact mapped input.
3. The other inputs, displaced outputs and any connections reopened by
   the repair are complete.

The router needs all three results to keep the move. A failed retrace or a
failed downstream connection can send the search back to another packing
position, even when the first Forward trace reached the intended Tile.

The searches use the mechanisms described in
[Backward tracing](routing_3_01-backward_trace.md),
[Forward tracing](routing_3_02-forward_trace.md),
[Landing](routing_3_03-landing_route.md) and
[Takeoff](routing_3_04-takeoff_route.md).
See [Preemption](routing_3_05-preempt_route.md) for the rules for replacing
occupied routes and [Trunks and Fanouts](routing_3_06-trunks_fanouts.md)
for the structure of a shared output tree.

### 3.7.1. Selecting a sink for movement

**Problem**

An unfinished connection identifies a driver output and a destination
input. It does not tell the router which cell can move, or whether either
endpoint still needs repair.

**Solution**

`moveUnfinishedDestination()` enters destination repair through
`routeWithSinkMoving()`. An unfinished Trunk may need a route from the
driver itself. An unfinished Fanout may already have a usable branch of
the same physical output. In either case the destination is the cell
whose input must be reached, not necessarily the only cell affected.

A request can also come from another move. For example, relocating a
driver can leave a connection to a previously placed sink unfinished.
`moveSinkAndReconnect()` distinguishes the task selecting the sink from
the optional triggering task. The selection identifies the placement
to change. The trigger, when supplied, identifies the connection that
the new placement must satisfy.

A logical endpoint need not own a packed position. For an unplaced
generated passthrough, `movingPlacementTarget()` follows its connections
to find a placed sink or driver. The router can then identify the cell
whose placement matters to the repair.

Before looking up branches or reserving pins, `sinkMoving()` resolves
the trigger's current physical source. A previous repair may have
changed the source without updating the saved copy of the trigger.

The original coordinate and packing position provide a reference for
the search. They do not override placement restrictions. A fixed or I/O
destination must be reached where it is placed. If source relocation is
permitted, a failed placed connection can instead require driver
movement. A feedback connection may route to a cell already held by an
enclosing move, but it cannot recursively relocate that cell again.

Before displacing a completed output, `sinkMoving()` checks the same
receiver holds as `rerouteMovedOutputs()`. A receiver can be held by
an active input move or by a completed enclosing route on its packing
cluster. Preserve that output in both cases. Direct feedback to the
trigger driver can still reconnect during this move. Regression 8.120
checks both forms of protection.

**Locations**

- `src/pnr/route/RouteMoving.cpp:16217` - `moveUnfinishedDestination()`.
- `src/pnr/route/RouteMoving.cpp:16225` - `routeWithSinkMoving()`.
- `src/pnr/route/RouteMoving.cpp:16269` - I/O rejection and dispatch.
- `src/pnr/route/RouteMoving.cpp:16287` - `movingPlacementTarget()`.
- `src/pnr/route/RouteMoving.cpp:6642` - `moveSinkAndReconnect()`.
- `src/pnr/route/RouteMoving.cpp:6873` - trigger source resolution.
- `src/pnr/route/RouteMoving.cpp:7077` - active feedback cell check.

### 3.7.2. Reconnecting the sink without moving it

**Problem**

A queued destination may already be connected. Even when the last part
of its route is missing, moving the entire cell can destroy useful routes
that have nothing to do with the failure.

**Solution**

Check the current binding first. A nested move can finish a queued task
before the caller reaches it. `sinkMoving()` reports this case through
`already_complete` and returns without preparing a placement search.

A retained prefix provides a starting point only while it remains
connected to the driver. For example, if a Trunk still reaches the
Crossbar serving the sink, a local Landing may suffice. The router
can test that Landing before looking for incoming JUMPs. An isolated
fragment near the sink cannot supply the signal.

Placed repair can use several searches, depending on the endpoints,
the surviving tree and the active Moving stage:

- Try local Landing at the mapped input. Where repacking is legal,
  another position on the same Tile can expose a different input
  without requiring a search for another Tile.
- Trace Forward from a usable source or Backward from a candidate
  Landing. A reverse search for a retained branch must actually join
  the source-connected tree.
- Consider a separate Takeoff when an existing branch cannot reach the
  input. For a remote Fanout with its endpoints held, the router can
  test mapped first arrivals before searching retained branches deeply.
- Where preemption is allowed, test occupied Takeoff or Landing
  resources under the replacement rules. Occupancy alone is not
  permission to remove the existing route.

A failed search does not automatically justify a wider detour. In the
retained Backward search, the router records whether it saw an anchor
outside the ordinary overshoot bound that the wider bound would admit.
It retries with `held_route_overshoot_tiles` only if such an anchor
was seen, work remains and the search has not been stopped. A placed
Takeoff search can reserve work for a wider pass when the first JUMP
needs the extra allowance or a remote held Fanout qualifies.

These are conditional alternatives, not a fixed sequence for every
task. For example, a nearby nested non-Fanout in Moving Destinations
can try a wider placed trace before preparing the cluster. This probe
does not allow displacement of a completed victim.

If placed repair succeeds, there is no reason to search for a new Tile.
Otherwise the caller's movement permissions determine which endpoint
can be reconsidered.

**Locations**

- `src/pnr/route/RouteMoving.cpp:6878` - completion and nearby probe.
- `src/pnr/route/RouteMoving.cpp:3579` - retained reverse search.
- `src/pnr/route/RouteMoving.cpp:3800` - wider retained search.
- `src/pnr/route/RouteMoving.cpp:1749` - first JUMP overshoot test.
- `src/pnr/route/RouteMoving.cpp:4511` - placed Takeoff search bounds.
- `src/pnr/route/RouteMoving.cpp:4685` - held remote Takeoff handling.

### 3.7.3. Preparing the sink and its placement cluster

**Problem**

The selected sink may share a packing constraint with other cells.
Treating it as an independent cell can leave an illegal cluster, stale
endpoint mappings or routes attached to the old placement.

**Solution**

`destinationMoveCluster()` starts with the strict placement cluster.
It keeps the members that must be packed together and handles generated
endpoints separately. Generated endpoints are rehomed after the packed
members move. Passthrough insertion can change cluster membership, so
the search identifies the current cluster owner rather than relying on
an earlier instance list.

Classify connections by their physical endpoints. A connection between
two moving members depends on the new packing of both. An external
input needs a route from a source outside the cluster. An external
output can lose its old Takeoff even if its destination never moves.
The trigger is handled separately so that the router can establish it
before completing the remaining connections.

The router must be able to undo both packing and routing changes.
`moveSinkAndReconnect()` opens a `MovingRollback` checkpoint at the
current end of the active request's cut list. It registers the changing
net and remembers the destination's storage. Further changes must
preserve the original bindings, placements and affected resources for
that checkpoint.

The placement search tries legal member orders and positions together.
It must account for each member's mapped pins, existing reservations
and dependencies on passthroughs. A slot that fits the selected sink
but leaves no legal position for another required member is not a
cluster placement.

When a trial fails before the trigger is installed, the router restores
the cluster and detached passthroughs. A failure after installation can
also require restoring routes changed by recursive repairs.

**Locations**

- `src/pnr/route/RouteMoving.cpp:761` - `destinationMoveCluster()`.
- `src/pnr/route/RouteMoving.cpp:774` - canonical cluster ownership.
- `src/pnr/route/RouteMoving.cpp:6651` - original checkpoint and storage.
- `src/pnr/route/RouteMoving.cpp:7055` - sink cluster preparation.
- `src/pnr/route/RouteMoving.cpp:10769` - rejected retrace restoration.
- `src/pnr/route/MovingRollback.h:176` - checkpoint and cut boundary.

### 3.7.4. Forward tracing to a new sink placement

**Problem**

A conventional trace has a known target pin. During sink movement the
router cannot know the final input pin until it has found a legal
packing position. Enumerating empty positions alone says nothing about
whether the driver can reach them.

**Solution**

Try to move only the failing Fanout's sink. Keep the driver's output
and the other sinks in place. Search from the trigger's connected
prefix and from surviving Trunk and Fanout fragments of the same
physical output before trying another Takeoff at the driver LOCAL.

A branch may leave a retained DST, an internal JOINT or LOCAL on a
typed path, or the last JOINT of a compact Landing. Identify the
fork by Tile, node type and node number. A borrowed relay must be
leased by the same physical output. For a typed edge, `owns_dst`
describes the relay itself. For a compact Landing it describes the
incoming DST. The JUMP can own that DST after a driver move while
the Landing still owns its JOINT. Check the JOINT's live lease and
owner in either case. Exclude the sibling's input pin and fragments
that the move will detach.

The parent retains its path and leases. Store one fork reference and
the new suffix on the requesting Fanout. A failed departure leaves the
parent available to the next attempt. Only free departures can start
at a borrowed relay. Occupied Takeoffs still require a driver LOCAL
or a retained DST and a proven replacement.

The search keeps the retained prefix first and ranks other starts by
distance to the old sink or to a feedback receiver. The selected start
identifies the branch to which a successful new path must connect.

Forward traversal uses the old or preferred position as a heading.
When it reaches a DST, it can examine the packing resources served by
that Crossbar. The routing Tile and the resource hosting the cell need
not be the same. The router checks the appropriate placement resource
and maps candidate positions back to the reached input network.

A failed position does not by itself rule out the DST. Another packing
position can map the same logical input to a different pin and leave
different resources available for the other inputs. If no position
works, the trace can continue to another arrival.

Free departures and eligible occupied departures offer different ways
out of the source. An occupied departure requires a replacement proof
before its resources can be claimed. A newly available prefix can add
a starting point to the search. In all cases the reached Crossbar is
only evidence of reachability, not a completed route to the sink.

**Locations**

- `src/pnr/route/RouteMoving.cpp:7934` - retained trigger prefix.
- `src/pnr/route/RouteMoving.cpp:8036` - branch ranking target.
- `src/pnr/route/RouteMoving.cpp:8406` - candidate input feasibility.
- `src/pnr/route/RouteMoving.cpp:9004` - reached placement resources.
- `src/pnr/route/RouteMoving.cpp:9073` - reached sink callback.
- `src/pnr/route/RouteMoving.cpp:9614` - newly added trigger starts.

### 3.7.5. Placement preferences and search limits

**Problem**

The first reachable site can be a poor choice for the rest of the
cell. A site close to the triggering driver may be far from every
other input driver or separate the sink from nearby routed outputs.

**Solution**

The router uses short, directed searches to try promising regions
before spending the ordinary Forward allowance. A preference narrows
an early search. It does not make sites outside that region illegal.

During Moving Trunks and for fanouts in Moving Destinations,
`distantInputGroup()` builds a bounding box around the placed,
non-distributed signal drivers. It requires at least two distinct
drivers. If a signal driver has no placement, the router skips
this preference.

The router compares the distance from the old sink to the nearest
point in the box with the box's span plus twice the direction-switch
margin. Only a sufficiently distant group qualifies. The preferred
box then extends one margin beyond the drivers in each direction.
The trace normally tries sites in that box before favoring a routed
output near the old sink. In Moving Destinations, when at least two
loads are already routed and one is nearby, skip the input box
preference. The new output must reach the retained branches before
the other inputs can reconnect. Trying only distant sites can spend
all placement trials on that check. The ordinary search still allows
sites near the drivers. Regression 7.123 covers both orders.

In Moving Destinations, the first pass keeps neighboring cells fixed.
If all 15 fanout placements connect every input but fail on an output,
the pass allowing child moves skips the input group preference.
It can try the original sink area and the ordinary branch order
immediately. Sites in the input group remain eligible. The fifth case in
[7.123](../src/tests/routing/7.123_moving_prefers_distant_input_group.md)
checks that the first recursive load move succeeds in this situation.

A Fanout can fail earlier, while reconnecting a shared output tree.
If more than half the placement allowance went to sites that could
not reach an existing output branch and at least two loads are routed,
the pass allowing child moves aims its short search at the mean Tile
coordinates of those loads. It uses the direction-switch margin on
each axis. The ordinary branch search follows if that area fails.
The seventh case of 7.123 checks this choice after the first pass
exhausts its trials near the old sink.

Other preferences depend on the surrounding routes:

- A nearby output or more than one connected input can justify an
  early search near the preferred site. If the nearest start is more
  than twice `ROUTE_DIRECTION_SWITCH_DISTANCE` away, this pass looks
  within half that start's distance of the preferred site. For example,
  a nearest start 20 Tiles away gives a radius of 10 Tiles when the
  distance test passes.
  If every held trial failed to reconnect an output branch, the
  child pass uses one direction-switch distance for this preference.
  The ordinary search can still reach sites outside that radius.
- In Moving Destinations, a sink with multiple connected inputs can
  favor an upstream driver when that driver has more routed inputs
  than the sink has routed inputs and external loads combined.
  Each connected load counts, including loads sharing an output fork.
  When the counts tie and there is a connected load, favor the
  upstream driver if the first retained branch is within five Tiles
  of it on each axis. This keeps a direct Landing at that branch
  eligible before tracing toward the old sink.
- For nearby feedback, the first search tries to keep the sink within
  `ROUTE_DIRECTION_SWITCH_DISTANCE` of the feedback receiver.
- If all available held trials connected the inputs but failed on
  outputs, the restart can favor the original area when the first
  held site was still too far away. The preferred pass can also try
  sites where all inputs connected before considering other sites.

For the input group and nearby passes, the router divides
`moving_trace_budget` by the number of remaining starts. It clamps
the result between `fixed_trace_budget` and
`initial_moving_placement_states`. This gives each start a bounded
probe even when a large tree supplies many alternatives.

Outside replay, the router also checks Landings reachable with at
most one JUMP before following an exit more deeply. For example, if
one LOCAL has two free exits, the second can reach a legal site
directly even though the first leads to a long search.

The search limits measure different things:

- The state allowance bounds the work spent exploring a start.
  `initial_moving_placement_states` is twice
  `full_search_states_per_hop`. The ordinary `moving_trace_budget`
  uses `RouteSearchBudget::default_state_limit`.
- A JUMP limit bounds route depth, not the number of states explored.
  Two paths of the same depth can require very different search work.
- The connection timer can stop several searches sharing one request.
  Finding a new start does not by itself start a new request.

`MovingRollback::beginPlacement()` charges a reached slot before its
fixed-site retrace. Restoring the rejected route does not refund that
trial. Merely skipping a site in the preferred scan does not charge it.

**Locations**

- `src/pnr/route/RouteMoving.cpp:6816` - `distantInputGroup()`.
- `src/pnr/route/RouteMoving.cpp:8019` - feedback receiver and radius.
- `src/pnr/route/RouteMoving.cpp:8490` - preferred site and distance.
- `src/pnr/route/RouteMoving.cpp:9148` - input group search.
- `src/pnr/route/RouteMoving.cpp:9172` - nearby placement scan.
- `src/pnr/route/RouteMoving.cpp:9189` - preferred search radius.
- `src/pnr/route/RouteMoving.cpp:9193` - per-start preferred work.
- `src/pnr/route/RouteMoving.cpp:9211` - direct Landing pass.
- `src/pnr/route/RouteMoving.cpp:10707` - skipped and charged sites.
- `src/pnr/route/MovingRollback.h:138` - `beginPlacement()`.
- `src/pnr/route/TraceRouteCommon.h:77` - initial placement allowance.
- `src/pnr/route/TraceRouteCommon.h:79` - ordinary Moving allowance.

### 3.7.6. Sink packing and input reservations

**Problem**

Two inputs can each have a legal Landing when tested separately but
require the same exclusive resource. Installing the trigger alone can
therefore leave a packed sink that cannot receive its other signals.

**Solution**

For each packing choice, map the member positions to physical
Crossbars and pins. Check the available packing resources and current
input reservations. The trigger must be able to reach its mapped
input from the candidate arrival.

`placementInputsCanGround()` checks whether the inputs can Ground and
then looks for compatible Landing paths. The second check is essential.
For example, suppose input A can use DST 2 or DST 5 while input B can
use only DST 2. Choosing DST 2 for A makes B impossible. A simultaneous
assignment can instead reserve DST 2 for B and DST 5 for A.

The trigger's signal comes first. For independent signals the router
counts the available direct DSTs, using the intersection of direct
and available resources. Trying the more constrained signals early
reduces the number of conflicting choices. Inputs sharing a signal
must retain their grouping and required signal order.

A tentative assignment reserves the resources needed by the other
inputs while the router checks the remaining paths and the cell's
output Takeoffs. Changing one Landing can make a different assignment
possible without changing the packing. Alternative Landings for one
packing choice share the applicable search allowance.

Passing this test establishes that the local resources can coexist.
It does not establish a route all the way from each remote driver.
Those routes are completed after the trigger is installed.

**Locations**

- `src/pnr/route/RouteMoving.cpp:5716` - `placementInputsCanGround()`.
- `src/pnr/route/RouteMoving.cpp:5866` - available direct DST count.
- `src/pnr/route/RouteMoving.cpp:5872` - trigger and Landing ordering.
- `src/pnr/route/RouteMoving.cpp:8405` - sink packing and transit policy.
- `src/pnr/route/RouteMoving.cpp:11679` - provisional input Landings.

### 3.7.7. Retracing the route to the fixed sink position

**Problem**

The discovery trace reached the candidate while holding temporary
routing resources. Keeping those resources during a second search
can block the very path that the router needs to prove. Accepting
the discovery path without a retrace can connect the wrong input.

**Solution**

`finish_reached_sink()` checks that the candidate is still at the
selected Tile and position. It records the starting branch, route
depth and fragment count. The depth is measured in JUMPs, not by
counting every fragment of the route.

The router saves the Forward search state and suspends speculative
leases. The packing position and mapped input now stay fixed.
`scan_move_candidate()` must find a route to that input within the
JUMP depth established by discovery.

After testing direct JUMPs, the router can give the branch that
found the slot a separate retrace. For a fixed sink, the ordinary
deep search divides `moving_trace_budget` among the remaining starts,
with a minimum of `fixed_trace_budget` per start. This share can be
too small to repeat the search that discovered the placement.

If more than one JUMP is allowed, the discovery start is still among
the alternatives and its share is below
`initial_moving_placement_states`, the router can retry that start
with the full initial allowance. It first aims at the search target
and can then try the preferred site as a different heading. Neither
heading changes the required input, the packing or the JUMP limit.

Before displacing an owner at an occupied Takeoff, the router checks
whether existing output branches can serve the connection and whether
the required replacement can be proved. A speculative path through an
occupied resource is not an installed replacement.

On success, `publish_move()` installs the trigger, collects the
affected routes and invokes the placement completion callback while
the Forward search is suspended. Publication is still reversible.

If the retrace fails, the router restores the cluster and detached
passthroughs. If the trigger was published but a later repair failed,
the router rebuilds the starting points from the restored bindings
before continuing the suspended search. It must not reuse branches
that existed only during the failed repair.

**Locations**

- `src/pnr/route/RouteMoving.cpp:9230` - fixed-site work per start.
- `src/pnr/route/RouteMoving.cpp:9246` - discovery start and headings.
- `src/pnr/route/RouteMoving.cpp:10677` - incident route collection.
- `src/pnr/route/RouteMoving.cpp:10702` - `finish_reached_sink()`.
- `src/pnr/route/RouteMoving.cpp:10734` - depth and saved search state.
- `src/pnr/route/RouteMoving.cpp:10756` - fixed-site retrace and publish.
- `src/pnr/route/RouteMoving.cpp:10784` - rebuild restored starts.

### 3.7.8. Reconnecting the other sink inputs

**Problem**

Once the trigger is connected, a remote input can consume a branch
needed by a nearby Fanout. A recursive driver move can also reopen an
input that the router has already finished.

**Solution**

The completion callback first brings nearby placed Fanout inputs to
the front, preserving order within each group. It uses the direction
switch window to identify nearby endpoints. This happens before the
Landing leases refer to individual tasks.

`moveInputSources()` checks the endpoints, protects the input routes
and handles constant tasks immediately. For a newly placed cell it
then gives priority to inputs whose source placement owners are
already active in the recursion. These sources cannot move again to
rescue the candidate.

`MovingInputLandings` leases compatible Landings for the inputs.
Failure to allocate them rejects the placement. While the leases are
held, the router can also test outputs leading back to a held sink:
moving that sink later cannot rescue a failed feedback connection.

When a child reconnects an input of the held sink, it borrows that
input's reservation. Each nested placement saves the enclosing
claims before the first loan. If another connection rejects that
placement, rollback restores the claims and reapplies their leases
after releasing the rejected routes. Regression 7.102 checks that
the next placement can borrow the same Landing again.

For each remaining input, the router resolves the current source and
checks completion again. It hands off the provisional Landing for
that input and reclaims shared resources as connections complete.
It tries to reuse the existing route or reconnect the placed
endpoints. In eligible cases a further Landing probe can use a
retained prefix or an existing driver exit without moving the driver.

When neighboring cells are held, failure of placed repair can request
a pass with child moves. When movement is allowed, the router can
call `routeWithDriverMoving()` for the unfinished input. It rechecks
earlier inputs after a nested move rather than relying on a queue
entry that may already have been retired.

After a successful driver move the input scan restarts at index zero.
For example, if moving B's driver invalidates the completed route to
A, the router repairs A before it can finish the input pass.

A failed nested repair reports the deepest unfinished connection.
After all inputs succeed, `InputRouteProtection` keeps output repair
from completing one route by evicting a required input.

**Locations**

- `src/pnr/route/RouteMoving.cpp:6701` - nearby Fanout ordering.
- `src/pnr/route/RouteMoving.cpp:6728` - completed input protection.
- `src/pnr/route/RouteMoving.cpp:11654` - `moveInputSources()`.
- `src/pnr/route/RouteMoving.cpp:11686` - outputs to held sinks.
- `src/pnr/route/RouteMoving.cpp:11751` - Landing handoff and probes.
- `src/pnr/route/RouteMoving.cpp:11776` - reuse and placed repair.
- `src/pnr/route/RouteMoving.cpp:11800` - child move policy.
- `src/pnr/route/RouteMoving.cpp:11811` - `routeWithDriverMoving()`.
- `src/pnr/route/RouteMoving.cpp:11824` - restart the input scan.

### 3.7.9. Rebuilding the moved sink's output routes

**Problem**

The moved cell is itself a driver. Its old output routes can include
a common Trunk, several Fanouts and feedback to a cell held by the
current move. Rebuilding every route independently can waste a
surviving branch or disconnect an already repaired sibling.

**Solution**

Merge affected bindings and incident tasks once. For each output of
the moved cluster, keep the physical source selected during packing.
This includes connections that had no route before the move. Preparing
one of those endpoints again can insert a mux with a different Takeoff
and leave it behind if the placement fails. Regression 7.110 checks
both a displaced route and an unstarted output.

`rerouteMovedOutputs()` first considers the existing physical tree.
Where a route is still valid, it can be reused. Where only a branch
survives, that branch can support a new connection to the sink at its
current placement.

A distant displaced Trunk can need an occupied first JUMP. Before
moving its sink, use the same Takeoff bounds as for a held sink
within the remaining Forward budget. Both the requested route and
the current owner's replacement must succeed. Regression 7.93
checks this with and without a replacement path.

For several outputs of one physical driver with no complete exit,
the router uses a stable distance sort. The first successful route
can provide the Trunk for the remaining sinks. This ordering is not
applied indiscriminately to mixed sources or an existing complete
exit.

Within that distance-sorted list, a second preference applies only
when `prioritize_large_sinks` is set and the list has fewer than
`large_fanout` entries. Sinks driving at least `large_fanout` loads
come first. A stable partition preserves distance order within each
group. The two counts describe different things: the size of the
displaced list and the size of each sink's own downstream tree.

Testing a difficult downstream tree early can reject a poor driver
site before a sibling has to move. The caller suppresses this
preference when changing sites could separate another local input
from its driver.

A placed reconnection failure may require moving the downstream sink.
With neighbors held, the caller must instead record the need for a
child move. After a recursive repair the router rechecks siblings
whose routes could have changed. A previously successful return is
not proof that the same binding is still complete.

**Locations**

- `src/pnr/route/RouteMoving.cpp:10671` - input and output collection.
- `src/pnr/route/RouteMoving.cpp:10678` - checked output Takeoffs.
- `src/pnr/route/RouteMoving.cpp:6729` - local input exception.
- `src/pnr/route/RouteMoving.cpp:6739` - output repair and final check.
- `src/pnr/route/RouteMoving.cpp:11852` - common driver and exit test.
- `src/pnr/route/RouteMoving.cpp:11861` - stable distance ordering.
- `src/pnr/route/RouteMoving.cpp:11864` - large downstream trees first.

### 3.7.10. Completing, rejecting and restarting a sink move

**Problem**

A successful trigger can coexist with an unfinished input, a lost
output branch or a connection reopened by preemption. Retrying with
neighbors movable must not start from the partial state of a rejected
placement.

**Solution**

After the input and output passes, the completion callback calls
`finishUnfinishedMovedConnections()`. It also checks cancellation
before reporting success. Only then does it append the affected tasks
to the caller's list without duplicates and clear the failure reason.
The surrounding active repair request must still finish successfully.

When a connection fails, the router distinguishes an input failure
from an output failure and preserves the responsible connection and
its diagnostic details. The failure can be returned to an enclosing
move. Restoring a rejected trial must restore the original packing,
routing bindings, resource ownership and completion state, including
the effects of cuts made after the checkpoint.

There are two different ways to continue:

- **Try another site.** Restore the rejected trial and resume the
  placement search while its work, time and placement limits permit.
  The failed trial remains charged.
- **Allow child moves.** A held neighbor, a blocking owner or an
  eligible skipped transit can indicate that placed repair alone was
  insufficient. A nested request can report that need to its parent.
  Otherwise, if the search has not been cancelled, the caller restores
  the original checkpoint before restarting.

For a restart, the router clears displaced outputs, restores the
failed-scan count, resets placement depth and releases the hold on
neighboring cells. Only the outermost move starts a new child-move
connection deadline.

For a top-level Fanout in Moving Destinations, every placement trial
can connect the triggering input and still fail to reconnect another
input. If this happens for the entire placement allowance and the
triggering driver is eligible and has not been tried, keep the sink at
its original position and call `routeWithDriverMoving()` first.
The driver must also reconnect its other loads. If it fails, restore
its routes and continue the sink pass with child moves allowed.
Both searches share the child pass deadline. The caller skips the
later driver attempt in this case. Regression 7.112 checks both outcomes.

The router normally restores the earlier tried-site list so that a
placement blocked by a held neighbor can succeed with child moves.
If a direct sink search spends its full placement allowance, its
restart keeps only the new slots with a recorded output failure in
the tried list. The output check runs before installing the trigger
and before any child can move. Remove those slots from the free sites
as well, so they cannot block a transit cut at the next site.
A failed fixed retrace or a held input at a different slot remains
eligible. Otherwise a single such failure could make the second pass
repeat all the output failures without reaching a new placement.
With trials left, the restart still checks for an exact match of the
packing and the input path before reusing a failed output check.

In Moving Trunks, the two sink passes can start in separate calls.
This happens with a fixed driver and also when a movable driver has
no retained output to probe and a failed move restores its original site.
If every trial in the first call failed to reconnect the sink's outputs,
the second call skips those slots. The output check runs before children
can move, so repeating those trials can consume the entire allowance
before a new site is reached. A mixed pass discards its output proofs
across the driver probe. Each call restores the caller's tried-site list.

If the repair ultimately fails, `moveSinkAndReconnect()` restores the
original checkpoint, clears the published-move and already-complete
indications and propagates the failure when requested. No partial
placement is accepted merely because the trigger once connected.

**Locations**

- `src/pnr/route/RouteMoving.cpp:6671` - scoped placement history.
- `src/pnr/route/RouteMoving.cpp:6720` - sites with connected inputs.
- `src/pnr/route/RouteMoving.cpp:6739` - final checks and affected tasks.
- `src/pnr/route/RouteMoving.cpp:6753` - recursive rejection reason.
- `src/pnr/route/RouteMoving.cpp:6779` - first attempt and restart.
- `src/pnr/route/RouteMoving.cpp:6800` - request finish and restoration.
- `src/pnr/route/MovingRollback.h:155` - `requestChildMove()`.
- `src/pnr/route/MovingRollback.h:166` - `restartWithChildMoves()`.
