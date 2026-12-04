!!! Never put in these documents any results of tests or their lists/descriptions or results of experiments or unsure things or general talks. These files only for short requirements / explanations !!!
!!! This is the main requirements file, not history or protocol of changes, be laconic, write worthy things, feel free to reasonably shorten this file or statements here !!!

# Routing Rules

## In brief

We use two types of routing: fast (angle-guided) and full (combinational search). Tracing hands off to full search within five Tiles of its target. Full search can visit Tiles up to eight away from that target during Takeoff, Grounding and GAP Repair.

### Routing stages, in order

1. **Clock:** connect clock sinks through dedicated resources; protect the completed clock trees.
2. **Const:** connect each constant load from its local constant root; do not treat constants as ordinary trunks or fanouts.
3. **Basic (Generic):** route one trunk per ordinary physical driver; send failed trunks to Moving Trunks and leave additional sink branches for Fanouts.
4. **Moving Trunks:** establish Grounding at the current or a nearby sink placement, then trace backward toward the old driver to find a legal Takeoff. Finish the moved endpoints' inputs in the requesting call. Finish all trunks before Fanouts.
5. **Fanouts:** connect the remaining sinks by branching from source-connected trunks or completed sibling branches; send failed branches to Moving destinations.
6. **Moving destinations (Fanouts moving):** trace forward from an existing branch point, find a legal new sink placement, and recursively route its inputs through Moving Trunks.

`RouteFanouts.cpp` owns Fanout seed tracking, branch selection, branch retries, and reuse of completed sink inputs. `RouteDesign.cpp` dispatches the routing stages.

### Routing engines

`ROUTING_EFFORT` defaults to two intermediate LOCAL or JOINT nodes for fast
Grounding and Takeoff. The mapped pin LOCAL and physical SRC or DST are
endpoints. A physical landing within five Tiles can enter full Grounding,
which has a standard allowance of 20,000 states.

1. TraceRouteBackward.cpp fast trace

   1.1. start_from_local_also_preemption: **Ground the Moving Trunks sink.**
     Moving Trunks calls `traceBackwardToTakeoff()` to enter
     `TraceRouteBackward::run()`. Grounding connects the mapped input LOCAL
     to a physically connected DST in the sink Crossbar. Compact entries
     give the angle-guided trace its first starts. `Docking::TerminalSearch`
     uses `fullSearch()` for longer LOCAL and JOINT paths, including directed
     SRC-to-JOINT arcs with a free SRC and resolved LOCAL links across Tiles.
     Compact Grounding entries check their current leases and packed input
     reservations even when a JOINT carries a learned reverse dead-end mark.
     Full Grounding from a retained anchor DST can recheck marked JOINTs
     within the sink Crossbar after resolving a free arrival there.
     The target Crossbar search follows nodes reachable from a DST or a
     resolved LOCAL ingress. Dedicated links can extend beyond the ordinary
     Grounding window within the shared Tile visit limits. The typed ingress
     probe uses the standard Grounding expansion allowance so the remaining
     trace can try an occupied entrance. The backward trace continues from
     the selected DST toward the driver. If an occupied Grounding cannot
     reach the driver, retry it with the exact incoming SRC when the same
     eligible transit owner holds both ends of that jump.
     See item 3.1 for
     Basic's Grounding to an anchor outside the sink Crossbar.
   1.2. trace_backward: **Fast transit through a Crossbar.** `TraceRouteBackward::next()` uses
     `fastSearch()` to find a predecessor DST through a direct arc, one JOINT,
     or one LOCAL. It skips bridges reserved by packed inputs, including
     mandatory JOINTs for pending Const loads. On exhaustion it advances to
     the next physical predecessor or returns to the parent hop. Within five
     Tiles of a fixed driver's output, it can try Docking as in item 4.1.
     `1.2_trace_backward_detour` replays a captured first-success detour
     alongside a free nine-jump route on the same Crossbars.
   1.3. trace_backward_moving_source: **Only for moving: Takeoff at the driver.** When the trace reaches an SRC
     at a Tile that can host the driver, `TraceRouteBackward::next()` calls
     `Docking::tryDriver()`.
     The Moving placement probe calls `routeOutTry()`, which uses
     `Docking::visitLocalEndpoint()` and `fullSearch()` to connect the mapped
     output LOCAL to that exact SRC in the candidate Crossbar. Success completes the
     trunk by joining this Takeoff to the suffix already traced from the sink.
     Before accepting a new placement, verify that its Const inputs remain
     reachable with the chosen suffix and Takeoff using their Crossbar nodes.
     Use the Takeoff's registered output endpoint to check driver LOCAL ownership.
     If the Takeoff fails, the trace can continue through the Crossbar.
   1.4. trace_backwards_docking_5x5: **Occupied Takeoff.** Moving Trunks can
     test an occupied Takeoff at the driver's current placement after its
     free check. For other placements and fixed drivers it uses the
     blocked-driver probe after the free trace fails with budget remaining.
     `TraceRouteBackward::tryBlockedTakeoff()` uses that probe to verify the
     output LOCAL connection and the exact first jump into the traced suffix.
     `preemptTakeoff()` cuts eligible transit or a proved local Const branch.
     Retiring the moved driver's old route trees or cutting Grounding may
     already free the proved first jump. Recheck its live leases before cutting.
     `BlockingRouteRepair::finish()` handles the cut routes after the requester
     takes ownership.

2. TraceRouteForward.cpp fast trace

   2.1. finish_to_local_also_preemption: **Trunk Takeoff at current placements.** Basic and ordinary trunk tasks
     dispatched during Moving can reach `routePlacedConnection()`. It first
     checks the direct resource path with `tryDirectResourceRoute()`. For a
     fabric route, `traceFixedConnection()` starts `TraceRouteForward::run()`
     at the mapped output LOCAL. If the sink is within five Tiles of that
     LOCAL's Tile, `finishApproach()` can try bounded Grounding from there,
     including its Takeoff. An endpoint cut proved under item 3.3 uses the
     blocking repair in item 5.1.
   2.2. trace_forward: **Continuation and Fanout Takeoff.** For a retained prefix,
     `extendPartialRoute()` calls `traceFixedConnection()` from its landing
     DST. For a new Fanout branch, `routeFanoutTask()` calls
     `routeFanoutConnection()`, which passes a source-connected branch point to
     `traceFixedConnection()`. The first jump of the new branch is a Takeoff.
     Rank ordinary branch points by Manhattan distance to the nearest mapped
     sink Crossbar before applying the attempt limit. For equal distances,
     prefer Tiles with fewer existing forks, then DSTs with at least three
     available exits. Keep occupied Takeoff candidates for the preemption
     checks, and use the mapped driver output as a fallback.
     Fixed tracing counts each physical departure in the retained prefix
     before searching the suffix, so both parts share the two-visit limit.
     A failed Grounding at the retained tip can pop that tip so a later
     attempt starts from a different DST.
     Forward transit preserves the same packed input reservations as item 1.2.
   2.3. trace_forward_moving_destination: **Angle-guided trace for Destination Moving.**
     `moveUnfinishedCell()` passes a selected branch DST or mapped driver LOCAL
     to `routeForwardToPlacement()`, using the sink's old position to rank
     exits. `TraceRouteForward::next()` follows a free SRC to its resolved DST
     and calls the Moving placement probe there. If the probe rejects the
     arrival, the trace can continue through that Crossbar. An exhausted
     child returns to its parent's next exit. A placement that can Ground
     the triggering input completes the suffix as in item 7.1.
   2.4. trace_forward_docking_5x5: **Fixed-sink Grounding after a landing.** `TraceRouteForward::next()` calls
     `Docking::appendTerminal()` to run the fixed-sink probe. The probe uses
     `localSearch()` to try the mapped input from the reached DST. A path
     through one intermediate LOCAL on the sink Tile can also finish here
     without consuming the backward Grounding allowance.
     For an ordinary sink, `finishApproach()` hands the first reached DST
     within five Tiles of the sink's Tile to `dockGrounding()`. This is a square window with
     `max(abs(dx), abs(dy)) <= 5`. `traceMovingConnection()` uses the same
     window for ordinary fixed sinks. Its direct checks also use
     `Docking::visitLocalEndpoint()` for a typed path in the reached
     Crossbar when compact Grounding fails. These checks remain available
     after the shared nearby Docking allowance is spent.
     At a fixed DST the entire forward root ends when Grounding succeeds,
     fails or has no states left to search.
     The I/O window is described in item 3.4.
     A learned transit dead end may still Ground on any mapped terminal Tile.
     When a placed Moving Fanout has no free compact Grounding, Docking can
     trace backward from a typed ingress to a live retained branch after the
     one-hop checks. The backward join shares the existing Docking allowance.
     A join keeps both placements and reuses the proved prefix.
     If the retained component is disconnected or the free trace exhausts
     its allowance, Moving can prove a compact Grounding from a retained DST
     through one free relay and an occupied final jump. It validates the
     exact SRC and DST together with the existing owner rules. The proved
     suffix takes the leases before Repair handles the displaced transit.
     During the Moving Trunks stage, a placed Generic trunk with its own
     retained prefix also checks compact Grounding back to a live prefix DST
     before the deeper trace. The join completes its binding and releases the
     replaced tip. A recursive call that finishes a moved destination uses
     the existing input reconnection order for Generic trunks.

3. Docking.cpp forward Grounding from a placed sink back to the forward trace

   3.1. docking_sink: **Ground to the exact trace anchor.** Given a driver LOCAL or reached
     DST within the window in item 2.4, `dockGroundingFromSink()` starts at the
     terminal DSTs of the placed sink's mapped input LOCAL. It checks direct
     and one-relay joins first. When every departure from an anchor DST is
     leased, check Grounding on that Crossbar and through its resolved LOCAL
     links. Skip the reverse SRC approach unless the caller can prove an
     occupied Takeoff. For a two-relay join, it groups the anchor's
     free physical landing DSTs by Tile. The reverse search intersects those
     DSTs with the first relay's arrivals that can reach its chosen SRC.
     Each expansion for this join uses the same Grounding budget as the
     recursive search through longer paths to the exact anchor. Compact and
     typed Grounding both check two-relay joins before the recursive approach.
     The longer reverse walk ranks each available predecessor DST toward the
     anchor using the loaded physical jump directions. This lets it try paths
     toward the anchor before spending its allowance on detours.
     Follow resolved physical links only inside the Grounding window. `fullSearch()`
     can follow any number of free intermediate LOCALs and JOINTs to the
     mapped input within the search budget. Check live occupancy and
     packed input reservations for each intermediate node. For an ordinary
     packed input, reserve a JOINT only when every path from a physically
     connected DST to the input LOCAL in that Crossbar uses it.
   3.3. docking_sink_preemption: **Endpoint preemption proof.** If free routing fails,
     `traceFixedConnection()` can preempt only after bounded Grounding proves
     a complete path. The proof identifies the occupied first jump for
     `preemptTakeoff()` or the occupied sink entry for
     `preemptGroundingTerminal()`. If the fast trace exhausts its choices
     before reaching the Grounding window in item 2.4, that start fails.
   3.4. docking_sink_io: **I/O Grounding.** Use the same sink-originated search
     with the five-Tile handoff and eight-Tile search radius. Router calls use
     a bounded view of the shared reverse connectivity index for both ordinary
     and I/O Grounding. Build the device index before ordinary net timers start.

4. Docking.cpp backward Driver-originated Docking for a backward trace

   4.1. docking_driver: **Only for a fixed driver: Takeoff within five Tiles.** On arrival at a
     DST with `max(abs(dx), abs(dy)) <= 5` from the fixed driver’s routing Tile,
     `TraceRouteBackward::next()` calls `dockTakeoffFromDriver()`. It starts at
     the mapped output LOCAL and searches forward through free Crossbar arcs
     and physical connections within eight Tiles of the driver. The search
     joins the exact DST of the existing sink suffix and shares the trace's
     expansion allowance. If it fails, the trace can try its next reverse hop.
     Before tracing Grounding entries, inspect each fixed driver's free typed
     component under the projected leases. A closed component rules out Docking
     to an absent DST for this attempt. A capped walk leaves the usual search
     available, and occupied Takeoff proof still runs independently.
   4.2. docking_driver_preemption: **Occupied driver Takeoff.** After the free
     trace fails, `dockTakeoffFromDriver()` can prove a complete approach from
     the output LOCAL through a first jump with an occupied JOINT, SRC or
     landing DST. `preemptTakeoff()` can cut eligible transit or a proved
     local Const branch in Moving Trunks. Moving Trunks installs the proven route and
     `BlockingRouteRepair::finish()` repairs the cut binding in the same call.
     Failure to install or repair the route fails routing.
   4.3. docking_driver_io: **Join a suffix from a fixed I/O sink.** The backward
     trace starts at the mapped I/O input LOCAL. Once it reaches a DST within
     five Tiles of the driver, `dockTakeoffFromDriver()` joins that exact DST
     and completes the connection to the I/O input.
   4.4. **Secondary register Takeoff.** Tthe primary register
     drives its Q pin and the secondary register drives the lane's MUX pin.
     Packing must leave that pin available when the secondary register or its
     neighboring LUT needs it for an external net.

5. RouteRepair.cpp angle-guided Repair

   !!! GAP driver's side must not finish with SRC, GAP sink's side mustnt finish with DST.
   !!! Release the cut visits before Repair, retaining the boundary nodes and the JUMPs that connect them to the surviving route.

   5.1. **Entry from endpoint preemption.** `preemptTakeoff()` or
     `preemptGroundingTerminal()` cuts proven transit and calls
     `rememberCutRoute()`. After the requester owns its route,
     `BlockingRouteRepair::finish()` calls `repairCutRoute()` for each cut
     binding. `repairTaskGapsImpl()` runs `RouteRepair::run()` on recorded
     GAPs. A cut binding that cannot be repaired follows the GAP failure rule
     below. In Fanouts, retire only the failed branch back to its branching
     point and queue its sink. If the cut belongs to the trunk itself, keep
     its connected route up to the GAP. In Moving Trunks, check the same
     physical driver and output port for a surviving completed route. When
     one exists, keep it leased and queue only the failed binding as a fanout.
     If none survives, Moving Trunks releases the affected output tree and
     queues its loads to rebuild it. Basic also uses the whole-tree restart.
     A completed Moving Trunks requester can retire once every victim is repaired or queued.
     The stage deadline and watchdog still govern the queue.
     An RTL bus can hold independent drivers,
     each with its own routes and outstanding cuts. Const uses its distributed
     local repair path.
   5.2. **Trace toward the retained boundary.** `RouteRepair::run()` restores
     the incoming JUMP's DST at the driver boundary when its lease is
     available. If another signal owns it, remove the preceding visit and
     search from the earlier DST or LOCAL. Release the sink visit's internal
     switches and retain its outgoing JUMP at the SRC. At a mapped pin, keep
     the LOCAL. The first forward search starts at the driver's retained DST
     or follows an available Takeoff from a LOCAL. More than five Tiles away
     on either axis, `fastSearch()` ranks direct exits and exits through one
     JOINT or LOCAL. Within five Tiles on both axes, use item 6.1.
   5.3. **Preserve other bus drivers.** Repair releases bindings for the
     failed physical driver and leaves other bits' drivers and cuts owned.
   5.4. **Identify the cut at a deadline.** While the GAP search runs, the
     active task diagnostics identify the cut binding and its requester.
   5.5. **Read active claims in the current Tile.** Track the live DST and
     departure used by each active frame to check local route ownership.

6. RouteRepair.cpp forward full search

   !!! GAP driver's side must not finish with SRC, GAP sink's side mustnt finish with DST.
   !!! Release the cut visits before Repair, retaining the boundary nodes and the JUMPs that connect them to the surviving route.

   6.1. **Close a nearby GAP.** Within five Tiles of the GAP end,
     forward `fullSearch()` enumerates direct, JOINT, and LOCAL choices.
     Different bridges to the same SRC remain separate choices. At the sink,
     connect an available DST through the Crossbar to the retained SRC or
     LOCAL. For a single compatible DST, the reverse search can follow its
     incoming JUMPs to the forward search or to an exact same-source segment.
     Repair runs one forward pass for each selected pair of GAP boundaries.
     Replay checks the owner, resolved destination and active path for
     every shared departure. A forward root that times out ends this GAP Repair
     attempt and lets the scheduler requeue the binding.
     Index up to three free forward hops within the
     shared GAP allowance. At each reverse-search Tile, check every incoming jump
     for an exact join to those DSTs before following angle-ranked predecessors.
     If every usable departure at the anchor is a same-source jump inside the
     square, follow those jumps first. Check for a reverse join once an arrival
     offers a free departure or a shared jump out of the square.
     At an arrival with no shared exit, follow up to eight free DSTs before
     the reverse search. If this proves the retained island unreachable,
     close that search branch. If the probe
     reaches its bound, the usual search remains available.
     After leaving the retained prefix through a free jump, Repair can skip a
     free arrival outside the union of the closed components of every
     compatible DST at the retained SRC or input LOCAL. If any component probe
     is incomplete, the forward search continues with the usual checks.
     When the anchor is the sole join, the
     last reverse hop checks its exact Tile and DST. The forward engine checks
     each jump and its ownership before Repair inserts the replacement.
     After the five-Tile handoff, forward branches and reverse proofs stay
     within eight Tiles of the GAP end.
     At a nearby retained start or the first free arrival from outside the
     window, try the angle-ranked reverse walk first.
     If it spends the short probe allowance, expand the smaller free frontier
     from either boundary and try a bridge through their exact meeting DST.
     If replay rejects the combined path, keep searching for another meeting
     within the same label and time limits.
     Skip entrances already at the retained path's Tile-visit limit. Replay
     the bridge with live leases and Tile visits. Use the remaining search
     allowance for the recursive reverse walk and normal forward search.
     Reverse expansions use at most a quarter of the GAP label allowance.
   6.2. finish_retained_gap: **Use the retained GAP boundaries.** Repair
     keeps the route that reaches the driver DST or LOCAL and the route
     leaving the sink SRC or LOCAL. The bridge chooses the JUMPs and
     Crossbar connections between those boundaries. A retained driver LOCAL
     can start through a resolved device connection to a DST. A completed
     sibling can supply the same mapped input through its existing route.

7. RouteMoving.cpp moving Destination forward fast trace

   7.0. moving_destination_find_branch: **Select a Fanout branch point.**
     `moveUnfinishedCell()` tries the indexed source-connected branches first.
     If they are exhausted, it looks for another branch point in the live
     route bindings. If the free branches fail, `visitTakeoffJumps()` can
     select an occupied transit jump for a new branch whose exact landing
     can host and Ground the sink. The cut and repair follow items 7.2 and 5.1.
   7.1. moving_destination_find_place: **Trace a Fanout to a new sink placement.**
     `routeForwardToPlacement()` traces from the selected branch point and
     probes packing at reached Crossbars. Check Grounding at each start and
     its first physical landings before tracing a longer detour. This also
     applies to a single retained DST or a mapped driver LOCAL. At each candidate,
     `Docking::visitLocalEndpoint()` uses `fullSearch()` to connect the
     reached DST to the mapped input LOCAL in the same Crossbar, or
     `borrowCompleteRepairTerminal()` supplies an existing connection.
     A fixed DST and pin pair checks each typed node once under the current leases.
     Before accepting the candidate, verify that the selected Grounding still
     leaves a path from each local Const root to its packed input.
     `anyRoutableOutputCandidate()` checks
     local Takeoff for the candidate's connected outputs. A rejected candidate
     leaves the trace free to try another hop.
     The first trace returns the selected packing and releases its search leases.
     Discard its fragments and run a fresh forward trace aimed at the placed
     sink. The second trace tests Grounding only at the selected placement and
     supplies the route to lease. If the new heading fails, another root can
     try the original heading with that same fixed sink.
   7.2. moving_destination_preempt_place: **Occupied Takeoff for a move.** If free branches fail,
     `visitTakeoffJumps()` can supply a first jump whose exact landing can host
     the sink. The same sink probe must prove Grounding from that DST before
     `preemptTakeoff()` cuts the occupied jump. Check cut eligibility at the
     packed placement because a victim's transit Tile can become an endpoint.
     If the cut is ineligible there, continue the placement search. A Grounding JOINT can be used
     when the same cut will release its lease at that landing. Packed input
     reservations, other transit leases and JOINTs used by the requesting
     Takeoff in the landing Crossbar still constrain the Grounding path.
   7.3. moving_destination_fix_other_inputs: **Other inputs and outputs.** Once the triggering input is routed,
     `fpga::invalidateMovedSinkRoutes()` removes obsolete private input
     suffixes and `unrouteSourceTree()` invalidates outputs whose drivers moved.
     `moveInputSources()` and `rerouteMovedOutputs()` give each affected
     connection one `repairMovedConnection()` attempt at its current
     placements. If it fails, `driverMoving()` handles an input and
     `sinkMoving()` handles an output. If a completed enclosing request
     holds the output's sink, try Grounding backward at both current
     placements so the engine can prove occupied endpoint jumps together.
     An exhausted recursive move returns its deepest unfinished connection
     to the caller. Retry the next parent position from the original branch
     with the current placements and queued Repair restarts. Endpoint
     preemption cuts go through `BlockingRouteRepair::finish()` as in item 5.1.
   7.4. moving_destination_to_io: **Fixed or I/O sink.** `moveUnfinishedDestination()` can call
     `moveUnfinishedTrunk()` for an eligible upstream driver.
      Use fast tracing here and throw failed routing
   7.5. **Pending Fanouts after a move.** A deferred branch that has never
     run has no physical binding. When either endpoint moves, keep the
     unfinished task in its queue until it can route from the live Takeoff.
   7.6. **First attempt at the placed sink.** After a Fanout handoff, route a
     deferred branch with no previous attempt or binding through the ordinary
     Moving task dispatcher. It checks the current Grounding before moving
     the cell and changing its other connections.
     If destination relocation exhausts its placements without publishing
     a move, the task dispatcher and the relocation queue can finish a placed
     Fanout or Generic connection by proving an occupied Takeoff or Grounding.
     Repair the resulting cuts through the requesting task.
     When blocking Repair releases a net and a queued task has no committed or
     free Takeoff, the same dispatcher bounds the placed forward probe before
     the backward trunk search, including for frozen sinks. It can recover an
     occupied Takeoff at the driver or
     move the driver after verifying Grounding.
     While a focus is active, a released trunk can use the same backward search
     when its physical driver, including the owner of an adapter, is the focus.
   7.7. **Displaced outputs after Fanouts.** If a recursive Moving Trunks call
     moves an input driver during Moving destinations, its former outputs
     resume as deferred branches of the current stage. Their replacement
     paths must use the driver's new Takeoff.
     An output cut by a destination move gets a bounded forward probe when
     its sink can move. This includes logic admitted in an earlier run that
     Moving can reopen. Exhausting the probe lets Moving try another sink
     placement while the driver's new connections stay live.
     When an enclosing Repair holds a displaced Fanout's sink, try its mapped
     driver after the retained trace fails. Check short detours from that
     Takeoff before the ordinary forward depth can follow a longer corridor.
   7.11. **Nearby branches for placed inputs.** The forward Moving trace
     tries retained branch points in distance order from the sink Crossbar.
     Equal distances favor the shorter retained prefix.
     The task Net supplies its retained paths and the seed index adds
     completed branches on other Nets from the same physical driver.
     After the retained landings fail, a Fanout can try a second Takeoff from
     the driver LOCAL that roots the retained trunk.
     A spent retained-tree allowance still permits an immediate free driver
     jump and Grounding. A cancelled routing stage ends both probes.
   7.14. **Ground directly from retained landings before tracing a detour.**
     The fixed-position probe tries the mapped sink Crossbar's retained DSTs
     for a free Grounding path, then checks the landings one hop from each
     branch or mapped driver LOCAL.
     Within five Tiles, sink-originated Docking can also join the mapped
     driver LOCAL directly, including a Takeoff through two JOINTs.
     Deeper tracing continues in distance order with the remaining allowance.
     Destination relocation checks each retained branch's arrival and first
     jump for legal packing and Grounding before extending any branch farther.
     A typed Grounding that starts at a free retained DST acquires the DST in
     its first arc. A new jump reaching typed Grounding owns its own landing.
   7.15. **Branch from a physical jump within one Crossbar.** A retained
     compact jump or typed SRC-to-DST jump can supply a Moving branch point
     when its arrival is in the same Crossbar as its departure.
   7.16. **Admit Fanouts from earlier trunks.** An incremental admission with
     only new sinks and existing complete trunks still hands its Fanout queue
     to the Fanouts stage when Basic and Moving Trunks have no work.
     If a trunk loses continuity during Moving Trunks, recover its retained
     binding by physical driver before releasing the dependent Fanouts.

8. RouteMoving.cpp Moving Trunks backward fast trace
   8.1. moving_source_find_place_preemption: **Find a driver placement and Takeoff.** `moveUnfinishedTrunk()`
     calls `traceBackwardToTakeoff()` to start with local search and trace
     toward the old driver position. At a reached SRC, `Docking::tryDriver()`
     invokes the Moving placement probe. A cluster's dedicated input drivers
     are packed before the members that consume them. `routeOutTry()` checks
     the exact Takeoff for the triggering output through `fullSearch()` in the
     reached Crossbar, and verifies access for the other outputs.
     The first trace selects the packing. After the search unwinds, discard
     its fragments, install the packing, and start a new backward trace
     toward the fixed driver. Its bounded Takeoff search can connect the
     fixed output to the reached DST. If that search fails or finds a longer
     route than the placement search, try the original heading with the same
     fixed driver and fresh root budgets.
     Only the second phase supplies the trunk to lease. A driver that enters
     Moving already fixed runs one trace.
     If all driver-cluster slots already match the selected placement,
     replace only the requested branch and keep its completed siblings.
     For a new slot, check any occupied mandatory input JOINT against
     every route using it. A stationary sink can keep the lease when the
     moving cell's old input is removed.
     At the reached driver candidate, a proved first jump may preempt
     transit or a Const JOINT. The cut and repair follow items 5.1 and 9.2.
     Exhausting the backward trace returns a routing failure for the trunk.
   8.2. moving_source_fix_inputs: **Route other inputs after either move.** After the triggering route
     is established, `moveInputSources()` calls `routeConstantTasksImmediately()`
     for constants. Once `driverMoving()` or `sinkMoving()` returns an
     accepted placement, its caller reconnects the moved cell's inputs.
     `repairMovedConnection()` can reuse a completed same-source input
     LOCAL or close a recorded GAP. Different packing slots can share that
     LOCAL. If its owning route is removed, a surviving route takes the lease.
     If the input remains open,
     `reconnectPlacedConnection()` calls `routeNetTask()` at the current
     placements. If that attempt fails, `driverMoving()` searches for an
     upstream driver placement.
     If the input exhausts its positions, the enclosing search can try
     another placement and recheck its connections.
     While an enclosing repair owns a completed route, its driver stays placed.
     Reconnect a displaced output into that driver with the full placed probe.
     A nested trunk may use that Takeoff, and a nested input can Ground at the current placement.
     Published endpoint moves remain live during the next attempt. If the
     enclosing move also exhausts its positions, the failure identifies the
     unresolved upstream connection.
     The placed forward probe shares one expansion allowance across retained
     branches, driver Takeoff, and occupied Takeoff proofs. This applies when
     Moving destinations calls `moveInputSources()` for a relocated sink.
     In Moving Trunks, `reconnectPlacedConnection()` checks compact Grounding
     from a retained DST in the sink Crossbar before searching from the old tip.
     After the fixed-position driver probe fails, retained branches can
     supply other starts. With no retained branch, the backward search can
     find a Takeoff or move the driver. When Trunks Moving moves the sink, its displaced
     outputs follow the same Repair and fixed-placement order before
     `sinkMoving()` searches for a downstream placement. If that search
     exhausts, try the full placed output proof before rejecting the parent.
   8.3. moving_trunks_move_grounding_preemption: **Find Grounding before moving the driver.**
     `moveUnfinishedTrunk()` first checks the sink's current placement. If
     it cannot start backward there, `moveTrunkSink()` visits resource Tiles
     in a square spiral from the old sink Tile. The first packable position
     with usable Grounding is placed before the backward driver trace.
     The packing check includes live access for the sink's other inputs.
     Grounding uses the candidate's own Crossbar and may follow any free
     LOCAL and JOINT chain that reaches a physical ingress DST. Check the
     JOINT reservations of packed inputs driven by different signals.
     Moving the sink releases its old output tree. Reconnect the displaced
     bindings from the new Takeoff before accepting the placement. If an
     incident connection fails, continue the sink spiral from its original Tile.
     The sink spiral keeps strict packing clusters intact and skips
     relocation when the driver belongs to the sink's cluster.
     An occupied entry can be used after proving the exact Grounding and
     validating the cut through `preemptGroundingTerminal()`. Publish the
     trunk and finish affected routes in the requesting call.

9. Preemption calls

   9.1. preempt_sink: **Preempt the exact Grounding entry.**
     `routePlacedConnection()`, `extendPartialRoute()`, and
     `routeFanoutConnection()` call `traceFixedConnection()`. Its Grounding
     approach calls `dockGrounding()` or `dockIOB()` and keeps the complete
     path through the occupied sink entry if free search cannot finish.
     In Moving Trunks, `moveUnfinishedTrunk()` calls
     `visitTrunkGrounding()` to validate the entry and
     `traceBackwardToTakeoff()` to prove the trunk from it.
     The caller claims the path through `commitPreparedRouteWithPreemption()`
     and `preemptGroundingTerminal()`. The cut targets the entry's occupied
     DST and JOINTs.

     For transit, the endpoint call validates the affected route owners,
     calls `unrouteNetRoutesFromNodes()`, and records their bindings through
     `rememberCutRoute()`. After the requester owns its route,
     `BlockingRouteRepair::finish()` calls `repairCutRoute()` as in item 5.1.
     For Const, `preemptLocalConstBranch()` accepts a JOINT used by one load
     only after `proveConstCanUseOtherWay()` proves a same-Crossbar path from
     the original root to the same input LOCAL, clear of the requester and
     other loads. `BlockingRouteRepair::constRepair()` then reconnects that
     load in the requesting call. A failed proof rejects the cut. If the proved
     replacement becomes unavailable after the cut, release the whole Const net
     and put each load in the dedicated retry queue. At the next routing pass
     boundary, reconnect each load from its local root before resuming ordinary work.
   9.2. preempt_driver: **Preempt the driver's first jump.**
     `traceFixedConnection()` can obtain an occupied Takeoff from
     `dockGrounding()` and `materializeDockingBridge()`. In Moving Trunks,
     `traceBackwardToTakeoff()` reaches the landing DST, then
     `TraceRouteBackward::tryBlockedTakeoff()` calls the placement probe and
     `routeOutTry()` for that exact SRC. For a fixed driver,
     `TraceRouteBackward::tryFixedDriverDocking()` calls
     `dockTakeoffFromDriver()` to prove the first jump and join the traced
     suffix. The caller uses `commitPreparedRouteWithPreemption()` and
     `preemptTakeoff()` to claim the path. The cut can release the first SRC,
     its JOINTs, or the landing DST. Moving Trunks Takeoff can also release a
     privately used Const JOINT under the same proof and repair rule as item 9.1.
   9.3. preempt_fanout_branch: **Preempt a branch Takeoff.**
     `routeFanoutConnection()` calls `traceFixedConnection()` from an
     existing source-connected DST. The first jump from that DST is subject
     to `preemptTakeoff()` as in item 9.2. When the first jump lands on the
     sink's Grounding DST, Docking can prove that jump as a Takeoff cut if
     the input LOCAL and the rest of the Grounding path are free. The cut
     then checks the transit owners of the jump and its landing. For a new
     sink placement, `moveUnfinishedCell()` uses `visitTakeoffJumps()` to find a candidate
     jump. Its placement probe checks Grounding from the exact landing to the
     new input LOCAL before the cut. The same probe is used if the move starts
     from a mapped driver LOCAL. A branch keeps its existing branch point.
     When direct placement fails, the trace can continue through free jumps
     from an eligible Takeoff landing. It checks packing and Grounding at a
     later arrival before cutting the Takeoff. These attempts share the
     ordinary Moving trace allowance.
     The requester finishes its displaced routes through item 5.1.
   9.4. preempt_placed_moving_connection: **Preempt while connecting placed endpoints.**
     `routeNetTask()`, `routeFanoutConnection()`, and Moving output repair
     can call `traceMovingConnection()`. It records blocked Grounding
     entries reached by the trace or reported by Docking. After the free
     attempt fails it calls `preemptGroundingTerminal()` for the recorded
     entry and retraces the connection after a cut. Its Takeoff path calls
     `visitTakeoffJumps()`, proves the suffix from the exact landing with
     `TraceRouteForward::run()`, and uses `preemptTakeoff()` through
     `commitPreparedRouteWithPreemption()`. Give each eligible landing a
     short forward trace before using the remaining shared allowance for
     deeper continuations. Both paths finish through the
     blocking repair in item 5.1.
     After a destination scan exhausts and the placed forward proof fails,
     Moving destinations checks the same endpoints backward during both
     relocation selection and active task dispatch.
     Moving Trunks can prove an occupied Takeoff and Grounding together,
     then finish Repair without changing either placement.
     If the placed endpoints still fail, the scheduler can move an eligible
     driver while holding the sink. The moved driver becomes the focus and
     its displaced output bindings stay queued for routing.
10. Const routing inside the Crossbar
   10.1. **Competing local paths.** Search compact paths from the available
     constant roots before taking a longer detour. A JOINT on the detour may
     be the only connection between the opposite root and one of its loads.

11. Clock repair after Moving
   11.1. **Release the current admission's branches together.** When Moving
     dirties a protected clock tree, Clock repair releases each affected net's
     current branches as a batch. Frozen sinks keep their routes and shared
     leases. The Clock stage report includes cleanup and the dedicated search.


The routing searches use 3 shared algo primitives:

    1. fastSearch() FastSearch.cpp forward and backwards
    2. fullSearch() FullSearch.cpp forward and backwards
    3. localSearch() LocalSearch.cpp forward and backwards
    4. legacy routeNetTask() - similar to fastSearch() but can have more functions

#### Routing failures

1. A Basic or Fanouts trace failure is soft. Queue the failed connection for
   Moving Trunks or Moving destinations, respectively, and keep routing the
   current stage.
2. A trace failure in Moving Trunks or Moving destinations is hard. Report
   `routing failed`, write the full diagnostics and picture, and exit.
3. An exhausted GAP Repair requeues its work in the current stage. Fanouts
   and Moving Fanouts keep the trunk and sibling branches leased. Release the
   failed binding's private suffix up to its branching point. On a cut trunk,
   preserve its connected prefix. Moving Trunks releases and requeues the
   failed trunk and its loads. If a completed route survives on that physical
   output, Moving Trunks keeps it and requeues just the failed branch. Basic
   also restarts the source tree. The requester stays routed and Repair still
   processes the other cuts it caused.
   Moving Fanouts checks its Repair restart queue between routing attempts.
   Dispatch those retries before starting another ordinary placement attempt.

The root of each fast, full and LOCAL search gets one second of elapsed
time. Its recursive calls share that root's timer. Moving's recursive
placement and reconnection calls have no one-second timer of their own.
The stage deadline and watchdog still apply. An expired search returns
failure and logs its engine, active connection, and enclosing tasks with
their CPU times and expansion counters. An expired forward anchor or
backward Grounding ingress discards its proof. The next anchor or ingress
gets a fresh timer and expansion allowance while the stage remains open.
An enclosing operation, such as input Repair, can enforce its own total
work limit across those roots.

#### Loop prevention

Fast tracing, Docking and Repair allow three entrances into a Tile on the current
path. Arcs inside the Crossbar belong to one entrance. A fourth entrance rejects
that branch. Each recursive call releases its entrance count on return so other
branches can use the Tile.

The Tile stores the active count and the last net pointer for constant-time
checks. A nested call for another net starts its own count and restores the
enclosing call's count on return. A Docking join shares the entrance at the
exact trace anchor.
Exact GAP Repair counts visits in the connected prefix and private tail with
the new bridge. The retained boundaries share their visits with the bridge.
If the retained route has already used all three visits to the sink-side Tile,
Repair skips the bridge search. In Moving Fanouts it can widen the GAP past
the last prefix entrance to that Tile and retry with one visit available.
Other bindings keep any leases they still need from the shortened prefix.
When Moving Fanouts exhausts the paths from the driver-side DST or a transit
LOCAL, reopen the preceding retained fragment and retry. A transit LOCAL can
reopen to the DST that feeds it in the same Tile. Each retry searches from an
earlier point while the stored prefix stays leased. Stop at the driver output
pin, cancellation or the state budget. The default GAP search allowance is
262,144 states per search. Shorten the prefix when a bridge succeeds.
If a retained visit exceeds the Tile-visit limit, Moving Fanouts first tries
an earlier prefix entrance. If the excess is in the tail and no prefix visit
can be removed, Repair widens the GAP through the first complete visit to
that Tile in the tail. The next search joins at the outgoing SRC of a later
Tile or at the retained sink LOCAL.
If the retained sink-side SRC is still unreachable, Moving Fanouts can release
the first JUMP of the disconnected tail and retry once. It steps back one JUMP
from the stored driver's boundary. If that DST cannot be used, the existing driver
boundary search continues to the first usable DST or LOCAL. The driver prefix
stays leased throughout the search. Siblings keep their leases after the bridge succeeds.
This retry requires a JUMP on each side of the stored GAP. It is also available
when a previous driver-side search reaches a start with no verified owner.

Backward Docking keeps two masks on the stack of the first active entrance
to each Tile. SRCs and DSTs share one bank, and the typed bridge walk tracks
LOCALs and JOINTs in the other. Later entrances share those masks.
Returning from a branch clears its marks so another branch can use the nodes.

#### Moving primitives and routing reuse

Moving placement searches return the triggering route and the affected
connections to the caller. The caller finishes Repair and fixed-placement
routing before recursively moving an upstream driver for an input or a
downstream sink for an output. Trunk sink moves and Fanout moves reconnect
their displaced outputs. The outer task finishes these connections before
returning success or routing failure.

Repair may reuse a nearby route of the same signal.

### Tracing (angle-guided) and routing (full search)

**Angle-guided tracing (direction-driven routing):** try the target direction first, then nearby angles to go around obstacles; prefer short hops at the same angle.
Select each next hop with precomputed array ordering, numeric masks and first-set-bit operations. Forward tracing ranks direct exits and exits through one free LOCAL or JOINT together by their encoded SRC offsets. For a given SRC, try the direct path before eligible bridges to that SRC. Its original node ID resolves the physical jump through `dst_by_src`.

**Local search:** `localSearch()` connects a mapped LOCAL to an SRC for output
Takeoff or a DST to a mapped input LOCAL. It can use direct arcs or up to two
JOINTs in the same Crossbar. Reverse tracing uses `localSearchEntries()` to
enumerate the ingress DSTs. The caller selects and leases the resulting path.

**Recursive hop iteration:** each angle-guided frame represents one Tile/CB hop and keeps its next untried choice in local variables. After a child fails, resume that cursor rather than restarting explored paths.
Forward and backward traces cap the depth of one branch at 512 frames. The
forward trace checks Grounding on the final frame before applying the limit.
When a fixed-position trace exhausts a bounded subtree, keep its root frame
and continue from the next physical landing while the root search has time.
Use direct `dst_src`, `local_src` and `joint_src` masks with `connected & ~(occupied | deadends)` for transit; retain the destination/eligible Moving endpoint exceptions described below.
Each LOCAL or JOINT cursor step pops one available bit and takes that node's direct exit mask. A fast transit path uses at most one bridge. Forward transit recurses after a resolved SRC-to-DST jump. When either trace exhausts its fast choices, the parent resumes its cursor. Backward tracing uses inverse masks and the direction from destination toward source.
Angle-guided tracing can enter a Tile twice through distinct resources. It
ranks each available hop by angle regardless of whether the hop gets closer.
Runtime vector enumeration belongs to `FullSearch`, used by Docking and RouteRepair. Docking can enumerate longer internal chains within the bounded Takeoff or Grounding search window. Database loading and its stored vectors are separate and unchanged.

**Full search (combinatorial routing):** explore usable alternatives within explicit limits instead of primarily following the target angle.
For ordinary routes and Moving, limit full search to bounded Grounding and
Takeoff helpers and nearby GAP repair. Clock and local Const routing have
their own combinatorial engines. Docking uses the angle-guided prefix's active
visit counts when it searches a continuation from that prefix.
Fixed-endpoint Fanout branches try Grounding when they reach the target window.
Grounding probes share one expansion allowance across the candidate branch
points in a Fanout attempt. The scheduled Fanouts stage tries up to 64
branch and target pairs per attempt before deferral to Moving destinations.
A Moving connection with fixed endpoints shares the
same allowance across its Grounding probes and can still finish by a direct
terminal connection after that allowance runs out. A recursive input with a
protected driver and a displaced output with a protected sink use the bounded
placed forward allowance so the parent can try another placement. A protected
Fanout reserves part of that allowance for the driver Takeoff. Moving can
skip deeper retained branch searches
after exhausting the sink's reverse component with no path to a branch.
The component includes eligible occupied compact Grounding entries.
The angle-guided trace
bounds each candidate path using the same hop limit as fixed-endpoint Basic
routing.

`fastSearch()` in `FastSearch.cpp` selects angle-ordered SRCs and DSTs from loaded masks, including exits available through a single LOCAL or JOINT. `fullSearch()` in `FullSearch.cpp` visits numeric alternatives in order within the engine's bounded window. Each engine owns its recursive path and leases. Basic starts, retained continuations and Fanout branches all enter `TraceRouteForward`. Moving destinations and Moving Trunks use the corresponding trace direction with distinct counters. Repair advances forward in both its fast and full modes. A reverse Docking probe called by repair counts as Docking work.

`ROUT_SEARCH_STATS` reports expanded search states for fast backward and forward traces, sink-originated and driver-originated Docking, fast and full forward repair, and Moving destination and source traces. Repair counts each expansion in the mode selected at that point, so one repair can contribute to both counters. Stage-end reports give stage and process totals. With `SCALEPNR_DEBUG_LEVEL=1` or higher, reports also appear every five seconds during routing, including during a blocking search. `interval` counts expansions since the previous report or stage start, and `interval_s` gives the elapsed time.

**Moving.** Moving Trunks finds Grounding at the original or a nearby sink,
then traces backward to a routable driver placement. Moving Destinations
traces forward to a routable Fanout sink placement.
Select a legal cell packing position along the trace before trying its other inputs; do not run broad input/output routability searches to approve a position.
Then recursively route or move the input drivers. If an input fails, try another parent position; retain successful nested moves and recheck affected connections.

**Deadends:** each Tile has persistent, symmetric `CBState::src_deadend` and `CBState::dst_deadend` masks, separate from occupancy.
Only `TraceRouteForward` writes SRC marks; only `TraceRouteBackward` writes DST marks. A mark requires every eligible SRC in each next Tile, or every eligible DST in each predecessor Tile for reverse tracing, to be persistently marked already. An empty eligible mask also qualifies. Occupancy blocks a hop during the current search, but leases can be released when a recursive branch returns or by later preemption; occupancy alone cannot prove a deadend that must never be rolled back.
Forward tracing, driver-originated Docking and repair filter SRC deadends. Searches from the sink, including Docking Grounding, filter DST deadends.
Reverse Grounding also filters `CBState::joint_dst_deadend`. A JOINT can
be marked when a completed search finds zero DSTs behind it. Its predecessor
check counts occupied resources and reservations belonging to other inputs.
It allows the requesting input's own JOINT reservation and leases held by
earlier hops on the current path. An unavailable root JOINT leaves its
predecessors unclassified, so the search does not write a mark. The mask
persists through lease restoration and Moving. An interrupted search leaves
the JOINT unmarked. An exact compact Grounding entry proves its own path
from the physical DST with the live leases checked at the current attempt.

Crossbar connectivity, occupancy and deadend masks use one `CBNodeState`
type. The owning table or Tile field identifies the node role.

Typed Grounding keeps active-path membership in two independent node masks
per visited Tile. LOCALs precede JOINTs in one numbering, and DSTs precede SRCs
in the other. `CBType::size` selects 256 bits or 1024 bits per mask.
`fastSearch()`, `localSearch()`, and `fullSearch()` use the same selected
bank width when iterating typed candidates. In the 256-bit case, the
in-bank ID is a one-byte `CBNode`. Each Crossbar stores jump geometry by
DST/SRC bank number for angle ranking. The searches translate candidate numbers
from device topology into dense search IDs and translate selected nodes back
for lease checks and saved routes. Fast tracing preserves angle order, and
the numeric searches visit each node type in numeric order. Recursive calls
clear the active-path bit when they return so sibling paths can use the same
node.
A marked jump may be used when its next Tile is the destination routing CB and the connection finishes there without another jump. A resource Tile and its mapped CB refer to that same destination.
Source and Destination moving keep a free next hop for transit even when its Tile cannot host the cell; extend the prefix/suffix without a placement attempt there. Skip an occupied or deadend exit when its next-hop Tile cannot host the cell. An eligible next-hop Tile permits an endpoint attempt, subject to normal ownership and preemption checks. Reverse Moving applies the same rule to DST exits.
Completed-path validation checks ownership and reservations without rechecking deadends. Lease restoration, unrouting, and preemption dont remove deadend masks.

**Packing cluster:** cells that must stay together because of dedicated connectivity. A proposed position must satisfy resource, connectivity and shared-control rules.
`routeOutTry()` checks local output takeoff availability, not complete routes to downstream cells.

### Fabric and connectivity

**Tile / mesh / CB:** a Tile is a grid location with resources and associated crossbar routing; the mesh is their grid. A crossbar (CB) connects routing tracks and local resources.
Resource positions and routing-node positions are different identities; a cell pin maps to a local routing node.

**LOCAL, JOINT, SRC, DST:** LOCAL connects to local resources or a loaded local relay; JOINT is an internal connecting node; SRC leaves a crossbar; DST receives a jump.
SRC/DST describe fabric roles, not the logical driver and sink. A terminal input LOCAL must not be treated as a jump.

**Masks and jumps:** bitmask tables describe legal typed connections inside a CB, directly or through joints/locals.
After selecting a SRC, `dst_by_src` resolves its numeric destination and grid displacement; the reverse incoming index lets backward tracing find its predecessors.
Numeric jump IDs encode a nominal Tile offset and a lane. The name parser uses the technology map's representative offsets. Resolved jumps can span extra grid columns or rows and can exceed the encoded range. The synthetic routing puzzle packs its physical mesh offsets directly into the IDs.

**Crossbar loading and type classification:** read database connectivity, compare configurations and group equal ones into shared `CBType` objects rather than copying a configuration into every Tile.
Different numeric connectivity needs a different type/subtype; equal immutable tables and annotations can still share storage. Each Tile keeps its own mutable `CBState` occupancy and deadends.

**Node names:** annotations for pin associations, diagnostics and export, not strings to search during crossbar routing.
Numeric masks and resolved transitions determine whether a connection exists.

**Sparse routing Tile:** a location with a poorly connected crossbar neighborhood. Packing limits each resource type there to `SPARSE_ROUTING_TILE_LOAD_MAX`, normally 50%.

**Direct resource route:** a dedicated or local pin connection that does not require an ordinary crossbar jump; its endpoint identity still belongs in the route.
**Physical fork:** an extra tap on a fixed inter-Tile wire, distinct from a logical fanout; this model intentionally omits additional physical taps.

### Routes and ownership

**Driver / sink / binding:** the driver is an output pin; the sink is an input pin. A physical binding identifies those endpoints and their particular routed connection, even when logical net names are aliases.
Routes are stored driver-to-sink, including routes discovered by backward tracing.

**Trunk / fanout / sibling:** the trunk is the first routed connection from a driver; a fanout adds another sink; siblings share that driver and existing tree.
**Anchor:** the first Tile whose CB path the search must build. Forward search selects the Tile's SRC and backward search selects its DST. A neighboring retained route supplies the physical connection at the boundary.
**Branch point:** a connection on an existing route tree from which a new branch can start.

**Prefix / suffix / fragment:** a prefix is the source-connected beginning; a suffix is the continuation toward a sink; a fragment records part of the physical route and its node usage.
**GAP / island:** a GAP records missing connectivity after a cut without owning resources; an island is retained routing beyond that gap.

**Lease / owner / commit:** a lease reserves a numeric resource for a route owner; committing records accepted routing and its ownership.
Shared routes may have several dependent owners. Speculative paths must not leave live occupation, and a busy bit must have a real owner.

**Unrouting:** remove whole CB visits of the selected route or private branch. An adjacent Tile keeps its complete CB path. Its jump can describe the next landing without leasing the unrouted Tile's node. Surviving wires keep their leases and persistent deadends stay marked.
Moving a driver invalidates its output trees; moving a sink invalidates its private input suffixes, not unrelated trunks or siblings.

### Endpoints, docking and preemption

**Takeoff:** leave a driver LOCAL, or extend an existing source-connected branch point, into routing fabric.
**Grounding:** connect an arriving route to the sink's mapped input LOCAL. Reaching the Tile alone is not completion.

**Docking:** find a connection between a source-side anchor and the mapped sink with bounded recursive exploration.
Full Grounding uses a radius-eight square after the five-Tile handoff, including for I/O. Each recursive call holds one active hop and returns to its caller for the next candidate.

**Transit / preemption:** transit passes through fabric without using that segment as its protected start or finish. Only Takeoff and Grounding may preempt eligible foreign transit.
Try free alternatives first. Protect Takeoff, Grounding and the current source tree, and check all dependent owners before cutting. The requesting connection routes and takes ownership of its nodes first. Its routing call then attempts Repair for each cut binding before returning. A Repair that needs its own preemption follows the same order and protects the active requesters. An exhausted Repair follows the stage-specific release and retry rules in item 5.1.

**Takeoff preemption:** verify the path to the mapped sink input before cutting the exact occupied resources of the first jump. The first jump starts at a driver LOCAL or a live, source-connected Fanout branch DST. It can use its departure SRC and JOINTs and the DST where that jump lands.

**Grounding preemption:** verify the free approach to the sink and its exact connection to the mapped input LOCAL. Only the final DST and JOINTs in the sink CB can require a cut. The rest of the path must use free or legitimately shared resources even inside the Docking window.

**Repair:** `RouteRepair.h/.cpp` routes partially routed nets from a source-connected anchor to the nearest retained routed fragment, preserving unaffected prefixes and islands. If those boundaries cannot connect, repair may start earlier in the connected source tree and finish later along the retained suffix or at the sink.
`RouteRepair` supplies the GAP boundaries and ownership checks to the shared search engines. The parent search call keeps its next exit in a local cursor while the child searches from the next Tile's DST.
Use angle-driven `fastSearch()` until the remaining square distance is five Tiles or less. From that point, `fullSearch()` or Docking can visit Tiles within eight of its target. Square distance is `max(abs(dx), abs(dy))`. Docking and RoutePreemption may call the repair API. The shared-prefix ownership check reports conflicting source trees without cutting them. The ordinary scheduler receives bindings released under item 5.1.

`Wire.cpp` contains route-vector operations. Ownership, lease release, cut
validation and blocking repair of cut bindings belong in `RoutePreemption.cpp`.
Partial-route completion, repair search, and repair diagnostics belong in
`RouteRepair.cpp`. `FullSearch.cpp` supplies numeric enumeration and
`FastSearch.cpp` supplies angle-ranked selection.

### Work and failure

**Run / stage / pass / task:** a run admits part of the design; stages execute in the order above; passes belong inside a stage; a task must complete one physical connection.
Recursive work can complete queued tasks, so dispatch checks live completion rather than trusting an old queue entry.

**Routing failures.** A soft failure sends only the failed Basic trunk or Fanout
suffix to its designated Moving stage. The current stage keeps trying its other
tasks until each one completes or is queued for Moving. A stage deadline or
watchdog cancellation sends the remaining work to the same queue. Terminal
failures in Clock, Const and Moving are hard failures.
A cancelled Moving placement returns to the stage scheduler for its deadline
or watchdog report.
Rejected choices inside a still-active task are not task failures. Failure
reports preserve live state and show the failed path and node ownership.
`routing_failure1.png` centers on the placed driver and `routing_failure2.png`
centers on the placed sink. An unplaced endpoint has no image.
`routing_failure3.png` centers on the failure location. Each view highlights
the failed net and `routing_failure.txt` records the image centers.

The global execution contract is [run-based PnR](pnr.md). Routing must
finish the current admitted part before the next run. Earlier runs' placements
remain fixed during placing, but Moving may relocate their logic
cells in both forward destination tracing and backward source tracing. This
includes cells marked `outline.fixed` and `pnr_completed`; physical I/O sites
remain constrained. Moving selects a packable location along angle-guided
tracing, then routes the moved cell's inputs by recursively moving their
sources. It does not prove input routability with a separate broad search
before selecting the location.
A committed move clears `pnr_completed` and updates the placement target.
A reopened cell retains its outline freeze and stays eligible for later Moving
requests until the run repairs its ordinary and protected clock routes.
Earlier routes retain their ownership by default, but
`pnr_preserved` does not forbid validated transit preemption and repair by a
later run. New fanouts may extend those trees. Infrastructure and endpoint
protections still apply, and every affected connection must be complete
before the current run succeeds.

Numeric crossbar masks and resolved numeric jumps define legal connectivity.
Node names and connection names annotate diagnostics and exported fragments;
missing textual connection annotations must not veto a valid numeric transit.
`fpga.numeric_transit_annotations` exercises named resources without textual
connection records across three physical jumps, beyond immediate grounding.

## Diagnostic Log Retention

When `SCALEPNR_PROFILE_TASK_NET` selects a connection, its brief connection
phase records also go directly to stdout so later history eviction cannot
erase its expansion and accepted-fragment counts.

For a slow individual task, set `SCALEPNR_PROFILE_TASK_NET` to its name or a
distinctive substring. `TASK_TIME_BEGIN` / `TASK_TIME_END` records cover that
task and its nested input routing, with parent IDs, inclusive/exclusive times,
candidate coordinates, anchor, cache result and search counters. These emit
one pair per operation, not one record per expanded node. Candidate rejection
records describe the failed input without enabling full tile-state tracing.
`fpga.task_timing` checks selection, nested attribution, scope restoration and
constant record count for a large simulated search.

## Main routing method

**99% of routing should be done using angle-priority route tracing with recursive calls each containing iterator++

**During angle-priority tracing iterating next hop should be selected by simple mask AND-XOR, no cycles !!!

**All routing tracing must iterate candidate nodes recursively through the
space of possible routes.** This applies to every routing stage, direction,
helper, bounded Docking search and Moving trace. Each recursion frame retains its
current node and next candidate. Descending explores that candidate's
continuations; returning resumes the parent's next candidate rather than
restarting its already explored alternatives.

Optimizations, filtering, direction guidance, caches and hints may accelerate
this traversal, but must preserve its depth-wise node iteration and general
search algorithm. Do not replace it with repeated searches from the roots at
increasing depth, or repeatedly reconstruct and re-expand explored prefixes
to emulate another traversal order. A suspended search must retain the
continuation needed to resume its node iteration. Memory or performance
optimizations must not silently change this contract.

Source and Destination Moving use direction-driven traces, not broad route
searches. Their recursion over input cells is a dependency traversal: each
nested call tries a new placement and tries to route that cell's inputs. Only bounded
grounding/takeoff helpers perform combinatorial wire search. They retain their
own search limits; those limits are not input-proof budgets for Moving.

Repair after preemption follows the same direction-driven rule: select numeric
exits with the ordinary angle priority and prefer short hops at the same angle.
Retaining a GAP or a downstream island does not authorize a separate FIFO,
bidirectional flood or cost-ranked whole-fabric engine. Only the bounded
Grounding/Takeoff part of a repair may use combinatorial search. Preserve the
typed connections and retained owners while changing traversal order.

Direction-led tracing follows the loaded typed connectivity inside a crossbar.
Forward transit can use a free `DST -> LOCAL -> SRC` relay. Bounded Docking
can use longer LOCAL chains and resolved cross-Tile LOCAL links. Moving's
current-placement completion accepts only the task's mapped input pin and
retains source-connected prefix ownership until the suffix is complete.

**Report an unfinished connection as soon as its search ends.**
Basic defers failed trunks to Moving Trunks. Fanouts defers failed suffixes
to Moving destinations. Keep the connection's retained route and leases
and continue dispatching the stage's other tasks. Enter the following
Moving stage once the active queue is empty. Moving Trunks keeps suffixes
parked until every trunk completes. A deadline or watchdog cancellation
ends dispatch and adds the remaining active work to the same handoff.

Moving and Const terminate when their own connection fails. Rejected
candidates inside the search remain part of the current connection attempt.
A terminal stage failure stays latched until the scheduler changes stages
or starts a new run. Item 5.1 defines which bindings an exhausted Repair releases in each stage.

## Routing failure

**Report failures without losing unfinished work.** Record a soft event
for each deferred trunk or suffix. Capture each stage's first event with
the live Tile state, ownership audit, backward report and failed-net PNG.
Stage-wide cancellation records the active connection and enclosing task CPU
times in the failure history. Hard failures capture the failed connection.
The history also records the rejection that exhausted a Moving destination's placement search.
Deferral does not count as a routed connection.

Exhausted traces in Moving Trunks (Basic moving), Moving destinations
(Fanouts moving), Clock, and Const write diagnostics before exiting or throwing
for the incremental-run caller. Exhausted GAP Repair in Moving releases the
affected route and requeues it in the same stage. Moving deadlines and invalid
task data remain hard errors.
Partial growth, a leased takeoff, a changed placement, and a `retryable` flag
are not successful task completion.

Moving gives each unfinished input one complete-only attempt at the current placement
before trying a source move. Each deficient Moving progress window reports the
active connection, enclosing tasks and engine counters while the search is
still active. A stage may recover from the stall and reach its deadline between
tasks, when the earlier search stack is no longer available.
A drained queue starts a fresh observation window when the same stage receives
more tasks from Repair or relocation. The stage deadline continues to apply.
Moving Fanouts samples distinct unfinished bindings across the stage queues.
Connections completed during recursive routing count as progress before the
scheduler removes their queue entries.
Fixed-endpoint Moving forward traces must poll the stage deadline during transit, including after their Grounding allowance is exhausted. Stop all remaining anchors on stage cancellation so diagnostics identify the active connection.
Forward placement traces also poll during Crossbar transit, including on paths that never reach a Tile eligible for a placement probe.
The stage scheduler reports deadline or watchdog cancellation, including when it interrupts recursive input or output routing after a placement has been published.
Report the active output connection and its enclosing Moving request when the
deadline interrupts a fixed-endpoint trace of a relocated cell's cut output.
Automatic congestion tracing starts within the 100 ms window before the deadline. Once the deadline has passed, the scheduler records the active connection stack and cancels the search.
The deadline trace captures the placement Tiles and their mapped Takeoff and
Grounding Crossbars even if the active search remains far from either endpoint.

Each diagnostic attempt includes the synchronous repairs of its cut bindings.
The cutoff report identifies the active cut binding while Repair searches its retained GAP.
Charge that attempt after the requester and those repairs leave the stack.
On exhaustion, apply the release and retry policy of the active routing stage.
Warn when a stored path exceeds 500 fragments.

Search alternatives, backtracking, Docking, and candidate placement previews
are internal to that task. A rejected candidate need not abort the search, but
a failed Moving task must not be deferred to an imaginary later routing
stage. Unsuccessful speculative suffixes must not be committed as
live routing congestion. Takeoffs and the current task's own source tree remain
protected. When a proven Takeoff or Grounding needs a shared transit node,
the cut must account for all dependent paths. Scheduling
not-yet-attempted tasks and repairing preempted victims must preserve every
unfinished task. Soft reports do not unroute anything or mutate ownership.
Basic/Fanouts deadline and watchdog cancellation end their current pass and
permit routing handoff; Moving deadlines remain fatal. The report includes
`failure_mode=soft|hard`. A run still succeeds only when all admitted work
is complete. This policy supersedes the former all-stages fail-fast rule.

Hard failures stop both Moving stages, Const and the incident routing
run inside Moving.


## Shared Crossbar Data

Crossbar configurations read from the device database are compared and grouped
into types. Tiles with the same configuration reference the same type instead
of storing a separate copy of the crossbar configuration for every Tile.
Differences in numeric connectivity, including resolved jump destinations,
require distinct types or subtypes.

Distinct crossbar subtypes keep distinct numeric routing mappings, but share
equal immutable bitmask tables, resolved transitions, and name/connection
annotation containers. Subtype copies initially share these containers.
Database preparation detaches only a container being modified, then interns
equal results using insertion-order-independent content hashes and full
equality checks. Hash collisions never merge different tables. The temporary
interning index holds weak references and is destroyed after preparation;
crossbar types own the shared data for as long as they need it.

Routing uses read-only `get()` lookups on these tables, including missing-node
lookups, without allocating entries or detaching shared storage. No hashing,
text matching, or table interning is added to routing searches. Dynamic leases
and deadend masks remain independent in each tile's `CBState`.

During device loading, a wire with both SRC and DST roles can appear as a
same-Crossbar continuation. Once physical jump arrivals and departures are
resolved, the loader represents a wire used solely inside that Crossbar as
one JOINT. It moves the programmable connections and their annotations to the
JOINT. A Tile with a real jump on that wire keeps the jump roles, so its
Crossbar subtype can differ from another Tile with the same base type.

## Sparse Routing Neighborhoods And Placement

Database loading builds a numeric crossbar-presence map after assigning the
physical crossbar owners and resolving their subtypes. For this capacity map,
a switchbox must offer at least two distinct outgoing SRCs from one incoming
DST, taking the union of direct exits and exits reachable through joints.
One-to-one transit bridges and local-only fabrics do not count as neighboring
switching capacity. Their routing connections remain available; this rule
only controls packing quotas. Multiple paths to the same SRC count once.
An attached resource view of a crossbar does not count a second time.

`fpga.sparse_bridge_capacity` uses neutral node names to check absent neighbors,
14-lane one-to-one bridges, and branching switchboxes in mirrored layouts.
It checks sparse flags, preview rollback, and actual packing admission: adding
a bridge must preserve the 50% quota, while a switchbox can restore full capacity.

A physical crossbar is **sparse** when `(top absent OR bottom absent) AND
(left absent OR right absent)`, using immediately adjacent mesh coordinates.
The horizontal condition means that **both neighbors are not present**, not
that both must be absent. Outside-device neighbors count as absent. Missing
only one horizontal crossbar is normal for layouts with a resource column
beside the switchbox; it is not sufficient to classify the crossbar as sparse
without also missing a vertical neighbor. `Tile::sparse` is
then copied to the resource tiles sharing that crossbar, including resources
attached on its left or right. The flags are derived from the device database,
not route occupancy, tile names, or design-file annotations.

`fpga::SPARSE_ROUTING_TILE_LOAD_MAX` in `Tile.h` sets the maximum per-resource
occupancy percentage, initially **50**. Each sparse tile may occupy at most
`floor(number_of_positions * SPARSE_ROUTING_TILE_LOAD_MAX / 100)` positions
of each element type independently. Thus eight positions allow four occupied
positions, sixteen allow eight, two allow one, and a singleton allows none.
This is an occupancy quota, not a removal of position bits: any lane remains
eligible if packing connectivity permits it. A full LUT also consumes its
paired secondary LUT resource quota.

The same limit applies to placement, exact-position packing, temporary packing
previews, generated passthrough cells, and routing-time moves. Pre-smear,
predicted-capacity and sorting estimates use the reduced capacities too.
Unassigning a cell or rolling back a preview frees its quota immediately.
Existing placement caches must be regenerated to evaluate this policy; simply
loading old placements does not repack them into the new limits.

`fpga.packing` tests all sixteen cardinal-neighbor combinations, physical
crossbar versus attached-resource identity, device edges, map regeneration,
independent quotas for every modeled element type, high-numbered positions,
exact/ordinary/preview packing, preview rollback, unassignment, singleton
rounding, and paired LUT resource consumption. Tests use synthetic topology
and neutral resource names, without a vendor database.

## Top-Level Routing Requirements

The following rules are the primary routing contract. They are requirements,
not implementation suggestions, and the detailed rules later in this document
must preserve them. Routing has exactly six ordered stages: Clock, Const,
Basic, Moving Trunks, Fanouts, and Moving destinations. Each stage owns
multiple bounded passes; a pass is work inside a stage and is not a stage
itself. Clock and Const are mandatory exceptional stages. They complete their
own route classes before ordinary routing starts and never classify their nets
as trunks or fanouts. The Basic stage is called Generic routing in the current
implementation and in the detailed sections below.

### 1. Clock Routing

Clock routing is a combinatorial tree search and runs first. It routes every
declared clock through
database-identified dedicated resources and must finish with zero unresolved
clock sinks. Completed clock trees are protected leases visible to every later
stage. Clock tasks never enter the ordinary trunk, fanout, or movement queues.

### 2. Const Routing

Const routing is a combinatorial tile-local search and runs second. It routes
every load of VCC, GND, and equivalent
database-declared constant sources from the independent constant root in the
load's route crossbar. Every sink is a separate physical route root even when
the logical signal is shared. Packed Const inputs reserve JOINTs common to all
paths from their local roots, including before their leases are installed.
Const routing must finish with zero unresolved
loads. Its protected routes never enter the ordinary trunk, fanout, or movement
queues.

### 3. Basic Routing

Basic routing is direction-driven with immediate combinatorial Docking attempts. It
performs an initial, brief allocation of routing resources for
every net. For a multi-fanout net, it must select and route only one initial
trunk to completion; the not-yet-attempted sink branches are deferred to Fanout
routing. A failed trunk trace queues that connection for Moving Trunks while
Basic continues with the remaining trunks.

Every forward routing search reads `CBState::src_deadend`; every reverse
search reads `CBState::dst_deadend`. Docking and repair use the same directional
checks as the traces. Only `TraceRouteForward` and `TraceRouteBackward` write
their respective masks, after the next Tile's entire directional exit mask
is occupied or deadend. A failed individual choice, cancellation, or budget
limit cannot substitute for that condition. A direct destination landing is
exempt because it does not require another jump. Both masks survive unrouting.
Moving may traverse a free hop whose Tile cannot host the cell, without a
placement probe there. An occupied or marked hop is considered only when its
next Tile permits the endpoint placement; occupancy still requires valid
ownership reuse or preemption. Reverse Moving applies this rule to DST marks.

Grounding is the final search step for a Basic route. A forward trace can call
Docking when its anchor is within five Tiles of the sink. Docking searches
backward within eight Tiles of the sink toward that exact anchor. It
filters DST deadend marks and can finish at the anchor without another jump.

If the destination is already within five Tiles of the source (the existing
Docking metric, `max(abs(dx), abs(dy)) <= 5`), try Grounding before ordinary
forward routing. Its backward search starts at the destination input LOCAL
and may finish at the exact source output LOCAL, including its Takeoff and
any intervening JOINTs. LOCAL and DST identifiers are separate namespaces.
Match direct attachments and attachments through one relay against the exact
anchor before descending into longer paths. This keeps a dense Crossbar from
hiding a short completion behind deeper alternatives. The same reverse search
can follow a resolved incoming wire from outside the square, within its
reverse hop limit.
A successful short-route Grounding skips ordinary forward routing; a failed attempt
leaves leases unchanged and allows the normal forward search to continue.

Grounding and Takeoff may preempt foreign transit on the exact endpoint
paths defined above. A cut removes
whole CB visits and preserves any valid prefix or island. After the requesting
connection holds its leases, attempt Repair on each affected binding before
the request returns. If Repair exhausts its search, release the victim's
whole source tree and queue one fresh attempt in the same stage. An unfinished
requesting connection after a cut ends the stage.

Basic throughput must be measured separately from device loading and later
stages. `SCALEPNR_ROUTE_PROFILE=1` with `SCALEPNR_ROUTE_PASS_DETAIL=1` prints
per-pass timings. `priority_ms` measures numeric priority-list construction and
lookup; `conflict_ms` measures takeoff victim lookup. Both are included in
`bf_loop_ms`, so these counters must not be added as independent costs.
`SCALEPNR_DEBUG_STOP_BASIC_PASS` and `SCALEPNR_DEBUG_BASIC_COMPACT=1` allow a
bounded, reproducible comparison from the same saved placement.

Passthrough net appends extend the numeric designator index instead of rebuilding
it over the entire module. The index stores offsets and resets at each routing
transaction. Priority construction skips empty fallback masks and uses single-bit
access without changing angle/length/lane order. Takeoff preemption first checks
the exact tile/SRC fragment, then applies source-tree protection to its owner;
unrelated tile routes need no source-identity lookup. These optimizations do not
change routing priorities, search limits, or victim selection.

### 4. Moving Trunks

**Engine: sink placement followed by angle-guided backward tracing and
recursive driver and input routing.** It reads and writes the DST deadend mask through `TraceRouteBackward`. The stage works on
unfinished trunks and must finish with zero unfinished trunks before Fanouts
starts.

1. Select one unfinished physical source-port-to-sink connection. If its live
   binding is already complete, skip it without changing placement or leases.
   After moving a driver or its cluster, keep pending trunks for other outputs,
   including those that have no route binding yet.
2. Check Grounding at the old sink position. If there is no legal reverse
   ingress there, check nearby sink positions in square spiral order. Move to
   the first position with a legal packing and Grounding entry.
   Trace backward from the mapped input through the numeric incoming index. Prioritize the angle toward the old source, then shorter hops within
   the same direction. Use existing numeric mappings, not wire-name lookups.
   A rejected packing location does not reject the routing node: continue
   tracing from it. Direction-driven tracing does not prohibit revisiting a
   Tile through another routing node. A `Docking` object supplies the driver
   placement probe, stop check, and optional state view to this backward trace.
   Intra-crossbar transit may use a free `DST -> LOCAL -> SRC` relay or one
   JOINT bridge. Preserve the LOCAL's typed arcs;
   a relay is not a cell input. Pin leases and packing reservations still
   forbid using that LOCAL as transit.
   Start at the mapped input LOCAL, not only its compact DST terminal table.
   Preserve longer JOINT chains and resolved cross-tile LOCAL connections as
   typed numeric edges. An omitted compact terminal entry is not evidence
   that the pin has no free ingress. Temporary tracing leases are restored
   on success, failure, and cancellation before any real move is committed.
   Test free Takeoff first at each reached driver candidate. Use item 1.4
   for an occupied first jump and check the exact route to the selected Grounding.
   A completed output at an unchanged placement keeps its existing Takeoff.
   A new placement must show that each connected output can reach the fabric.
   Preemption validates eligible transit owners and any same-Tile Const
   bypass before releasing nodes. Repair each displaced binding after the
   selected trunk takes ownership.
   A failed child resumes its parent's next incoming source or local transit
   choice. Each frame retains its direction, source and node cursors; returning
   to a parent must not repeat its earlier placement probes. Keep all blocked
   arrivals encountered during free tracing, because a protected first owner
   must not hide another eligible transit edge.
3. At a reached crossbar, test legal resource positions for the source's strict
   packing cluster. Packing includes connectivity and shared control-pin
   compatibility. `routeOutTry()` checks local takeoff availability for the
   connected outputs, including the selected trunk's exact SRC. It must not
   launch an input-route proof or a chip-wide output search.
4. Select the placement attempt before routing its other inputs. Retire routes
   whose endpoints change: moving a physical driver invalidates its source
   trees; moving an input invalidates its private suffix, preserving shared
   trunks and surviving branches. Move the cluster and commit the prepared
   trunk in source-to-sink order. Queue former sinks of the same driver port
   for Fanouts from the new trunk. Repair any transit cuts made for the
   selected Takeoff or Grounding before the requesting move returns.
5. Reconstruct every live ordinary input, including inputs without a stored
   route binding. `moveInputSources()` first skips completed bindings and can
   try normal angle-guided routing at the existing source location. When an
   enclosing move holds the input's driver in place, also try the fixed
   Moving connection from its mapped output LOCAL before tracing backward.
   For each remaining input it calls the same `moveUnfinishedTrunk()` method,
   which may move that driver and recursively process its own inputs.
6. Return success only after all of the moved cluster's inputs are complete.
   Recheck earlier inputs after a nested move because it may invalidate another
   connection. Preserve pending displaced branches and other affected work;
   never lose a task because recursion completed or invalidated its queued copy.
   If recursive input routing rejects this placement, remember the attempted
   parent position, release its output tree, and continue Moving Trunks at a
   different position. Successful nested moves remain committed. This is a
   new placement attempt against changed live ownership, not an input preflight
   search or a restart of an unchanged wire search. Exhausting the remaining
   positions fails the task and retains the failing input's identity.

### 5. Fanout Routing

Fanout routing is direction-driven with immediate combinatorial Grounding/Docking
attempts. It starts only after Moving Trunks reaches zero and routes every
deferred suffix of each multi-fanout net from the trunk state established by
Basic or repaired by Moving Trunks. Fanout routing uses the same persistent
SRC deadend mask. It may preempt eligible transit on the first jump from a
source-connected branch point or on the sink CB's final Grounding path.

Fanout search advances through downstream arrivals on the trunk and then
completed sibling branches. Prefer Tiles with fewer existing private forks;
reuse earlier Tiles when necessary, rather than clustering suffixes in one CB.
Fork usage is recovered from completed routes when the branch index is rebuilt.
First try a source-connected arrival on the sink Crossbar when local search
can Ground to the mapped input using free resources.
If the input maps to one Crossbar and all usable Grounding entries are
occupied, check whether a saturated retained branch can make one eligible
Takeoff cut and land directly at a compact entry. Check typed ingress
before trying that branch ahead of remote detours.
The source Tile is a last-resort fallback: the already connected driver output
may drive another free Takeoff without removing its existing trunk, but must
not consume a new Takeoff while an earlier downstream attempt can succeed.
This includes a complete local-only trunk: its source-position fragment can
have no SRC jump (`jump == -1`) while its driver LOCAL is still a valid start
for a remote suffix. Do not require an existing inter-Tile hop to discover
that source. Keep the local trunk and its input lease intact.
After a cut, Repair can start again at the mapped driver when the retained
prefix cannot reach a surviving fragment. A retained continuation or an
intermediate LOCAL relay does not create a Takeoff. A proven final Grounding can preempt its exact
DST and JOINTs after the free approach is found.
If a replacement starts at the driver, its first jump can use the same
Takeoff check as a newly routed connection.
A reached destination Tile must be
tested for Grounding even when it has no free outgoing SRC: completing at its
input does not require leaving that Tile. Existing same-signal prefixes remain
shared; new extensions must not steal resources from other signals.
Failure to complete a selected suffix sends it to Moving destinations without
leasing a speculative partial route. Fanouts continues with other branches that
still have source trunks. After failed Repair, only the cut binding needs another routing attempt.

### 6. Moving Destinations

**Engine: direction-driven forward tracing, followed by the same recursive
Moving Trunks used above.** It operates on unfinished suffixes and uses the
same persistent SRC deadend mask as other forward searches.

1. Skip a task whose live physical binding is already complete. Start the
   unfinished suffix at a valid source-connected branch point in its trunk or
   an existing routed sibling. Never use a disconnected route island as an
   anchor or unroute the trunk merely to create a new branch point.
   If Repair released the source tree, dispatch its queued replacement Generic
   trunk before relocating a dependent sibling from either Moving queue.
   Try the released trunk at its existing endpoints first. When that route
   fails, trace backward from Grounding before attempting to move the sink.
2. Trace forward with angle priority toward the old destination and short-hop
   priority within that direction. At each reachable next hop crossbar, test packing and
   the triggering input's connection from the actual reached DST.
   Before cutting an occupied Takeoff, check Grounding from the exact landing
   DST to the candidate input LOCAL. A packable Tile alone cannot justify a cut.
   Exhausting the new sink placements fails the connection.
3. Once the candidate is selected, move the destination's strict packing
   cluster and commit the triggering grounded suffix. Invalidate all private
   input suffixes whose sink position changed, not the unrelated shared trunks
   or sibling branches. Invalidate output trees only where their physical
   driver actually moved.
4. Call `moveInputSources()` on the moved cluster's inputs. It uses the same
   `moveUnfinishedTrunk()` recursively for their upstream cells; Destination
   Moving has no separate input-reachability or input-budget algorithm.
   If a recursive input or displaced output exhausts its search, retain
   successful nested moves and try the next parent position in the existing
   tried-position sequence. Rebuild candidate state from live placement and
   ownership. Exhausting parent positions reports the failed connection.
   Completing only the trigger at a rejected position cannot make that move
   successful.
5. Recheck incident completion after nested changes and keep all displaced
   tasks accounted for. When a driver moves, its deferred Fanouts can still be
   waiting for a first attempt. Keep these branches queued because they have
   no physical binding from which Moving could reconstruct them. Outer task
   lists consult the current binding and skip
   inputs already completed recursively. A successful placement alone is not
   a successful move if one of its required inputs remains unfinished.

## Constant Routing

Logical constant inputs remain attached to the design's global constant
connections. A crossbar database may declare continuously driven local nodes in
`constant_one_nodes` and `constant_zero_nodes`. `RouteVCC` discovers those
logical loads, creates stable logical source/net identities, and prepares any
required tile-local passthrough endpoints. It does not search paths or lease
nodes.

Moving must collect the physical distributed-constant binding as an incident
route, not reconstruct a generic task from a literal alias. The logical global
source belongs to the unplaced top instance; it is not a movable driver.
The append-aware net index resolves physical constant nets by
`distributed_source` and `distributed_one`, independently of their names.
This same incident collection drives old-lease invalidation and immediate
constant rerouting after relocation. Unbound constant loads remain owned by
Const-stage preparation, not the generic input-task collector.
For tile-local Const routes, placement restoration retains the affected
Crossbars and their Const peers.
`pnr.moving_constant_alias` reproduces the erroneous unplaced-top task and
requires exactly one physical task for an existing binding, for both values.
`pnr.constants` verifies that both values actually route to completion across
incremental runs; it does not merely check task discovery.

Inserting a target passthrough must preserve the global source's designator
(`-1` for zero, `-2` for one). The new passthrough input uses the generated
physical net's positive designator while still following the logical global
connection. Rewriting the global designator changes every unrelated constant
consumer: later incremental placement no longer recognizes their required
input endpoints and can admit conflicting controls on one physical local.
`fpga.passthrough_global_control` reproduces this corruption through production
endpoint insertion, for both polarities and both placed and deferred helpers.
It checks that a later chunk rejects constant/signal sharing in previews and
committed packing, without importing device node names into the fixture.

`RouteDesign` routes every prepared load during the dedicated Const stage. A
constant task is neither a Generic trunk nor a Fanout: every target crossbar
provides an independent physical root. The stage uses the numeric local graph,
commits each root-to-sink path, and must reach zero before Basic begins. A
blocked constant is a fatal Const-stage routing failure; it is not deferred to
either movement stage. The failure path writes a visualization centered on the
blocked sink and highlights the failed logical route.
Const tries paths of one, two and three arcs from the declared roots before the
full local search, preserving scarce terminal JOINTs when a short route exists.
The local path search uses only the numeric `local_local`, `local_joint`,
`joint_joint`, and `joint_local` masks. Runtime routing does not inspect node
names or architecture-specific text.

When a generated constant endpoint feeds a packed multi-column element chain,
placement reserves the predecessor lane selected by the target port. Rehoming
accepts a shared output-local identity only when the loaded element graph proves
transitive strict-chain connectivity between its owners.

The physical net's local root is a mandatory continuously driven resource.
Scoped Grounding preemption may replace a private Const branch under item 9.1.
A final audit uses the
original prepared task identities, not only surviving route bindings, so a
removed branch cannot silently disappear after later routing stages.

One logical distributed source may produce several disconnected physical
roots. The design-state database writes each connected root as a separate route
tree while preserving the common logical net and source identity. This keeps
route trees structurally connected and lets an architecture-specific exporter
map the generic constant source metadata to its physical static-net source.

## Clock Routing

Clock routing is the first top-level stage and is implemented by `RouteClocks`.
It is independent from the four ordinary routing stages and from Const routing.
Clock tree search reads the forward SRC mask. Any request to learn a mark
goes through `TraceRouteForward` and its complete next-Tile SRC-mask condition.
A direct destination landing does not need an outgoing jump. Dedicated
LOCAL-only pass-through edges have no SRC to mark.

The device database identifies clock-capable site pins, dedicated buffer sites,
programmable crossbar nodes, and cross-tile continuations. Database loading
converts these records into the same numeric node roles and masks used by the
rest of the FPGA model. Runtime clock routing does not inspect tile or wire
names. It traverses `local_src`, `local_joint`, `local_local`, `src_joint`,
`dst_by_src`, `joint_src`, `joint_local`, `joint_joint`, `dst_src`, `dst_local`,
and `dst_joint` according to the current node role.

Some dedicated wires pass through tiles without a programmable switch in that
tile. The loader represents those segments in `local_by_local`. Each entry
stores a numeric coordinate delta, target crossbar type, target node role, and
target-node mask. Construction starts from numeric nodes in explicitly loaded
dedicated-fabric types and expands only their connected tile-connection
components. This permits pass-through interface nodes to be allocated without
importing unrelated database wires. If the landing wire is already a `DST`,
`SRC`, or `JOINT`, its existing role and number are retained instead of creating
a duplicate local node.

For each declared clock, the router places its dedicated buffer in a compatible
site whose input and output pins have numeric endpoint mappings. It then routes
the source-to-buffer connection and builds one shared output tree from the
buffer to every clocked sink. When a source pin has several legal route-tile
locals, the router tests their numeric connectivity and commits the first root
that reaches the initial sink. Later sinks extend the same leased tree, so
shared clock resources are represented once while each sink route retains its
complete source-to-pin path.

Clock routes are stored as typed route edges plus source and destination tile
pins. A route edge records both endpoint coordinates, node roles, and numeric
node values. This keeps design-state serialization architecture-neutral while
preserving enough physical identity for an external architecture exporter.

Later placement routing never converts a clock branch into an ordinary route
task and never releases it for use by Basic or Fanout routing. If relocation
changes a clock sink, the old protected tree remains reserved until all
ordinary placement is stable. The clock router then replaces the affected
clock trees in one dedicated repair transaction and verifies zero unresolved
sinks. This repair belongs to Clock routing; it is not a seventh stage.

## Preemption

Preemption requires a proven Takeoff or Grounding path blocked by leased
Crossbar nodes. Ordinary victims must be transit routes through that Tile.
Grounding and Moving Trunks Takeoff may release a JOINT used by one Const
load after proving a replacement from the same local root to the same
input LOCAL as in items 9.1 and 9.2. The affected load must be repaired in
the requesting call.

### Takeoff Preemption

Takeoff preemption applies to the first jump from a driver LOCAL or a
source-connected Fanout branch DST, after the free search for the connection.

Prove a path from the exact landing DST to the mapped input LOCAL before
handing the occupied Takeoff nodes to preemption. For Moving Trunks, verify
the output LOCAL of the candidate placement against the same first jump.

Takeoff can cut a transit route through the Tile or the single Const branch
described in item 9.2. The requesting output LOCAL must already be usable.

The starting route claims the freed exit and reaches its sink. Repair then
uses the live ownership state to reconnect each displaced binding. If Repair
exhausts its search, apply the GAP repair failure rule above. If the requesting
connection fails after the cut, end the stage through `failRouting`.

### Grounding Docking

Grounding Docking runs immediately when forward search reaches a Tile/DST
inside the destination window, before that position's ordinary exits are
expanded. It searches once from the sink and can report exact endpoint
preemption proofs for full replacement validation. A free completion takes
precedence over those proofs. The first eligible DST inside the window
ends the forward root with a connection or a failure. If the allowance is
already spent, the root returns failure at that landing. The caller can start
a separate attempt from another branch point. Outside the window, the
forward search can backtrack through the exits retained by its stack.

Docking keeps active paths in recursive calls. Each call tries a numeric hop
and returns to its caller on failure. It reports free attachments and complete
paths that need only the first Takeoff jump or final Grounding entry released.
An occupied transit hop stops that branch of the search.

When source repair replaces a route that supplied another fanout's shared
prefix, prefix ownership transfer includes its ending DST. That lease may
belong to the departing route's first private TRANSIT fragment rather than
an explicit `owns_landing` flag on the common prefix. Transfer it to the
surviving prefix before releasing the old route; its private FORK must not
be left borrowing an unleased DST.

## Inter-Tile Physical Forks: Intentional Simplification

The loader retains the first inter-CB landing along each fixed-wire chain.
The Fanout stage uses the supported physical jumps and programmable
Crossbar paths to route each logical sink.

## Intra-CB Wire Continuity

Programmable connections within a Crossbar use its directed LOCAL and JOINT
paths, with SRC departures and DST arrivals at the boundary. A physical wire
used solely within the Crossbar becomes one JOINT during subtype population.

A routing jump must connect different Crossbars, including when its numeric
SRC and DST lane IDs match. Population removes all zero-displacement
entries from `dst_by_src` after JOINT conversion. Forward and reverse
resolution also check the owning Crossbar, including for attached resource
Tile views.

## Tile Routed Nets

Each tile keeps a list of routed nets that currently use any node of that tile.
The list is an index for local routing decisions; ownership of the concrete
route remains with the sink instance route vector.

When a route is committed, every tile touched by its wire fragments must
reference the route net. When a net is unrouted, all tile references to that net
must be cleared.
Each authoritative binding registration records the first and last fragment
positions touching the Tile. Update those positions as the route is published
so the Tile's owner index reads only the relevant span.
Emit owners in registration order while reading those fragments. A binding
appears once per typed node and qualifies for transit if any of its fragments
does. Shared replicas contribute only explicitly reserved compact landings.

Each net also indexes physical route bindings by complete endpoint identity:
source instance and pin, sink instance and pin, and route identity. Appending a
new branch updates this index in expected constant time; erasing or retargeting
a binding invalidates and lazily rebuilds it. Duplicate endpoint identities are
counted and remain available to consistency-repair code. This avoids quadratic
binding scans on distributed or high-fanout nets without weakening physical
ownership checks.

## Node Lookup

`findNetByNode(tile, node_type, node, transit_only)` searches only nets
registered on the tile and then scans their route fragments.

With `transit_only = true`, a local-to-exit fragment at route depth 0 is not a
valid victim. This protects a signal that starts from the tile from being
preempted by another signal that also wants to start from the same tile.

## Unrouting

`unrouteNet(net)` removes all dynamic routing ownership for the net:

- source jump leases are cleared from tile crossbar state,
- transit destination leases are cleared from tile crossbar state,
- final tile pin leases are cleared,
- route fragments are removed from the owning route vector,
- tile routed-net references are removed.

Deadend masks are not removed by unrouting. They describe explored bad
directions, not active route ownership.

## Joint Paths

Joint usage is part of the wire fragment metadata. A route that uses a joint can
be found by node lookup, and a free joint path can be used by a new local start
when the exit node is free.

Outgoing source enumeration must include joint-mediated paths. A local or
destination node with `node -> joint -> src` connectivity is routable even when
there is no direct `node -> src` arc. The crossbar outgoing-source index must
therefore be rebuilt from both direct masks and joint masks after loading or
constructing a crossbar type.

## Route Direction

Route tasks are always driver-output to sink-input. Task collection walks sink
input ports and follows each connection back to its driver, so the first
crossbar local in a route must be an output-capable local node.

`local_src` describes locals that may leave a tile through tile-to-tile source
nodes. `dst_local` describes destination locals that may enter a tile. Some
locals are valid output-only or input-output nodes without direct `local_src`
fanout, for example constant or local-only wires. The crossbar type therefore
keeps direction masks for local input and local output usage. `routeNet` asserts
only if the primary source pin mapping selects an input-only local; fallback
source enumeration skips input-only locals.

The final segment into an output buffer is still a sink-input route. An OBUF
input pin is handled as the route destination and must be leased through the
destination local path, not used as the route source.

## Direct Resource Routes

Some source and sink pins are connected by tile-local or dedicated resource
fabric rather than by crossbar source nodes. If a source pin has mapped output
nodes but no routable crossbar output candidate, the router may represent the
connection as a direct resource route. The route contains tile-pin fragments for
the source marker and final sink pin; only the final sink pin is leased.

This rule is generic: it depends only on abstract source/sink pin mappings and
absence of a routable crossbar output candidate, not on any vendor-specific
resource name.

## Regression Tests

Regression fixtures live in `src/tests`. Focused tests, including focused
placement tests needed to reproduce a bug, may be run individually. Do not run
the entire standalone placement suite as part of the routing regression gate.
Exclude both `placing.*` and `puzzle.placing*` from ordinary routing regression
runs; select any required focused cases separately and report their results
separately. The bulk generated placement suite under `tests/placing` remains
opt-in. Packing and routing correctness regressions remain included.
Placement performed inside an explicitly requested full PnR run is unaffected.
Use a `gpt-6-sol` test runner to execute tests and return a one-page analysis of
the results and logs before deciding on fixes or further investigation.
