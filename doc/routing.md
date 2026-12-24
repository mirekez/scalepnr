!!! Respect numbering of chapters and structure of this document
!!! Never put in these documents any results of tests or their lists/descriptions or results of experiments or unsure things or general talks.
!!! This is the main requirements file, not history or protocol of changes, be laconic, write worthy things, feel free to correct or reasonably shorten this file or statements here
!!! Hierarchy: head/chapter/section/paragraph.

# 1. In brief

Routing consists of four stages: Clock, Const, Basic, and Fanouts.
Clock builds clock trees, and Const connects constant loads to their roots.
Basic routes trunks for ordinary physical drivers.
Fanouts connects the remaining sinks to existing routes.
When routing at the current placement fails, Basic can invoke Moving Trunks,
and Fanouts can invoke Moving Destinations.
Movement may require recursive routing of affected inputs and displaced outputs.

## 1.1. Routing execution order

1. **Clock** routes clock sinks through dedicated clock resources.
2. **Const** connects constant loads to their local roots before Basic starts.
3. **Basic** routes one trunk per ordinary physical driver.
   If routing at the current placement fails, it can invoke **Moving Trunks**.

   3.1. **Moving Trunks** searches for legal endpoint placements and
   recursively restores connections affected by movement.

4. **Fanouts** starts after Basic completes and connects remaining sinks
   to existing source-connected routes.
   If routing at the current placement fails, it can invoke **Moving Destinations**.

   4.1. **Moving Destinations** searches for a legal sink placement and
   restores connections affected by movement, invoking Moving Trunks
   when necessary.

# 2. Routing stages

Basic and Fanouts use the `Generic` and `Fanout` task modes,
respectively, for routing placed connections. Moving Trunks and
Moving Destinations are conditional movement fallbacks, not
additional steps in the execution order defined in §1.1.

## 2.1. Clock Routing

Clock routing collects clock sinks and groups them by physical
driver output. Unused clock declarations are skipped. Unplaced
source buffers are placed before routing their output groups.

For each physical driver output, the router builds a shared tree
through dedicated clock resources identified by the device
database. Sink paths reuse existing tree resources where possible.

Clock-tree resources are protected by leases until explicitly
released. Clock tasks are processed independently of ordinary
trunk, fanout and movement queues. Any clock-routing failure
prevents subsequent routing stages from starting.

## 2.2. Const Routing

Const routing connects constant inputs to local sources of
the required value declared by the device database.

Each load is routed independently through its route crossbar.
Loads sharing a logical constant signal do not require a
shared routing tree.

Packed constant inputs reserve JOINTs required by every
local path to the input, even before route leases are
installed.

Constant routes are protected and processed separately
from ordinary trunk, fanout and movement queues. All
constant loads must be resolved before Basic routing begins.

    Each route crossbar may declare local constant sources
    in `constant_one_nodes` and `constant_zero_nodes`.

    `RouteVCC` identifies inputs connected to the design's
    global constants. For each required constant value, it
    creates or reuses a routing source and a protected
    distributed net.

    `RouteVCC` prepares any required passthrough endpoints
    and collects the resulting routing destinations.

    `RouteDesign` creates a separate routing task for each
    destination and performs path search and node leasing.

### 2.2.1. Physical constant bindings during Moving

        When an instance moves, Moving identifies its
        existing constant routes using their physical
        bindings. Distributed constant nets are identified
        by their constant value, independently of their
        names.

        The logical global constant source is not moved.

        Although constant routes are protected against
        preemption, moving their destinations invalidates
        the affected routes and releases their old leases.

        Moving immediately reroutes each displaced constant
        load using local routing search without preemption.
        Failure to restore a required constant route causes
        the relocation operation to fail.

        Constant inputs without physical route bindings
        are prepared by the Const stage. Moving does not
        create ordinary routing tasks for them.

### 2.2.2. Passthrough designators and packing

        A global constant source retains its logical
        designator: -1 for zero and -2 for one.

        When a target passthrough is inserted, its input
        receives the physical routing net's designator
        while continuing to follow the original logical
        constant source.

        The passthrough output is connected to the
        original target using a separate generated
        void net.

        These connections are established before
        placement, including when passthrough placement
        is deferred.

        Packing reserves the required physical input
        for a constant connection even when its physical
        route has not yet been established.

        Preserving the shared global source's designator
        allows packing to recognize other constant inputs
        and reject incompatible input sharing.

        A generated target passthrough that drives a single
        mux input through a dedicated local lane does not
        use its mapped fabric output.

        Another packed element may use the corresponding
        output LOCAL without conflicting with the passthrough.

### 2.2.3. Dedicated Const stage and local search

        `RouteDesign` processes all prepared constant loads
        in a dedicated Const routing stage before Basic.

        Each constant load is routed independently from a
        physical constant root available at its destination
        crossbar. Constant routes are neither Generic trunks
        nor Fanouts.

        The router searches the local routing graph and
        commits successful root-to-sink paths.

        Const routing operates in passes. Completed tasks
        are removed from the work queue, while unresolved
        tasks may be retried in subsequent passes.

        The stage must complete all constant routes before
        Basic can start. Unresolved constant routes are not
        deferred to either movement stage.

        Failure to make progress, expiration of the progress
        watchdog or a stage timeout terminates routing.

        Failure diagnostics may include visualizations of
        the affected routing resources and logical route,
        depending on the available failure and endpoint
        information.

#### 2.2.3.1. Local path search and numeric masks

            Const uses a multi-source breadth-first search
            of the local routing graph.

            All mapped physical LOCAL roots participate in
            the initial search layer. The search proceeds
            in increasing path length until the destination
            is reached, the reachable graph is exhausted
            or a search limit is encountered.

            Const traversal uses the numeric adjacency
            masks `local_local`, `local_joint`,
            `joint_local` and `joint_joint`.

            Resource connectivity is determined by these
            masks. A separate net-aware availability check
            determines whether a resource may be used.

            The search does not depend on routing resource
            names or architecture-specific text.

            A successful path is reconstructed from the
            recorded parent links.

            Candidate destination pins are considered in
            order. The first successful path is accepted
            without comparing its length against paths
            to other candidates.

            Breadth-first traversal favors short paths
            within each search but does not explicitly
            minimize JOINT consumption or preserve scarce
            routing resources.

### 2.2.4. Multi-column endpoints and root continuity

        Moving may pack a multi-column chain before placing its
        generated constant endpoint. A candidate sink position
        must have a free predecessor lane linked to the sink
        and compatible with its input port. This check does
        not reserve the lane.

        During rehoming, owners may share an output-local
        identity only if the loaded element graph connects
        them through one or more strict-chain links.

        Scoped Landing preemption (item 9.1) may replace a
        private Const branch only if another local path connects
        the same LOCAL root to the same Tile input pin. The root
        must still belong to the constant mask for the net's
        polarity and must not be used by the requester. The
        replacement must avoid requester nodes, reserved packed
        input JOINTs and leases unavailable to the branch.

        At the end of routing, every originally prepared Const
        task must have a complete bound route. A missing or
        incomplete route fails routing, even if its binding was
        removed during a later stage. This audit checks task
        completion, not physical root identity.

### 2.2.5. Physical branches and final accounting

        One logical distributed source may drive several disconnected
        physical roots. The design-state writer groups bindings by the
        resolved source instance and port and, for a distributed source,
        by a physical root key. It builds a separate route tree for each
        group rather than splitting a graph into connected components.

        Each distributed binding must identify its root first. The writer
        uses the first node of the first wire with annotated nodes and
        the corresponding Tile coordinate. A destination jump uses the
        destination Tile. The writer rejects a distributed binding without
        a usable root key.

        Each branch retains the logical net name and index, route name,
        owner, endpoints and wires. The tree’s net field may instead hold a
        route name, so use the branch fields to identify the logical net.
        An architecture-specific exporter can map the common logical
        source to its physical static-net sources.

        Finalization requires exactly one node with no incoming edges
        and a connected graph when edge directions are ignored. It does
        not compare that node with the grouping key, check for cycles
        or verify that directed paths from the root reach every node.


## 2.3. Basic Routing

    Basic routes one initial connection (the trunk) for each ordinary
    source port. For a source with several sinks, the router selects
    the sink with the shortest Manhattan distance from the source Tile.
    A tie keeps the current selection. The remaining connections wait
    for Fanout routing. Constants use a separate queue.

    Basic dispatches placed connections in `Generic` mode. The trace
    follows the routing direction and can try an immediate direction
    change. If the trunk remains incomplete, the router can invoke
    Moving Trunks when the task is eligible and routing has not been
    cancelled. An incomplete route alone does not establish that the
    trace exhausted its choices.

    Fanout routing starts only after the required Basic work is complete.

### 2.3.1. Directional deadend masks

A directional deadend mark records exhausted transit, not a ban on using
a JUMP to finish a connection. Forward search marks a SRC on the departure
Tile; backward search marks a DST on the arrival Tile. Restoring Crossbar
leases preserves learned marks. Occupancy alone cannot establish a deadend:
a lease may be released or preempted.

- **Forward.** At least one JUMP target must be reported. Every target must
  have a Tile and a Crossbar type, and none may have a dedicated
  LOCAL-to-LOCAL link. At each target, every node in `valid_src_nodes`
  must already have a SRC deadend mark. The LOCAL check covers the entire
  Crossbar type, not just links reachable from this arrival.
- **Backward.** Search skips predecessors without a Tile or Crossbar type
  and requires at least one usable predecessor. On each usable predecessor,
  every node in `valid_dst_nodes | incoming_dst_nodes` must already have
  a DST deadend mark. The backward walk learns a mark only when no anchors
  remain and the search has not been stopped.

An empty eligible mask satisfies the mask check, but it does not replace
the requirement for a target or usable predecessor.

#### 2.3.1.1. Reaching a fixed endpoint through a marked JUMP

A deadend mark rules out further transit, but the JUMP itself may still
finish the connection. Forward search checks whether the JUMP reaches
the fixed destination or one of its mapped terminal Tiles. Backward
search can retain a marked DST when it reaches an existing anchor or
comes close enough to the fixed driver.

### 2.3.2. Short-route Landing

        Landing is the final search step for a Basic route. A forward trace can call
        direction change when its anchor is within five Tiles of the sink. direction change searches
        backward within eight Tiles of the sink toward that exact anchor. It
        filters DST deadend marks and can finish at the anchor without another jump.

        If the destination is already within five Tiles of the source (the existing
        direction change metric, `max(abs(dx), abs(dy)) <= 5`), try Landing before ordinary
        forward routing. Its backward search starts at the destination input LOCAL
        and may finish at the exact source output LOCAL, including its Takeoff and
        any intervening JOINTs. LOCAL and DST identifiers are separate namespaces.

### 2.3.3. Exact attachment and endpoint preemption

        Match direct attachments and attachments through one relay against the exact
        anchor before descending into longer paths. This keeps a dense Crossbar from
        hiding a short completion behind deeper alternatives. The same reverse search
        can follow a resolved incoming wire from outside the square, within its
        reverse hop limit.
        A successful short-route Landing skips ordinary forward routing; a failed attempt
        leaves leases unchanged and allows the normal forward search to continue.

#### 2.3.3.1. Prove endpoint preemption before publishing

            Landing and Takeoff may preempt foreign transit on the exact endpoint
            paths defined above. Before publishing a change, prove the requester and
            every affected binding's replacement. A rejected candidate preserves all
            original routes and releases no leases.

### 2.3.4. Basic profiling and append-aware indexing

        Basic throughput must be measured separately from device loading and later
        stages. `SCALEPNR_ROUTE_PROFILE=1` with `SCALEPNR_ROUTE_PASS_DETAIL=1` prints
        per-pass timings. `priority_ms` measures numeric priority-list construction and
        lookup; `conflict_ms` measures takeoff victim lookup. Both are included in
        `bf_loop_ms`, so these counters must not be added as independent costs.
        `SCALEPNR_DEBUG_STOP_BASIC_PASS` and `SCALEPNR_DEBUG_BASIC_COMPACT=1` allow a
        bounded, reproducible comparison from the same saved placement.

#### 2.3.4.1. Extend the index without rebuilding it

            Passthrough net appends extend the numeric designator index instead of rebuilding
            it over the entire module. The index stores offsets and resets at each routing
            transaction. Priority construction skips empty fallback masks and uses single-bit
            access without changing angle/length/lane order. Takeoff preemption first checks
            the exact tile/SRC fragment, then applies source-tree protection to its owner;
            unrelated tile routes need no source-identity lookup. These optimizations do not
            change routing priorities, search limits, or victim selection.

## 2.4. Moving Trunks

    **Moving Trunks uses forward sink tracing or backward driver tracing and
    recursive routing of the affected connections.** It reads and writes the DST deadend mask through `TraceRouteBackward`. The stage works on
    unfinished trunks and must finish with zero unfinished trunks before Fanouts
    starts.

### 2.4.1. Select an unfinished trunk

        Select one unfinished physical source-port-to-sink connection. If its live
        binding is already complete, skip it without changing placement or leases.
        After moving a driver or its cluster, restore its affected routes and
        finish other affected trunk outputs, including trunks without a binding.
        Untouched Fanout outputs start in Fanouts.

### 2.4.2. Trace from the fixed endpoint

For a sink move, start at the placed driver or its retained route and
trace forward toward the original sink. For a driver move, hold the
sink and trace backward from its input toward the original driver.
A candidate must be reached through the fabric. A nearby packing slot
alone is insufficient.

A free JUMP can carry the trace through a Tile that cannot host the
cell. A marked JUMP can still reach an anchor where placing the sink
would finish the connection.

#### 2.4.2.1. Try placements inside the trace

Inspecting an arrival does not authorize placement. `canPlaceIn()`
checks the placement predicate. By default, `canProbeSink()` skips
ineligible Tiles. When `inspect_ineligible_arrivals` is enabled, the
sink callback may inspect such an arrival without accepting the Tile
as a placement site. The preferred-site search temporarily disables
this inspection.

At a reached Crossbar, fastSearch() uses localSearch() to check the
local path and invoke the packing callback. The callback retraces
the route with the proposed position fixed and reconnects the
affected inputs and outputs. A refusal consumes the current choice.
The trace advances to a different node. Success ends the search.

First hold neighboring cells fixed. If an incident connection
needs a neighbor to move, restore the original state and trace
once more with recursive moves enabled. Each fastSearch() and
localSearch() root renews the connection timer and starts its
own search timer. Each slot submitted for fixed
retracing counts toward the placement limit, even on the same Tile.

#### 2.4.2.2. Follow incoming JUMPs

A DST deadend mark limits backward transit. Besides checking for an
existing source or anchor, the backward trace can consider a marked
arrival if placing the driver there could finish the connection.

Trace backward from the mapped input through the loaded incoming JUMPs. Prioritize the angle toward the old source, then shorter hops within
the same direction. Use existing numeric mappings, not wire-name lookups.

#### 2.4.2.3. Prefer free input Landing

            When choosing a new driver position, try sites within four JUMPs
            whose inputs can Ground together without displacing transit routes.
            Keep same-signal sharing available. If an ordinary trunk can still
            trace forward to a new sink, check driver sites with free input
            Landing first. A DST eligible for preemption does not guarantee
            that the existing routes can all be replaced together. If such sites
            were skipped and no driver position works, release the backward trace
            and try the sink once from the existing output. If the sink cannot
            move and no placement was published, resume the backward search in
            the same call with input replacement allowed.
            When that forward choice is unavailable, use the ordinary STEP
            sequence to seek a site with free input Landing before allowing cuts.
            The backward passes share the scan allowance. Search roots in either
            direction renew the connection timer. The placed driver still has to lease every
            input and prove each replacement.

##### 2.4.2.3.1. Recheck Landing freed by a rejected placement

                When a rejected driver placement has already replaced the owner of its
                Landing, check the released input again with the remaining free scan
                work. The replacement remains routed and the newly free arrival can
                reach a different driver position.

#### 2.4.2.4. Continue past rejected packing sites

            A rejected packing location does not reject the routing node: continue
            tracing from it. Direction-driven tracing does not prohibit revisiting a
            Tile through another routing node. A `direction change` object supplies the driver
            placement probe, stop check, and optional state view to this backward trace.

#### 2.4.2.5. Preserve typed transit edges

            Intra-crossbar transit may use a free `DST -> LOCAL -> SRC` relay or one
            JOINT bridge. Preserve the LOCAL's typed arcs;
            a relay is not a cell input. Pin leases and packing reservations still
            forbid using that LOCAL as transit.
            Start at the mapped input LOCAL, not only its compact DST terminal table.
            Preserve longer JOINT chains and resolved cross-tile LOCAL connections as
            typed numeric edges. An omitted compact terminal entry is not evidence
            that the pin has no free ingress. Suspend temporary tracing leases before
            installing a reached driver position or entering its recursive routing.

#### 2.4.2.6. Check Takeoff and preemption

Occupancy is independent of deadend marks. Even if the next Tile can
host the endpoint, an occupied hop still requires valid ownership
reuse or preemption.

Test free Takeoff first at each reached driver candidate. An occupied
first jump requires an exact route to the selected Landing.
A completed output at an unchanged placement keeps its existing Takeoff.
A new placement must show that each connected output can reach the fabric.
Preemption validates eligible transit owners and any same-Tile Const
bypass before releasing nodes. Prove each displaced binding before the
selected trunk takes ownership.

#### 2.4.2.7. Resume the active backward frame

            A failed child resumes its parent's next incoming source or local transit
            choice. Each frame retains its direction, source and node cursors; returning
            to a parent must not repeat its earlier placement probes. Keep all blocked
            arrivals encountered during free tracing, because a protected first owner
            must not hide another eligible transit edge.

### 2.4.3. Choose which endpoint to move

        For a nearby trunk, try moving the sink first if relocating the driver
        would disconnect more completed ordinary inputs. If a generated output
        adapter drives the trunk, count the inputs of the cell that owns its
        placement and feeds it through a dedicated connection.

#### 2.4.3.1. Close a feedback pair

            Check whether the sink drives an input of the driver or its packed
            placement owner. Use the logical connection even if the return route
            has yet to be built. Exclude both directions of the pair when
            comparing the remaining inputs. When the sink has fewer
            other inputs and no completed ordinary input, trace forward to a
            new sink position first. This applies even to distant endpoints.

#### 2.4.3.2. Compare nearby endpoints without completed inputs

            When the endpoints are within five Tiles and neither has a completed
            ordinary input, check the other input drivers. If all are within five
            Tiles of the cells they drive, try moving the sink first if it has
            fewer other inputs to reconnect. Exclude the requested connection.

#### 2.4.3.3. Preserve the input trees of a distant driver

            When neither endpoint has completed ordinary inputs and their separation
            exceeds twice the direction switch distance, check their input sources.
            Try the sink first if the driver has at least two ordinary inputs and
            every one comes from a source with a routed exit, while some other sink
            input lacks one. This avoids moving a shared source and reconnecting its
            other branches when the driver cannot receive that signal at a new site.

#### 2.4.3.4. Give an isolated sink a chance to move

            Also try the sink first when neither endpoint has completed signal inputs,
            the sink has at least one other input and fewer to reconnect than the driver,
            and the sink is more than five Tiles outside the rectangle containing the
            driver and the sink's other ordinary input sources. If any of those sources
            is unplaced, skip this test. This gives an isolated sink a chance to move
            toward its sources before displacing the larger group of inputs.
            When both endpoints share a Tile and neither has a completed ordinary
            input, prefer moving a sink with only the requested signal input if
            the driver has other signal inputs. Their distance does not matter.
            A moved sink must still reconnect its controls and output branches.
            For endpoints within five Tiles, also compare their longest other
            input distances. Use Manhattan distance between placed cells. Prefer
            moving the sink if it has other ordinary inputs, the driver has at
            least as many and none completed, and the driver has inputs both
            inside and outside the five-Tile range. For this choice the longest
            driver input must exceed the longest sink input by more than the
            distance between the endpoints. Reconnect any displaced sink inputs
            and outputs in the same request.

#### 2.4.3.5. Check strict packing and local Takeoff

            At a reached Crossbar, test legal resource positions for the source's strict
            packing cluster. Packing includes connectivity and shared control-pin
            compatibility. `routeOutTry()` checks local takeoff availability for the
            connected outputs, including the selected trunk's exact SRC. It must not
            launch an input-route proof or a chip-wide output search.

### 2.4.4. Validate and install the trunk

        Select the placement attempt before routing its other inputs. When a
        driver moves, keep every branch beyond the first fork of each shared
        trunk. The last JUMP before that fork identifies the exact Tile and DST
        where the replacement trunk must connect. Other trunks on the same
        output can first try to join a branch already reached by the new driver.
        For a direct connection, search forward from the new driver's output
        LOCALs to the fork with up to a quarter of the remaining states.
        After a state or depth cutoff, try backward from a distant fork
        with the remaining states. A fork already in range of a mapped
        Takeoff would switch straight back to the bounded forward search.
        Reject that placement and preserve the tree in this case.
        Both directions see the
        same occupied nodes, released trunk and retained branches.

        If all driver exits fail before the limit, skip the backward search.
        When the fork is unreachable, try the next JUMP on each surviving
        branch. Reconnect the largest remaining subtree first so that smaller
        branches can join its retained JUMPs. Keep every proved trunk in place.
        A single load ending at the blocked fork can try a new Landing
        during the same move if another branch survives. This applies
        whether that load owned the shared JUMP or referenced it.
        Multiple passthrough bindings can share one arrival at a single
        input. If all bindings in a tree end at the same cell and port
        and the last JUMP is unreachable, reconnect that input during
        the enclosing move. It may use a different Landing. Roll back
        if any affected connection cannot finish.
        If the last DST of a private branch is unreachable, keep a sibling
        tree of the same output and route the private sink through a new
        Landing during this move. If no tree survives or the sink cannot
        reconnect, roll back the move. A cutoff alone does not justify
        splitting the tree or releasing a private branch. A moved output
        shares 131,072 states across all of its forks for that placement.
        Prove all replacements before publishing any of them. If a proof
        fails, reject the attempted placement and keep the old tree intact.

        When a sink moves, release its private path back to the last fork
        used by another surviving sink. Transfer ownership before releasing
        a branch that owned the shared JUMP. Start the forward search at
        the retained anchor before considering earlier branches or the driver.
        A standalone trunk may retain its own prefix up to the old sink Tile.
        When the same binding resumes at an earlier DST, truncate only the
        obsolete suffix, lease that DST and append the new path in place.
        A WIRE_FORK points to a node owned by another binding. Replacing
        the only owner with a fork would disconnect the path from its driver.

        After moving the cluster, revalidate a
        free one-JUMP route against the published endpoint mappings and leases,
        including typed Landing within the sink Crossbar.

#### 2.4.4.1. Recheck the placement path

            If the fixed searches fail to rediscover a free multi-JUMP placement
            route, recheck that route before undoing the move. The packed driver
            must still expose the same output LOCAL and the sink must still accept
            the input LOCAL. Check reserved JOINTs and intermediate LOCALs against
            the live packing. Commit all leases together or roll them back.
            A route requiring preemption still needs a replacement proof.
            Before leasing a retraced trunk, check that the packed driver's
            inputs can still Ground with the exact trunk's nodes in use. If the
            shorter retrace blocks an input, recheck the original placement path.

#### 2.4.4.2. Retrace within the shared Landing allowance

            For multi-JUMP routes, start with short fixed searches using the direction switch and the
            placement search's original heading before a deeper scan. Both searches
            use the same Landing allowance. The early mapped driver searches apply
            the JUMP corridor to resolved LOCAL links. If these searches fail, the
            deeper pass can still consider dedicated LOCAL links outside that corridor.
            A completed scan that excluded no LOCAL predecessors can establish that
            the free Landing component is disconnected. Give the distinct-node
            check most of the Landing allowance before enumerating paths, with a
            short allowance left for tracing a usable ingress.

#### 2.4.4.3. Check arrivals behind external LOCAL links

            A physical DST on the sink Crossbar does not establish an arrival behind
            its external LOCAL links. On first reaching such a link, check distinct
            predecessors for an arrival reached through an external link. Skip those
            paths if the check completes without an arrival. Charge the check to the
            same Landing allowance and keep the paths eligible if it reaches its cap.

#### 2.4.4.4. Prove occupied Landing before taking ownership

            When testing occupied Landing after placing the driver, first check a
            resolved one-JUMP predecessor on its mapped Crossbar. This check uses the
            exact Takeoff and the existing owner proof rules. Continue with the other
            traces if the direct path is unavailable.
            Install the proved trunk in source-to-sink order and reconnect former sinks
            from the new trunk in the active request.
            Prove all displaced transit routes before the selected Takeoff or Landing
            claims their resources.

### 2.4.5. Reconnect the driver’s inputs

        Reconstruct every live ordinary input, including inputs without a stored
        route binding. `moveInputSources()` first skips completed bindings and can
        try normal angle-guided routing at the existing source location. When an
        enclosing move holds the input's driver in place, also try the fixed
        Moving connection from its mapped output LOCAL before tracing backward.

#### 2.4.5.1. Reconnect inputs with a retained prefix

            If moving the sink left an unfinished input route with a retained
            prefix, try the current driver position from Landing even when the
            driver has no other completed exit. Each replacement proof in this
            preliminary search gets at most 4,000 states, including when several
            routes share the contested JUMP. A smaller enclosing allowance still
            applies.

#### 2.4.5.2. Use bounded fixed-endpoint proofs before relocating

            With preemption enabled, check a newly placed cell's trunk
            input from Landing before relocating its movable driver if the two
            placements are within twice the direction-switch distance. Use the
            displaced output search with both endpoints fixed only when no route
            prefix remains. Allow 4,000 free and 4,000 occupied states. If there
            is a prefix, leave it intact for the existing driver search above.
            An additional displaced output search can release the prefix on failure.
            Prove every replacement before changing ownership. More distant
            drivers keep the existing remote probes and placement search.

#### 2.4.5.3. Keep a working trunk at the original driver

            If Moving Trunks reaches the driver at its original position,
            keep that trunk while reconnecting its inputs. A distant or shared
            input alone does not justify discarding a working trunk. If an
            input really cannot be routed, the search can still reject the site.
            When the placed Forward trace for a distant, unstarted trunk input fails,
            check free backward Takeoff from the new input placement to its mapped
            driver LOCAL. Use the remaining Landing allowance and the seven-Tile
            corridor before asking Moving for another placement.

#### 2.4.5.4. Retry with recursive moves only after the held pass

            If an input or output cannot reconnect during the held placement pass,
            continue the driver trace from the reached Landing. If that pass
            exhausts its placement choices, restart before allowing recursive Moving
            of the driver of a failed input or the sink of a failed output. Recheck the
            other connections after each recursive move.
            If the trunk uses the current driver placement and neither endpoint moved,
            an untouched input with an unstarted Fanout keeps its original request.

### 2.4.6. Verify the move before returning

        Return success only after the moved cluster's inputs and affected outputs are complete.
        Recheck earlier inputs after a nested move because it may invalidate another
        connection. Preserve pending displaced branches and other affected work;
        never lose a task because recursion completed or invalidated its queued copy.

#### 2.4.6.1. Resume the backward frame after placement rejection

            If recursive routing rejects the placement, release its trigger branch
            and return to the active backward frame. Successful nested moves remain
            committed. Reacquire the temporary suffix against live occupancy and
            backtrack past any hop the nested work now occupies. Each installed driver
            placement uses one attempt even if reconnecting another input fails.
            Exhausting the placement allowance fails the task and
            retains the unfinished connection's identity.


## 2.5. Fanout Routing

    Fanout routing is direction-driven with immediate combinatorial Landing/direction change
    attempts. It starts only after Moving Trunks reaches zero and routes every
    deferred suffix of each multi-fanout net from the trunk state established by
    Basic or completed by Moving Trunks. Fanout routing uses the same persistent
    SRC deadend mask. It may preempt eligible transit on the first jump from a
    source-connected branch point or on the sink CB's final Landing path.

### 2.5.1. Trunk arrivals and shared Landing

        Fanout search advances through downstream arrivals on the trunk and then
        completed sibling branches. If endpoint preparation resolves a logical driver
        to the physical adapter output already serving its completed trunk, keep that
        trunk when all live bindings of the same source use that output.
        Prefer Tiles with fewer existing private forks; reuse earlier Tiles when
        necessary, rather than clustering suffixes in one CB.
        Fork usage is recovered from completed routes when the branch index is rebuilt.
        First try a source-connected arrival on the sink Crossbar when local search
        can Ground to the mapped input using free resources.
        Two inputs driven by the same physical source can share a compact Landing
        DST and its first JOINT. Each branch retains ownership of those nodes when
        its terminal path differs. Its input LOCAL and any new JOINT must be free.

### 2.5.2. Separate Takeoff and source fallback

        If the input maps to one Crossbar and all usable Landing entries are
        occupied, check whether a saturated retained branch can make one eligible
        Takeoff cut and land directly at a compact entry. Check typed ingress
        before trying that branch ahead of remote detours.

#### 2.5.2.1. Source Tile fallback

            The source Tile is a last-resort fallback: the already connected driver output
            may drive another free Takeoff without removing its existing trunk, but must
            not consume a new Takeoff while an earlier downstream attempt can succeed.
            This includes a complete local-only trunk: its source-position fragment can
            have no SRC jump (`jump == -1`) while its driver LOCAL is still a valid start
            for a remote suffix. Do not require an existing inter-Tile hop to discover
            that source. Keep the local trunk and its input lease intact.

### 2.5.3. Repair and destination Moving

        After a cut, Repair can start again at the mapped driver when the retained
        prefix cannot reach a surviving fragment. A retained continuation or an
        intermediate LOCAL relay does not create a Takeoff. A proven final Landing can preempt its exact
        DST and JOINTs after the free approach is found.
        If a replacement starts at the driver, its first jump can use the same
        Takeoff check as a newly routed connection.

#### 2.5.3.1. Reached destinations and placement fallback

            A reached destination Tile must be
            tested for Landing even when it has no free outgoing SRC: completing at its
            input does not require leaving that Tile. Existing same-signal prefixes remain
            shared; new extensions must not steal resources from other signals.
            When the placed search exhausts, the active Fanout calls Moving destinations
            before dispatching another branch. A connection without a routed source exit
            enters Moving destinations directly.




### 2.5.4. Retained prefixes and backward allowances

        A moved input trunk with a retained prefix can use remaining Forward work
        for the mapped Takeoff when retained Landing reaches its limit. The same
        Forward allowance can try wider bounds after a narrow Takeoff sees a wider
        JUMP and uses up its own Landing work.
        Backward driver routing has its own search allowance. When Moving retraces
        a free placement proof, it tries free approaches before occupied Takeoffs.
        When the initial probe exhausts its work and the driver has a free first JUMP
        within seven Tiles, check for a one-JUMP relocation. If that check fails,
        retry the placed driver in that corridor using STEP and up to 8,000
        states from the placement scan allowance.



### 2.5.5. Held-driver scan limits

        When Fanout Moving holds the sink while reconnecting an input, eligible new
        driver sites lie within seven Tiles of the original driver-to-sink corridor.
        Both Moving stages give a held input's movable-driver placement scan up to
        32,768 free states and 8,000 occupied states for the current sink position.
        All eligible Landings at that position share these allowances.
        The ordinary pass keeps JUMPs in that corridor. The wider retry can leave
        it when a candidate's own seven-Tile corridor can contain the traced path.

### 2.5.6. Occupied Landing and JOINT claims

        If those placed attempts fail, check free arrivals through occupied Landing
        JOINTs within the same seven-Tile corridor before the deep relocation scan.
        These proofs share up to 8,000 occupied states and keep the mapped driver held.
        Claim a JOINT only after proving the request and its owner's replacement.
        If the fixed driver has a complete route longer than its placement proof,
        check the original heading within the proved hop count and one hop's state
        allowance. Keep the complete route when that check finds no improvement.


### 2.5.7. Separate occupied endpoints

        When a tentative placement uses separate occupied resources at Takeoff
        and Landing, its fixed retrace gives a bounded share to choices that
        can use a free Takeoff and reserves the rest for proofs covering both ends.
        The single-endpoint allowance is shared across retries at the same placement.
        After a refused Landing, use the same allowance to check free Takeoffs
        that can reach an entry requiring only one route binding to be replaced.
        If this attempt also fails, check other arrivals within two JUMPs before
        the deep search in the original direction. A failed short search still
        allows that deeper search within the remaining budget.

### 2.5.8. Occupied Landing placement order

        An occupied Landing scan checks routes of up to two JUMPs across all
        eligible entries before deepening. For a fixed retrace, the short pass
        checks the placed Takeoff directly from the reverse search.
        For a held Moving Trunks input with a movable driver, examine each occupied
        Landing briefly at full depth before spending more work on any entry.
        For a held Fanout input with a movable driver, check the short placement depths
        during the first occupied pass. Use the existing work allowance for each trace.

#### 2.5.8.1. Exhausted transit replacement allowance

            When transit replacement spends its allowance, stop reverse approaches to
            occupied Landing entries and occupied Takeoff approaches that need that
            work. Endpoints eligible for local Const replacement can still use their
            separate proof.

### 2.5.9. Fixed-driver retries and leases

        When retracing a fixed driver to a held sink, different Landing attempts
        can reach the same occupied Takeoff. Moving reuses a declined preview
        while the Takeoff's typed cut and live route ownership match.
        JOINT-only cuts retain their local Const proof.
        If the proof runs out of states, the leases stay with
        their owners and Fanouts can try other branches or call Moving destinations
        for the active connection.

        Occupied Takeoff during sink placement. When one route would be
        displaced, check whether it can still connect after the first JUMP beyond
        the Takeoff. The check includes the intermediate LOCALs and JOINTs.
        A failed proof can rule out that continuation before trying sink slots.
        Reaching the 4,000-state preview limit leaves the continuation eligible.
        The selected placement still requires a proof with the complete path.
        The router keeps the incumbent connected until that proof succeeds.


# 3. Routing engines. They can use each other. Dont break numbers here! Dont make chapters too long!

    The ordinary and held-route overshoot limits are both 22 Tiles per axis.
    A JUMP more than 22 Tiles beyond the start or target on either axis is
    rejected. The five- and seven-Tile overshoot limits described in older
    search examples were the previous settings. With equal limits, a wider
    retry cannot admit any extra JUMPs. The five-Tile distance for switching
    search direction is unchanged.

    Tests labeled Bounds::five_and_seven use five Tiles initially and seven
    for held connections. Some synthetic meshes check that exact boundary.
    Captures 8.88, 8.89, 8.162 and 8.167 reproduce the search choices
    made with the earlier limits. A different width can finish the trigger
    without exercising its recursive move. Test 2.4 checks the production boundary with a route
    that turns 22 Tiles past the sink and another that turns 23
    Tiles past it. These settings leave all timers and state budgets intact.

    A fixed-driver search passes its overshoot limit to the Forward search
    from the driver to an exact anchor. That limit also applies when checking
    the component reachable backward from the anchor and when trying an
    occupied Takeoff. Test 4.14 checks both sides of this boundary. Capture
    8.87 reads the limit from its recorded search arguments.

## 3.1. Backward tracing (test family 1) - to fixed anchor or moving driver

    Start at the mapped sink LOCAL. Ground through available
    JOINTs and LOCALs to its incoming DSTs. Resolved LOCAL links used for this
    Landing stay within the connection's backward search radius. A free trunk
    at a placed driver with a LOCAL detour outside the seven-Tile corridor gets
    one bounded probe at the same placement. Use the shorter route if the probe
    proves one. Follow resolved
    predecessors toward the driver. If a JUMP rules out the current retained
    branch, rank the next predecessors toward a branch still inside the compatible
    corridor. Within five Tiles of a mapped driver,
    search forward from its output LOCAL to the exact DST reached by the backward trace.

### 3.1.1. Exact arrivals and short Takeoff paths

        Check a resolved JUMP from the mapped driver's Crossbar directly when its
        arrival DST lies beyond the direction-switch distance.
        Try direct and two-JUMP paths to that DST before deeper Takeoff paths,
        including when the driver and that DST are in adjacent Crossbars.
        Free Takeoff skips anchors whose physical ingress lies outside its overshoot bounds.
        An exact anchor with only occupied incoming SRCs needs either a paired
        Landing release of the final SRC or an eligible Takeoff on the mapped
        driver Crossbar. The search checks the active lease view before joining.

### 3.1.2. Wider and deeper Takeoff proofs

        After the short search fails, use the complete incoming JUMP index to count
        the minimum remaining JUMPs from possible arrivals. Use current Crossbar
        leases and the same overshoot bounds in both directions. Skip an arrival when its
        remaining JUMPs exceed the current depth limit. Charge this work to the
        same Takeoff allowance and keep enough states for the forward search.
        A wider held-sink proof can use the guide at an adjacent exact arrival.
        Before a deeper STEP, check depths three through six while each depth
        is below that STEP. The probes together spend at most 200 states
        and at most half the remaining Takeoff allowance. See test 4.12.
        Occupied Takeoff keeps every reached Tile inside the same driver-to-anchor bounds.

### 3.1.3. Reservations and reverse transit

        Landing and Takeoff check packed input reservations and numeric leases.
        Reverse transit checks a blocked DST once for a given SRC. Other JOINT
        chains to that DST can matter once the search has tried continuing from it.
        At the current hop limit, one bridge to a free transit DST is enough to
        request a deeper pass. Endpoint checks can still try alternate bridges.
        A fixed I/O driver participates through the LOCAL mapped to its existing site.

### 3.1.4. Forward Takeoff allowances

        One forward Takeoff approach can use up to one hop's search allowance.
        With one mapped driver Crossbar, alternate LOCAL and JOINT chains from the
        same outgoing SRC to the same DST share that allowance. Free and occupied
        Takeoff retain separate work limits.
        When an enclosing move holds both endpoints, the forward Takeoff joins
        share an allowance across the connection's Landing attempts. Keep the
        ordinary allowance for the first free pass and reserve another when
        occupied Takeoff is eligible.

### 3.1.5. Nearby held inputs and failed retained prefixes

        A held input with no retained branch checks its nearby mapped driver
        with a bounded Backward trace before tracing forward from that driver.
        If a moved Generic input's retained prefix fails to reach the new LOCAL,
        check its mapped driver with a free Backward trace even when it is remote.

### 3.1.6. Overshoot and bounded driver probes

        Use the same 22-Tile overshoot limit for a held connection and for
        an ordinary connection. A free JUMP within that limit is eligible
        on the first pass, including the first JUMP from a placed driver.

#### 3.1.6.1. Mapped-driver free scan

            A held connection uses the same angle ordering, STEP limits and
            Crossbar traversal as an ordinary connection. The driver trace uses
            the available Forward work. It has no separate Fanout retry budget.

## 3.2. Forward tracing (test family 2) - to fixed anchor or moving sink

    Start at the mapped driver LOCAL or a source-connected
    branch DST. Follow available exits toward the sink. The first physical
    exit of a driver or branch is its Takeoff. Within five Tiles of a mapped
    sink, reverse direction from its input LOCAL and join the exact forward
    anchor through available typed arcs. The anchor can reach its departure SRC
    through a free LOCAL relay. Landing can turn inside the sink's five-Tile
    window after the reversal. The three-JUMP Landing screen checks each
    final-departure DST once. A complete physical JUMP index screens departures
    that cannot reach the sink. When one JUMP remains, match each SRC's
    physical mapping before checking its free JOINT or LOCAL relay.

### 3.2.1. Exit order and sink validation

        Earlier JUMPs iterate the reachable SRCs in external numeric order.
        Validate the collected sink entries in their
        existing order. A placed Moving trace can still try a direct JUMP
        from the reached DST into the mapped sink after a failed reverse probe.
        The search then returns to the parent frame's next exit if it has work left.

### 3.2.2. Fixed Landing and nearby Takeoff

        When a fixed Landing search finishes without inspecting the previous
        Crossbar, trying a different internal chain to the same SRC cannot change
        that result. Keep alternate chains when Landing can return to that
        Crossbar or the search reached its limit.
        A mapped driver within five Tiles can try its Takeoff exits after a failed
        reverse probe. Choose branch points by distance to the mapped sink before
        applying attempt limits.

## 3.3. Landing (test family 3)

    Reverse Landing screens short sink arrivals before the broader search.
    Inside the direction switch window, the screen can follow up to three JUMPs within the
    caller's depth limit. Compact-only requests cap the screen at two. The reverse
    proof checks each connected node's live lease.

### 3.3.1. Broad reverse search and corridor limits

        The broader search starts at STEP. Each pass tries compact entries, then typed
        entries with available LOCALs and JOINTs. At the final hop, test the exact anchor
        before expanding unrelated predecessors. When the anchor is inside
        the sink window, Landing can follow a JUMP between two Tiles in that window.
        Elsewhere, a JUMP can cross or move away from the anchor by up to five Tiles
        on each axis. A path outside that allowance can move closer or keep that
        coordinate while using the other axis.

### 3.3.2. Free physical ingress

        When the free Landing check has ruled out every physical ingress, other
        free traces with the same sink and leases can skip that check. An incomplete
        check leaves those traces eligible. Occupied Landing uses its own proof.

### 3.3.3. Terminal checks and Landing reserves

        Direct terminal connections are checked before a reverse probe.
        In Moving destinations, a free placed Fanout probe shares its Landing
        allowance between the retained branches and the independent driver Takeoff.
        Reserve two hops' Landing work for the driver component check and trace.
        After a wider nearby Landing return fails, check a nearby mapped driver
        with its reserved work before tracing deeper from retained branches.

### 3.3.4. Retained arrivals on the sink Crossbar

        A source-connected DST already on the sink Crossbar is checked first. It
        can keep its lease while Landing requests the occupied JOINTs after it.
        A free DST followed by an occupied Landing JOINT can also trace back through
        free JUMPs and typed Crossbar arcs to a retained branch. Try the angle-ranked
        arrivals at the current depth before deepening the trace. All depth passes share
        the states and timer for that ingress. The branch and every
        displaced owner's complete route are proved before the JOINT is reassigned.

### 3.3.5. Reverse JUMPs from remote Landing

        Each reverse JUMP narrows the retained origins that can reach the sink within
        the forward overshoot limit. Stop following a JUMP when those bounds exclude
        every retained origin.
        For remote retained Landing, check a connected retained DST first.
        Otherwise, start with the free direct predecessor whose live incoming JUMP
        brings the search closest to the retained origin. Leave part of the search
        allowance for other direct predecessors of the same SRC. At deeper forks,
        reserve a share for alternatives only while more than one short trace
        (200 states) remains. Below that limit, spend the active branch's share
        without splitting it again. Charge only the states used to the root.

### 3.3.6. Deepening the retained ingress search

        A retained branch may be closer than its source. Try the nearest
        branch first, within 200 states and half the ingress allowance.
        Continue toward the source hint with the remaining states and timer.
        At the hop limit, skip a Crossbar without a retained DST before tracing
        its internal paths. If the Crossbar has a retained DST, skip arrivals
        that cannot end the route there. A deeper pass can still use those
        arrivals as transit.

### 3.3.7. Reservations and marked JOINT exceptions

        Reverse Landing also filters `CBState::joint_dst_deadend`. A JOINT can
        be marked when a completed search finds zero DSTs behind it. Its predecessor
        check counts occupied resources and reservations belonging to other inputs.

        Reverse Landing allows the requesting input's own JOINT reservation and leases held by
        earlier hops on the current path. An unavailable root JOINT leaves its
        predecessors unclassified, so the search does not write a mark. The mask
        persists through lease restoration and Moving. An interrupted search leaves
        the JOINT unmarked. An exact compact Landing entry proves its own path
        from the physical DST with the live leases checked at the current attempt.
        Backward typed Landing can also follow a marked JOINT in the sink
        Crossbar when it is reachable from a free physical DST through available
        nodes. The trace preserves the mark and checks the exact incoming JUMP.
        Occupied Landing also checks the exact DST-to-LOCAL path against live
        leases and packing reservations. A learned JOINT mark leaves that path
        eligible when every required cut has a proved replacement.

### 3.3.8. Typed Landing active paths

        Typed Landing keeps active-path membership in two independent node masks
        per visited Tile. LOCALs precede JOINTs in one numbering, and DSTs precede SRCs
        in the other. `CBType::size` selects 256 bits or 1024 bits per mask.

## 3.4. Takeoff (test family 4)

    **Takeoff** leaves a mapped driver LOCAL or an existing branch point.
    **Landing** connects the reached routing node to the mapped input LOCAL.
    Search stays in the same connection attempt when changing direction.
    `LocalSearch.cpp` handles compact and recursive paths within one Crossbar.
    `FastSearch.cpp` supplies ordered numeric Crossbar enumeration.
    `FastSearchEndpoints.cpp` uses the loaded reverse topology for endpoint
    traces and for checking connectivity across Tiles. Fanout routing selects
    eligible branch points and commits the resulting connections. It delegates
    path selection to `localSearch()` and `fastSearch()`.

### 3.4.1. Proving endpoint preemption

        Ordinary routing may preempt eligible transit at Takeoff or Landing.
        `RoutePreemption.cpp` resolves all dependent bindings, holds the proposed
        requester's resources aside in its search masks, and proves replacement
        suffixes from surviving source-connected prefixes. Each additional
        replacement respects the previous proofs. Start with the longest usable
        prefix and try earlier source-connected arrivals if needed. The replacement
        trace uses the same STEP schedule and spends one shared state allowance.

### 3.4.2. Moving replacement allowances

        `replacePreemptionVictims()` shares any replacement budget supplied by
        the caller across all displaced routes and starting points. Without
        one, it adds no stage-specific state limit. The proof deadline and
        individual search limits still apply. A fixed Takeoff can therefore
        repeat a successful placement proof that took more than 4,000 states.

        The normal placed connection search inherits an enclosing replacement
        allowance or starts one with 32,768 states. In particular, when a sink
        move fails and Moving retries its Fanout at the original placements,
        all occupied alternatives draw from that one allowance. Regression
        5.11 checks this retry separately from the 4,000-state held input.

        `replacePreemptedRoutes()` explicitly allows up to 4,000 states for a
        single binding displaced by a proposed route. A placed input set
        inherits its placement allowance even for a single binding.
        MovingInputLandings::allocate shares one trace allowance of
        32,768 states across an outer Moving Trunk placement's input
        combinations. A nested placement uses 4,000 states. For
        multiple bindings in Moving Trunks the router inherits the enclosing
        allowance or provides 32,768 states when none is active.
        Charge the enclosing move only for consumed states.
        A contested path needs replacement work available at entry, even
        if an earlier preview succeeded. Try to replace the owner's route
        first. If that proof fails, an eligible owner can still move.
        Each displaced endpoint then uses its own normal replacement
        budgets. On return, the caller keeps exactly the states left
        after its proof, including zero. The stage deadline never resets.
        A refused candidate leaves its owners in place and the next candidate
        keeps the enclosing connection deadline.

### 3.4.3. Short placement and direct Landing

        When a short driver placement trace uses an occupied Landing, the first
        fixed retrace checks that arrival and input pin against the live placement.
        If one JUMP connects the driver directly to that Landing and both ends
        belong to the same transit, check its exact SRC and DST together. Otherwise
        try a free Takeoff within the placement trace's STEP depth. If the placement
        needed independent replacements at both ends, give other Landings their
        bounded chance to use a free Takeoff. A failed replacement at another
        Landing leaves the original arrival and pin available for this driver
        slot. Recheck them with a replaceable Takeoff at the placement depth before
        searching deeper. The router must prove every replacement before committing.

### 3.4.4. Cutting a completed shared trunk

        When a direct JUMP cuts a completed shared trunk at Takeoff and Landing,
        first check for one bounded replacement between the existing prefix and
        the shared downstream DST. This check uses part of the candidate's
        replacement allowance. Keep each downstream branch leased and verify
        every complete path before publishing the new transit.
        The first replacement edge claims the retained origin DST before the old
        compact departure releases its lease.

        When a cut leaves a downstream fanout attached to the displaced route,
        reconnect the first surviving branch point after the cut. Keep the
        remaining fragments and all dependent branches leased. For a branch
        inside a Crossbar, retain the path from its incoming DST. Count the
        retained path's Tile visits when checking each possible replacement.
        A branch that depends on the missing connection cannot supply its own
        replacement. Search from the intact prefix or an independent branch of
        the same output. If no replacement works, reject the preemption without
        changing the tree. Regression 3.17 covers both outcomes.

### 3.4.5. Deeper sibling replacements

        The replacement trace estimates the minimum remaining JUMPs from the
        current Tile and each proposed arrival. It skips continuations that
        cannot fit the depth of this pass. The estimate uses the device's
        maximum JUMP spans without walking backward from the sink.
        When one or two JUMPs remain after a proposed arrival, check the loaded
        outgoing Tile connections for a direct JUMP or, with two remaining,
        a path through one intermediate Tile. Skip a proven miss at this depth
        and keep the candidate eligible for deeper passes. If the topology
        is unavailable, let the ordinary trace decide.
        A wider retry applies only when the held limit exceeds the ordinary
        limit and a rejected JUMP fits the wider bounds. The retry shares
        the replacement proof's timer. Siblings that contain the same physical
        prefix share the completed search depths for that prefix at each width.

### 3.4.6. Publishing replacements and retaining owners

        After every proof succeeds, publish complete replacements, transfer shared
        claims to surviving bindings and release claims with no owner.
        When the replacement uses a sibling, that sibling can take over the
        intact driver path to its fork. Reject a replacement that would remove
        another surviving branch's departure node. A logical input sharing the
        same physical input pin can follow its owner's replacement when the pin
        stays fixed. Update that fork during publication and leave the pin lease
        with the owner. Tests 3.3 and 3.17 check both ownership transfers.

#### 3.4.6.1. Prove a replacement for occupied Landing

            Moving Trunks checks the compact Landing entries first. When those
            fail, localSearch() walks backward from each mapped input through
            JOINTs and intermediate LOCALs in increasing depth order. Each
            intermediate node consumes one level of the enclosing trace's
            current depth. The trace can try longer Landings when STEP grows.
            The occupied search budget and the search deadline still apply.
            The two JOINT fields in a compact fragment only describe its encoding.

            For a longer Landing, the placement trace and fixed retrace retain
            each directed edge from the DST to the input. Check the owners of
            all occupied nodes along that path and recheck pin reservations
            before committing the replacement. A rejected attempt must restore
            the occupancy view for every node it temporarily cleared.

            When a request has its own free arrival, it can use an occupied Landing
            JOINT after proving a replacement to the owner's existing input LOCAL on
            the same Crossbar. The owner's mandatory pin reservations still apply.

            For both Landing and Takeoff, try to reroute the owner at its
            current placement first. When that fails at an endpoint, the
            first Moving pass may request a second pass with child moves.
            A conflict on the owner's input can call moveSinkAndReconnect().
            A conflict on its output can call routeWithDriverMoving().
            Protect cells already held by an enclosing move.

            Keep the proposed route reserved while reconnecting the owner.
            The recursive call must finish the displaced connection and the
            other connections affected by the placement. Restore the old
            placement, paths and leases if any connection fails. The parent
            can still roll back a successful child if it rejects the route.
            All of this work stays on the current call stack.

#### 3.4.6.2. Resume Takeoff after rejecting a replacement

            If an owner cannot be reconnected during a held trunk search, keep its route
            and return to the active Takeoff search. Skip the rejected path within the
            remaining allowance. Compare typed arcs by their directed nodes and resolved
            JUMP because the compact Takeoff can record extra fragment fields. A compact
            transit and a sequence of directed arcs describe the same path when the
            ordered nodes, Tiles and resolved JUMP match. A different continuation stays
            eligible.

### 3.4.7. Continuing after placement rejection

        Moving Trunks uses the same candidate continuation for the current driver
        site and new placements. A direct backward arrival, a joined Takeoff, or a
        retained first arrival can reach that continuation. The fixed-site retrace
        proves occupied endpoint replacements while its own search is active. A
        refused replacement returns to another path within that allowance. If the
        fixed retrace exhausts its paths, the enclosing trace resumes at its reached
        driver candidate. An open search and a fixed retrace both advance
        to the next Takeoff after a callback refuses the current one.
        During one fixed placement, a failed occupied Landing excludes its DST.
        A failed occupied Takeoff with a free Landing excludes its SRC.
        These exclusions stay local to that placement.

        A reverse trace can visit a Tile before and after a rejected move.
        Recheck each cached slot before probing its Takeoff or local route.
        Once the search excludes the original placement, restoring that placement
        on rollback must leave it excluded. Other slots in that Tile remain eligible.

        For a rejected driver slot, MOVING_DRIVER_REJECT records the Tile,
        slot and whether installation or reconnection failed. When a child
        connection fails, MOVING_TRUNK_REJECT reports that connection's
        failure. A separate search_stop field records why the parent stopped
        trying other placements if the two reasons differ.

### 3.4.8. Free scans and held sinks

        The placement scan and fixed retrace each keep separate free
        and occupied search allowances across driver placements for the same sink.
        For a movable driver feeding a sink held by either Moving stage,
        share 32,768 free placement states across all Landing entries and
        passes. Limit the occupied placement scan to 8,000 states. When
        trying an occupied Takeoff with a free sink arrival, use at most
        half the remaining placement states so the search can also try
        occupied Landings. Share 65,536 occupied retrace states across
        reached driver positions. This leaves
        the enclosing call time to try another sink position.

### 3.4.9. Occupied retrace exhaustion

        When both endpoints can move and child moves are enabled, a driver
        slot reached through an occupied Landing may spend up to 32,768
        states of the shared occupied retrace budget. Keep the rest available
        to the enclosing backward trace. Charge only the states actually used.
        A refused replacement at one slot does not rule out another slot,
        even in the same Tile, because its output can reach other SRCs.

        Check the remaining occupied retrace states both before entering a
        Landing scan and inside the trace after trying a driver. Once these
        states run out, stop trying new sites that need this retrace. Free arrivals, fixed-driver
        proofs and separate occupied Landing probes can use their own allowances.
        When both fixed-position scans are exhausted, stop the current search
        for new driver positions. Later placement scans can still accept a
        direct free JUMP because Moving can revalidate it after packing without
        running a fixed-position search. Check the actual path before installing
        the driver, including when the Landing extends into another Tile.

### 3.4.10. Starting again from new Landing

        Moving the sink starts a new search at its new Landing.
        When the driver has a complete source exit or the input retains a route
        prefix, check the existing site before relocating the driver. Normally
        the free and occupied scans each get the initial 4,000 states. If the
        enclosing move holds the sink and the input driver can move, give the
        occupied scan up to 65,536 states before relocating that driver. Even
        a driver with few sinks may require moving its own input drivers and
        reconnecting their Fanouts. A rejected replacement can leave another
        Landing available at the same placement.

### 3.4.11. Probing the current driver site

        When probing a movable input driver at its existing site, first try
        a replaceable Takeoff toward a free Landing. After a refusal try
        one more path. If both paths fail, use the remaining occupied states
        to check other Landings, including those that need a replacement.
        This leaves all 32,768 states available to find the first candidate.
        Each replacement must still succeed before the router can take a lease.

### 3.4.12. Small unpacked driver groups

        The backward trace uses STEP for both small and large driver groups.
        Keep the free scan and the individual replacement proofs at 4,000 states.
        A fixed or held group still gets only the initial scan allowances.
        If the proof fails, start the full driver search.

### 3.4.13. Moving depth and rollback

        Each new driver or sink search starts with 15 placement trials.
        Each proposed slot consumes one trial before fixed retracing. Restoring
        the routes after rejection leaves that trial spent. After 15 trials
        the search can still route between fixed endpoints.

        A child starts with all 15 trials even if its parent just spent the last
        one. When the child returns, the parent resumes with its own remaining
        count. Restarting the search with child moves enabled gives the new pass
        all 15 trials. The outer move can renew the connection timer once
        when it enables child moves, independently of search roots (section 7).
        STEP controls path length separately from the placement count.

        The enclosing move saves each affected route and placement before
        its first change. A nested move protects its own entry state and that
        of its parent. If reconnection fails, restore the original placements,
        route bindings, fragments, Tile registrations and leases before trying
        the next candidate. No unfinished connection goes to a queue.
        In both passes, a rejected driver placement can leave the original
        driver in place while Moving traces the sink. A failed driver input
        alone does not rule out that direction. The sink starts with all
        its trials even when the driver spent its last one. Test 7.116
        repeats the move with one trial per search and requires the sink
        and its other input source to move in the second pass.

        Nested searches for the same connection share its active request.
        Save the length of that request's cut list before each move.
        On rollback, remove only entries appended by the rejected move.

        A Const net can serve many unrelated Tiles. Before moving a driver,
        save local paths on both the old and proposed resource Tiles and their
        attached Crossbars. The cell and its input route can have different
        coordinates. If a later edit needs the full net, add the remaining
        paths without overwriting the ones saved before the first trial.

        Generated source passthroughs can survive a rejected placement.
        Save the previous source lookup in each enclosing move before changing
        it. On rollback, restore that lookup along with the bindings and remove
        entries first created during the rejected move. A
        restored binding can therefore name the original output while the
        next task names a passthrough. When replacing that output, use
        `rtl::sameRouteSource()` for both unrouting and retargeting. Keep the
        binding ID so the new path replaces the released path for that input.
        A retry that reuses a passthrough can skip retargeting. If the exact
        binding is missing at attachment, check the upstream pins. When the
        route starts at the original LUT, also follow the sink pin to its
        generated output. Check that both outputs resolve to the same driver
        pin before looking up the generated output's binding. Reuse a unique
        unfinished binding with the same net, sink, sink port and route name.
        Keep its ID and leave completed routes alone. Regression 8.196 checks
        that the switch back to the earlier output leaves one record for I0.

        Moving also compares each incident task with the connection that
        triggered the move. The original driver and its generated output can
        identify the same sink pin on the same branch. Skip that connection
        after installing its route, even when the stage still names the old
        driver. Otherwise the second request can branch from its own terminal.
        Keep other input pins on the same sink as separate requests.

### 3.4.14. Retained Fanout proofs

#### 3.4.14.1. Check placed Fanout before extending a retained prefix

            For a moved input with a retained prefix, check the placed component before
            continuing from the old tip. A completed disconnection check leaves the
            immediate and occupied approaches available before trying driver relocation.

#### 3.4.14.2. Try alternate mapped outputs and backward proofs

            If the placed Fanout still needs a separate Takeoff, include each usable
            LOCAL mapped to its driver pin. For a distant connection between two mapped
            Crossbars, try a bounded backward proof before the deeper Forward trace.
            This proof uses the remaining placed search allowance and keeps both
            endpoints at their current positions.

### 3.4.15. Fixed-sink Fanout bounds

        Fixed-endpoint Fanout branches reverse search within five Tiles of the mapped sink.
        Landing keeps the selected Forward branch as the origin for its overshoot checks.
        Landing probes share one expansion allowance across the candidate branch
        points in a Fanout attempt. Each fixed-endpoint approach can spend up to one
        hop's expansion allowance. The scheduled Fanouts stage tries up to 64
        branch and target pairs before calling Moving destinations for the active connection.

### 3.4.16. Sharing work across eligible pairs

        When several pairs are eligible, the first pass shares half of the
        Landing allowance and caps each pair at one hop's work. The remaining
        work is available to the pairs that reached their first-pass limit.

#### 3.4.16.1. Check free predecessors for disconnected movable sinks

            For a movable sink with one mapped Crossbar, first check whether any free
            predecessor reaches one of the Fanout starts. A complete disconnection proof
            leaves a smaller allowance for occupied Takeoff and Landing before Moving.
            The component check and the branch attempts use the same allowance.

#### 3.4.16.2. Share the Landing allowance within a retained tree

            A Moving connection with fixed endpoints shares the same allowance across its
            Landing probes within its retained tree. Each forward start receives an
            equal share of the work left for the untried branches. Hitting that share
            ends the forward trace from the current branch. Unused work carries
            forward to the remaining branches. An eligible occupied Landing proof can
            use the states reserved for it after the free probes spend their share.

### 3.4.17. Proving occupied Takeoffs

        When a sink placement requires an occupied Takeoff, Moving checks the
        requester path and tries to reconnect its owners at their current sites.
        If that fails, the placement is still worth trying when every owner can
        be considered for a child move. The placement search discards its path,
        so it leaves all owners in place. Only the fixed retrace can move them.
        It must reconnect every displaced owner before accepting the route.
        A failed move restores the owners and their routes. Regression 8.185
        checks both rollback and the number of child moves on success.
        Speculative suffixes from the same physical Takeoff JUMP share one Moving trace
        allowance for replacement expansions. All speculative suffixes in the placement
        scan share two such allowances. When one JUMP exhausts its allowance, the scan
        can try another while shared work remains. Direct Landing and the
        fixed-placement retrace keep their own proof budgets.
        During the fixed retrace, fastSearch checks the complete path before
        returning success. If that path prevents the owner from rerouting, the
        same search can try another path from the same Takeoff to the fixed sink.
        These alternatives share a fresh replacement budget with the same
        per-JUMP and per-scan limits as the placement search. Regression 7.53
        checks that the owner can use the straight path while the sink takes a detour.

#### 3.4.17.1. Reserve budget for a second Takeoff at the placed driver

            A second Takeoff from the
            driver's existing output has its own Landing allowance and can still
            complete the Fanout before Moving considers relocation. When a Takeoff cut is
            eligible, the placed-driver search reserves part of this allowance for the
            occupied exit. Exhausting the free share ends the free trace and allows that
            occupied Takeoff proof to run. Each first anchor
            from the mapped driver has one hop's expansion allowance during Moving
            Trunks and for Moving Fanouts, including inside a parent move. The same
            allowance applies to each first JUMP from a retained branch during a bounded
            Moving probe, including inputs whose sink is held by an enclosing move.

### 3.4.18. Takeoff work for nearby and moved drivers

        When preemption is disabled and the nearby driver has a free seven-Tile exit,
        give its first arrivals up to 1,000 states from the reserved driver work
        before the deep retained scan. The shallow retained checks run first.
        For a placed Takeoff, a short Forward pass spends only part of each anchor's
        allowance before the deeper trace. Both passes use the same root timer.
        When reconnecting a Fanout from a moved driver, its short and deep occupied
        Takeoff passes share 4,000 states for each search from the retained tree or
        the driver if the sink can move and every start is outside the short placement
        corridor. The free placed probe has its own 4,000-state limit. Moving can
        then search for a new sink placement.

        For a Fanout whose driver is more than ten Tiles from the mapped sink,
        the placed probe shares two hops' search allowance across the driver's
        first anchors when relocation is available.

### 3.4.19. Driver fallback after Landing

        When the free Landing component reaches its work limit, a distant mapped
        driver with a free seven-Tile Takeoff can use its reserved work before the
        deep retained trace.
        When the retained search finishes, its unused share stays available to the
        driver. This leaves more of the connection deadline for the sink move and
        for routing its affected inputs and outputs in the same recursive call.

### 3.4.20. Moved inputs and register arrivals

        For a single moved register, check which LOCALs the current arrival can
        reach before packing any position in its mapped Crossbar. Skip positions
        whose input has no path from that arrival. A reachable position still
        needs legal packing and Landing under the live leases.
        A moved input with one mapped Crossbar and a retained prefix first checks
        an immediate continuation. When its distant driver also maps to one
        Crossbar, a bounded backward search tries the placed Takeoff before
        deepening the retained trace. Both approaches share the Landing allowance.

### 3.4.21. Unrouted drivers and displaced trunks

        When a moved driver has no routed exit and preemption is enabled, try
        the occupied Takeoff before moving the sink. Keep the 32,768-state Forward
        limit for this search at the current placements. Prove
        every displaced route under a shared limit of 65,536 replacement states.

#### 3.4.21.1. Widen arrivals for remote displaced trunks

            For a remote displaced trunk, use the remaining Landing allowance for
            wider first arrivals when the placed Forward trace fails.
            A displaced trunk with endpoints six to ten Tiles apart also tries the
            bounded Takeoff if its mapped output has a free first JUMP that needs
            the seven-Tile allowance.

#### 3.4.21.2. Try sink relocation without repeating the placed search

            If this fails, Moving can relocate the sink in the same call. Do not repeat
            the same placed search after a failed relocation.

### 3.4.22. Protected drivers and displaced outputs

        A recursive input with a protected driver and a displaced output with a
        protected sink use the bounded placed Forward allowance so the parent can
        try another placement. A remote trunk with a held sink can spend that same
        allowance on a free recursive Landing proof within seven Tiles of
        overshoot. The proof ranks typed paths by length and remaining distance to
        the driver. It leaves one quarter of the available work for the source-side
        trace and leases a selected path through the ordinary placed route commit.

### 3.4.23. Bounded Fanout component checks

        A bounded Fanout reserves Forward work for the driver Takeoff before trying
        the retained tree. Moving can skip deeper retained branch searches
        after exhausting the sink's reverse component with no path to a branch.
        The component includes eligible occupied compact Landing entries.
        With preemption disabled, a completed component that reaches neither a
        branch nor the mapped driver lets Moving proceed directly to sink relocation.
        An incomplete prefix may end at a free arrival. If the arrival is occupied,
        Moving keeps it only when its registered owners share the prefix's physical
        driver. Otherwise Moving considers the earlier source-connected branches.

### 3.4.24. Returning from a placed trace

        During Moving, the placed trace returns to its parent frame when Landing
        fails within five Tiles of every mapped sink.
        After the direction switch, reverse Landing keeps the configured overshoot
        bounds from the original Forward start to the mapped sink. The same limit
        applies to each JUMP in the suffix.

### 3.4.25. Destination placement and retrace budgets

        The Moving destination placement scan and the fresh forward search to a
        packed destination share the same depth rule and deepen only after
        checking the exits at that limit. If the old sink is far away, an
        open placement can still succeed nearby. Check nearby depths with
        STEP one before the first STEP based on the old distance. The old
        position still guides the angle throughout the trace. For a nearby
        sink use its ordinary STEP sequence directly.
        The fixed search uses the mapped Crossbar for the target
        when there is a single mapping. Retrying the old heading changes exit order
        within the fixed sink's hop and overshoot bounds. Each JUMP in the placement
        scan narrows the range of destinations allowed by the fixed search's
        overshoot bounds. The production limit is 22 Tiles on each axis.
        Test 7.115 checks a path that crosses 18 columns to the west, then
        returns 18 columns east to the only reachable sink placement.

#### 3.4.25.1. Prune destinations before deepening

            Before deepening, intersect that range with the rectangle
            bounding the Crossbars attached to packing resources. The first occupied
            Takeoff JUMP also narrows that range before its suffix is searched. The scan
            abandons a branch as soon as its JUMPs exclude every destination.

### 3.4.26. First-anchor and nearby Takeoff proofs

        Shallow placement and retrace probes bound the work at each first anchor
        before trying another exit from the same branch point or driver.
        The deep placement search and the deep packed-sink retrace first give
        competing JUMPs their bounded work. If that pass fails after a JUMP hits
        its allowance, resume at the affected depth with the states and time
        remaining on that root.
        Increase the pass depth when an eligible branch reaches the depth limit
        with search states remaining.
        For nearby endpoints in Moving Trunks, the first Takeoff scan can check up to
        two more physical JUMPs from an arrival six to ten Tiles from the sink.
        The first JUMP can exceed the usual five-Tile margin for this short proof.
        These checks use part of the shared Landing allowance before deeper
        Forward tracing. If compact reverse Landing fails at a long anchor with an
        available LOCAL exit, the short probe can follow that typed exit Forward.
        When a free Takeoff to an exact DST has more than one full hop
        of search work, its short probe may check up to 64 predecessor
        states before tracing deeper. Smaller shares go to the trace itself.
        A closed component that excludes the driver LOCAL rules out that join.
        An incomplete check leaves the join eligible under the same root budget.

### 3.4.27. Limits on two-JUMP proofs

        It shares the active anchor's Tile visit and uses the same two-JUMP limit.
        Its last JUMP must enter a mapped sink Crossbar. A two-JUMP reverse proof
        also screens relays within five Tiles of either endpoint. The deeper placed
        Takeoff search uses the usual margin and gives each free or occupied first
        anchor up to one hop's work allowance before trying another exit from the
        driver or retained branch point. Each path uses the same hop limit as
        fixed-endpoint Basic routing.

### 3.4.28. First occupied Takeoff and placed search

        The first occupied Takeoff pass checks compact reverse Landing and typed
        entries from the screened short arrivals. The deeper pass also searches
        longer LOCAL and JOINT terminal chains. When an occupied Takeoff lands at an
        anchor that can leave through a free LOCAL, the deeper pass screens up to
        three JUMPs to find an exact sink DST. This uses the same state allowance.
        For a placed Moving connection,
        both passes respect the forward corridor from the occupied Takeoff to the
        sink, including after the direction switch.

### 3.4.29. Forward entry and search counters

        Basic starts, retained continuations and Fanout branches enter the forward
        trace. Moving selects the direction that reaches the endpoint it can relocate.
        `ROUT_SEARCH_STATS` counts forward and backward transit, direction joins,
        and moving placement searches.

### 3.4.30. Moving and recursive packing

        **Moving.** Moving Trunks finds Landing at the original or a nearby sink,
        then traces backward to a routable driver placement. A forward JUMP crossing
        the fixed input's coordinate on either axis may go at most five Tiles past
        it. Check this before testing the next driver placement or Crossbar.
        If replacement for occupied Landing fails, restore the rejected driver
        placement and try an eligible sink placement before trying more driver
        positions. Moving Destinations traces forward to a routable Fanout sink placement.
        Select a legal cell packing position along the trace before trying its other inputs; do not run broad input/output routability searches to approve a position.
        Then recursively route or move the input drivers. Keep both endpoints of a
        completed enclosing connection in place during unrelated nested moves.

### 3.4.31. Completed outputs and feedback

        Before relocating a sink, check its cluster's completed outputs. If one
        already drives an input of a cell held by an enclosing move, preserve that
        connection and let the caller try another driver position. Otherwise each
        driver placement could inherit the same disconnected output between two
        unchanged endpoints. For direct feedback to the triggering driver, the
        sink can move and reconnect both directions in the same call. Once that move
        completes the trunk and its incident connections, return success from the
        active driver placement.

#### 3.4.31.1. Keep held feedback with the enclosing call

            If the feedback driver is already active, leave its input Landings
            with the enclosing call. When installing an occupied Takeoff recursively,
            only the search that registered the driver may remove that registration.
            A recursive request to relocate that driver can only use its current site.
            Share 32,768 free states and 65,536 occupied states across its Landings
            before returning to the enclosing placement search. Regression 8.127
            checks the free scan with either the sink or both endpoints held.

### 3.4.32. Displaced inputs and outputs

        When a driver stays at its current site, its input can also be a displaced
        output of a move still reconnecting inputs on the call stack. Match the
        net, endpoints and ports against that move's outputs. Leave this feedback
        connection to the enclosing move, which must reconnect the output before
        returning success. Moving the driver itself still requires all its inputs.
        Preserve the checked physical source when reconnecting a displaced output
        after merging cut outputs, displaced bindings and pending tasks. When
        placement rehomes a generated endpoint, its relocated output supplies the
        Takeoff for the reconnection. This also applies to feedback into the held driver.

### 3.4.33. Physical outputs in nested moves

        An input reconstructed during a nested move keeps the physical output of a
        driver held by an enclosing move. Its placed reconnection can prepare the new
        sink endpoint and reuse any existing source passthrough.

### 3.4.34. Deadend marks and direction filters

        **Deadends:** each Tile has persistent, symmetric `CBState::src_deadend` and `CBState::dst_deadend` masks, separate from occupancy.
        Only `TraceRouteForward` writes SRC marks; only `TraceRouteBackward` writes DST marks. A mark requires every eligible SRC in each next Tile, or every eligible DST in each predecessor Tile for reverse tracing, to be persistently marked already. An empty eligible mask also qualifies. Occupancy blocks a hop during the current search, but leases can be released when a recursive branch returns or by later preemption; occupancy alone cannot prove a deadend that must never be rolled back.
        Forward searches filter SRC deadends. Backward searches filter DST deadends.

### 3.4.35. Node masks and active paths

        Crossbar connectivity, occupancy and deadend masks use one `CBNodeState`
        type. The owning table or Tile field identifies the node role.

#### 3.4.35.1. Translate topology nodes to dense search IDs

            `fastSearch()` and `localSearch()` use the same selected
            bank width when iterating typed candidates. In the 256-bit case, the
            in-bank ID is a one-byte `CBNode`. Each Crossbar stores jump geometry by
            DST/SRC bank number for angle ranking. The searches translate candidate numbers
            from device topology into dense search IDs and translate selected nodes back
            for lease checks and saved routes.

#### 3.4.35.2. Preserve traversal order and clear active paths

            `localSearch()` walks the Crossbar in either direction. It considers
            LOCAL and JOINT paths in every direction, including alternative paths
            after a visitor rejects an exit. For a trace between Tiles, `fastSearch()`
            ranks the eligible JUMPs by angle. The reverse search keeps its node
            masks active through the next Tile and clears them on return so sibling
            paths can reuse those nodes.

### 3.4.36. Terminal and moving exceptions

        A marked jump may be used when its next Tile is the destination routing CB and the connection finishes there without another jump. A resource Tile and its mapped CB refer to that same destination.
        Source and Destination moving keep a free next hop for transit even when its Tile cannot host the cell; extend the prefix/suffix without a placement attempt there. Skip an occupied or deadend exit when its next-hop Tile cannot host the cell. An eligible next-hop Tile permits an endpoint attempt, subject to normal ownership and preemption checks. Reverse Moving applies the same rule to DST exits.
        Completed-path validation checks ownership and reservations without rechecking deadends. Lease restoration, unrouting, and preemption dont remove deadend masks.

### 3.4.37. Packing clusters and output checks

        **Packing cluster:** cells that must stay together because of dedicated connectivity. A proposed position must satisfy resource, connectivity and shared-control rules.
        `routeOutTry()` checks local output takeoff availability, not complete routes to downstream cells.


## 3.5. Preemption (test family 5)

    An occupied Takeoff or Landing can be used when the routed requester
    and replacements for every affected physical binding can coexist. Check
    protected routes, the requester's own tree, packed input reservations and
    each affected lease. Preserve surviving source-connected prefixes and
    any sibling route that needs them.
    During occupied Landing, reuse a refused ownership preview for the same
    incoming SRC and terminal path across retained approaches to that input.
    For a reverse approach, keep temporary path marks separate from the live
    leases so the replacement proof can run at the retained DST. A refused
    proof continues the same reverse search with its remaining work.


    Prove the requester's entire connection and every affected

### 3.5.1. Replacement depth and visit limits

        owner's replacement before changing any existing route. A requester may
        claim an occupied endpoint only after those proofs succeed. A rejected
        candidate leaves routes and leases intact. Continue through the
        requester's remaining candidates. Replacement search tries STEP depth
        passes and preserves stack space for unwinding the active typed path.

#### 3.5.1.1. Shallow replacement search and reachability

            Try up to eight JUMPs from each retained origin before deepening the
            replacement search within its remaining state budget. Use the physical JUMP spans
            to skip origins that cannot reach the sink within that depth.
            For ordinary Fanouts, measure reverse reachability within the active
            retained origin's JUMP bounds. Origins with the same bounds can share
            that measurement.
            Check for a usable first JUMP before measuring reverse reachability in
            the wider corridor.

#### 3.5.1.2. Tile visits in replacement suffixes

            Count visits in the retained prefix before tracing the replacement suffix,
            so the search rejects a fourth Tile visit before following it.

### 3.5.2. Retained DST retries and bridged SRCs

        A retained DST on a different Tile from the input may retry within seven
        Tiles of overshoot if the ordinary proof excluded a free JUMP at that limit.
        Both corridors use the enclosing connection and stage timers.
        Before constructing a LOCAL or JOINT path to a bridged SRC, check
        whether a JUMP from it can continue within the remaining depth and leases.
        A rejected SRC consumes that departure for this scan. Continue with
        the next eligible SRC in angle order.

### 3.5.3. Single-victim and paired Landing

        When a proposed Landing cuts the sole victim at its input Crossbar,
        check that its input can still reach a retained origin or a free DST
        through local predecessors. Include the leases released by the cut and
        exclude the contested nodes. A closed predecessor graph rules out the
        terminal before tracing the requester's approaches. An incomplete check
        leaves the terminal eligible for the complete replacement proof.
        The complete proof can repeat this check with the requester's exact leases
        included, before tracing a replacement from any retained prefix.

#### 3.5.3.1. Paired cuts through transit JUMPs

            When paired Landing cuts a transit JUMP during Moving Trunks, including a
            call inside a destination move, first try a bounded detour to the exact DST
            where the affected routes rejoin their retained tails. This proof applies
            to a single route and to branches that share the affected segment. Reserve
            all nodes in the requester and the common prefix while proving the detour.

### 3.5.4. Shared-return detours

        For one affected route, use the ordinary JUMP depth bound within the
        reserved return allowance.
        With complete reverse JUMP topology, check predecessors of the exact
        retained DST before a deep return proof. Skip that proof if the
        predecessor component closes without reaching the retained origin.
        A bounded check that runs out of work leaves the forward search eligible.
        Keep the downstream leases and publish the detour after every affected route
        passes the visit checks.
        Count the retained tail's Tile entrances before tracing the detour. A JUMP
        that would exceed the visit limit for any affected route leaves the search
        free to try another return to the same downstream DST.

#### 3.5.4.1. Shared returns for occupied JOINTs

            The same shared-return proof can replace a transit segment when the requester
            uses one occupied Landing JOINT. Reserve the full requester and reconnect
            all owners to the existing downstream DST before transferring the JOINT.
            When a destination move holds the requesting input, this proof can also
            reconnect a single transit owner to its existing downstream DST. The route
            keeps its original tail if the detour succeeds within the replacement budget.

### 3.5.5. Held Fanout ingress and corridor proofs

        If a held Fanout's free ingress is disconnected, Moving Destinations can
        check a free arrival through an occupied Landing JOINT at the placed driver.

        When an enclosing trunk move holds either Fanout endpoint and the free
        ingress check rules out its forward trace, the placed driver can still try
        the occupied final JUMP using its reserved Landing work. This search
        keeps both resource positions and proves every incumbent replacement
        before the Fanout takes the paired leases.
        For a held input trunk without a retained route, a failed placed Takeoff
        can also check paired Landing. First verify that the free input component
        is disconnected, then run the bounded proof at the existing endpoints.

### 3.5.6. Typed predecessors for remote held trunks

        For a remote held trunk, free typed predecessors of the input can expose
        an occupied JOINT beyond the compact Landing paths. After the free
        probe fails, examine those JOINTs under the remaining Forward state allowance.
        Permit one occupied JOINT per candidate path and keep other leases and
        packed reservations in force. Transfer the JOINT only after the complete
        requester and its incumbent replacements can coexist.

#### 3.5.6.1. Occupied interior JUMPs for held trunks

            If a remote held trunk still has no free route, consider a paired
            JUMP observed during the forward trace. Use only the Landing
            work left by the ordinary search. Check both leases and all live owners
            at the reached JUMP and keep the requester and the replacement on their
            existing endpoint placements.

### 3.5.7. Retained reverse search and work bounds

        For a held Fanout input in Moving Trunks, the retained reverse search can
        start before an eligible occupied final JUMP after the short approaches
        fail. Keep that exact JUMP in the terminal suffix and bound the search for
        free preceding JUMPs. Validate the entire suffix against the sink corridor
        and prove the incumbent replacement before committing the paired cut.

#### 3.5.7.1. Estimating the remaining JUMPs

            For a retained arrival in the owner's input Crossbar, try exact local
            Landing first. The forward replacement search checks the proposed leases,
            packed JOINT and LOCAL reservations, overshoot and Tile visits as it proceeds.

            `ReplacementDistances::estimate_minimum()` computes a lower bound in constant
            time. On each axis, divide the remaining Tile distance by the largest
            physical JUMP span and round up. Take the larger of the two counts because
            one JUMP may advance on both axes. A zero span prevents travel along that
            axis. Without verified routing Tile spans, any different Tile is at least
            one JUMP away. Each proof computes two reciprocal scales once. The recursive
            check uses integer multiplication and rounding, with no division, routing
            states or lookup tables.

            Skip the current node if its estimate exceeds the remaining depth. A
            proposed JUMP uses one unit of depth, so its arrival must have an estimate
            strictly below the current depth. A branch excluded by depth can still
            participate in a deeper STEP pass.

            To check the final JUMP, use the exact retained DST for a downstream
            fork. For an input LOCAL, use backward `localSearch()` once per suffix
            to find every available DST that can reach it. Apply the proposed releases,
            requester leases, earlier replacements and packed input reservations.
            Reaching another DST in that Tile can still help on a deeper pass.

            Where the reverse topology covers the entire search, read `src_by_dst`
            for those arrivals and keep the Tiles with an available departure SRC.
            Before deepening an off-Tile replacement, reject it if no departure
            remains. Same-Tile routes can still use a local connection.
            With one JUMP left, the route must be on one of these Tiles. With two
            left, it can also reach one through a directed neighbor. Without complete
            reverse topology, skip this Tile check. The recursive search still
            validates every selected arc, lease and visit before publication.

            Within one origin's forward search, remember the depth already explored
            from a DST under the same leases and overshoot. Discard a failed result
            if it depended on an active Tile visit, a complete path check, or an
            interruption. A deeper search can revisit a DST that reached a depth limit.

### 3.5.8. Retained origins and replacement depths

        Try retained origins, previously proved replacements and surviving sibling
        branches at STEP depth limits of two, six and twelve before the full
        search. Each intermediate LOCAL or JOINT uses one level, as does each
        JUMP. For a remote origin, add the minimum Landing depth under the
        projected leases to the lower bound on the remaining JUMPs.

        At depth twelve share the available states across the origins tried
        at depth six. Otherwise an early origin can leave the remaining
        branches untested, as in regression 8.131. Keep an interrupted depth
        eligible for the full search. Resume at the next depth only after a
        completed pass under the same bounds and leases. All passes share
        the replacement state budget.

        Before deepening an off-Tile replacement to an input LOCAL, check
        its incoming component under the requester and released route leases
        when the reverse topology is complete. Reject an origin only if the
        component is exhausted without reaching it. A bounded check that
        reaches its limit leaves the origin eligible for the forward proof.

### 3.5.9. Arrival pruning and exact local repair

        The final retained DST can be on the sink Crossbar while an earlier
        retained DST still needs the wider corridor.
        When a single complete route owns the cut Landing JOINT, a retained DST on
        its input Crossbar can retry under wider bounds if its prefix already left
        and returned to that Crossbar. The input LOCAL and Tile visit cap still apply.

### 3.5.10. Sharing proved replacements

        A replacement that uses a surviving branch shares its source-connected
        prefix and owns its new suffix.
        A proved replacement from an earlier retained prefix can feed both logical
        inputs when they share the same physical input, driver and preceding route.
        A victim with a different input can also branch from the proved replacement
        when its retained route shares the earlier prefix from the same driver.
        Before searching those branches, try depth two from the victim's own
        retained route. Resume at the next unsearched depth if a longer search is needed.

### 3.5.11. Publishing replacements and held endpoints

        Publish all proved replacements in the requesting call, then release old
        nodes which no route uses. If a replacement search fails, reject that
        candidate and continue the requester search.

#### 3.5.11.1. Refused cuts and occupied budgets at held endpoints

            When Moving holds both endpoints, try Landing through different occupied
            resources before searching another approach to a refused cut. This order also
            applies when the refused route needed a Takeoff cut. The caller can
            still retry that cut after exploring the other entries.
            For a Fanout with both endpoints held, share 8,000 occupied search states
            across the Landings. The enclosing move needs time to try another site
            when this placement fails. A caller that supplies its own occupied probe
            allowance keeps that allowance. The free search is unchanged.
            If a nested Moving Trunks call holds the sink, continue the search at
            the existing driver within the remaining scan allowance after a refusal.




## 3.6. Fanout seed and branch management (test family 6)

    `RouteFanouts.cpp` owns Fanout seed tracking, branch selection, branch retries, and reuse of completed sink inputs. `RouteDesign.cpp` dispatches the routing stages.

    Each non-Moving connection starts with 15 task levels. When a Fanout
    attempt shortens the retained branch, the same task can continue from
    its new end one level deeper. The first attempt counts as level one.
    A new child connection starts with all 15 levels. Its return leaves the
    enclosing count unchanged. STEP limits the path within each attempt.
    The three-visit rule counts entries into one Tile on the active path.

    When a retained DST is already on the sink Crossbar, Fanouts can check
    for a free return before preemption. It does this when immediate Landing
    needs occupied JOINTs or an available SRC can leave the Crossbar.
    It tries five Tiles of overshoot and retries
    within seven if the first pass encountered an eligible JUMP there. Both
    passes share up to 8,000 states from the existing Landing allowance.

### 3.6.1. Fanout predecessor checks

        Before spending the ordinary Fanout allowance, check free predecessors
        inside the bounds of the retained starts. For a held Fanout input in Moving
        Trunks, the Landing check limits a chain of JUMPs to seven Tiles of
        overshoot from the range of eligible starts and the sink. It applies those
        bounds even when each individual JUMP would fit. A dedicated LOCAL that can
        shift the reverse start to another Crossbar leaves the proof inconclusive.

### 3.6.2. Shared replacement budgets

        An ordinary Fanout shares 4,000 replacement states across its cut candidates,
        their owners' retained prefixes, and reverse reachability checks.
        The placed Forward checks in Basic and Moving Trunks use the same allowance.
        Before Moving destinations relocates a Fanout sink, a mapped driver Takeoff
        can use the remaining Forward allowance to try a wider JUMP it already saw.
        For a held Fanout input, use the mapped driver's reserved Forward work
        before the deep retained scan when nearby Landing needed wider bounds
        and the driver is within five Tiles of the sink.

### 3.6.3. Landing and retained Forward work

        When the nearby checks spend the initial Landing work, let the selected
        remote Landing use the remaining work before reserving it for Forward.
        Basic leaves its remaining connection time for Moving Trunks when the
        replacement proof uses up the placed search's states.
        Fanout inputs of a held Moving cell share one placed allowance across the
        replacement candidates for that input. The allowance also applies when the
        retained tree is empty and the input trace starts at the driver.

### 3.6.4. Protected inputs and nearby reconnection

        Bound replacement proofs in the placed reconnection of a protected input
        or output, or when that reconnection precedes endpoint relocation. Share
        the allowance across the occupied candidates of that placed attempt.
        When the placed Forward trace of a nearby moved input fails, or a moved
        input reaches an occupied path, check for a free backward Takeoff. Try up
        to four JUMPs in the five-Tile corridor, then retry within seven Tiles if
        the first check excluded an eligible anchor. Share the Landing allowance.
        When a nested trunk move reconnects a moved output to a nearby sink, try
        free Backward routing at that placement before Moving the sink. Check
        five Tiles first, then use the same allowance for an eligible wider JUMP.

### 3.6.5. Distant trunk departure checks

        After the short backward check, a distant placed trunk can try free first
        Takeoff arrivals within seven Tiles of the driver-to-sink corridor. A later
        JUMP may need the wider bounds even when the first arrival fits within five
        Tiles. Allow up to eight suffix JUMPs and 1,000 states from the same Landing
        allowance before tracing forward or moving the driver.
        In Moving Trunks, check free first JUMPs outside five Tiles first when a
        mapped Takeoff has such a anchor. For a nearby placed driver, check up to
        six total JUMPs under one state allowance across Landing entries. Allow
        up to twelve suffix JUMPs for remote drivers. Other arrivals can use the
        remaining states.

### 3.6.6. Remote held inputs and Fanout placement

        For a remote input held by Moving Trunks, check longer first arrivals
        after the shallow driver placement scan fails and the earlier narrow
        proof saw a free predecessor outside its five-Tile corridor. Use the
        same free state allowance for up to twenty suffix JUMPs in the seven-Tile
        proof. Check whether the physical JUMP spans can cover that distance
        before retrying.

### 3.6.7. Placed Fanout retries

        In both Moving stages, moving the driver can disconnect its other inputs.
        For a remote held input with a movable driver, try a free route between
        the placed endpoints after the shallow arrival check fails. With equal
        overshoot limits, a longer path can stay inside the same corridor.
        With distinct limits, require a wider predecessor. Fixed drivers keep
        their direct Takeoff check. Charge up to 8,000 states across Landings
        to the shared free placement allowance. Give each direction half of the
        placed proof allowance and let Forward use any unspent Backward states. Submit
        a complete route through the same placement checks as any other
        Takeoff. If it fails, continue the placement search in this call.

## 3.7. Moving destinations (test family 7)

    **Engine: direction-driven forward tracing, followed by the same recursive
    Moving Trunks used above.** It operates on unfinished suffixes and uses the
    same persistent SRC deadend mask as other forward searches.

    Trace forward from the driver's mapped LOCAL or a source-connected retained
    branch, aiming toward the original sink. At a reached Landing, check the
    exact packing position, input reservations, and output Takeoffs. Suspend
    the speculative Forward leases while retracing that fixed site. This retrace
    uses the reached path's JUMP count and proves any Takeoff replacements before
    claiming their nodes.

### 3.7.1. Recursive completion and rollback

        Once the trigger route is installed, finish the sink's other inputs
        and affected outputs while the forward trace is still active. A rejected
        placement restores the original routes and cells, including children
        moved during that attempt. Reacquire the speculative path and continue
        at the next slot or JUMP if placement depth remains. The search's
        state, stack and time limits remain in effect.

        When a DST connects only to LOCALs with no free transit exit,
        try other slots on the same arrival. Each rejected placement must
        consume a trial and restore the path before the next slot. A DST
        with an SRC or JOINT exit keeps its ordinary traversal order even
        when that exit is busy. See fpga.destination_input_preemption_component_open
        and 8.192_moving_prefers_sites_with_connected_inputs.

### 3.7.2. Placed prechecks and retained arrivals

        When a placed Fanout has nearby and remote retained arrivals, try the
        Forward suffix before the deep backward search for remote arrivals if the
        nearby return finished within its ordinary allowance. Keep part of the
        existing Landing allowance for that remote search if the Forward attempt
        fails.
        The placed Landing precheck follows JUMPs inside the bounds of the
        available endpoints. A path made of JUMPs must also fit the widest allowed
        overshoot on each JUMP toward its mapped sink. A dedicated LOCAL can move
        the Crossbar where the reverse JUMP search starts. A JUMP behind a dedicated
        LOCAL outside the combined bounds can leave the precheck inconclusive.

### 3.7.3. Separate Takeoff and wider free searches

        For a separate Takeoff from the placed driver, measure the component
        inside its corridor. A resolved LOCAL outside that corridor can keep the
        backward Takeoff eligible after the Forward Takeoff has been ruled out.
        After a retained branch fails,
        check a separate free Forward Takeoff within the mapped driver's corridor.
        Its search must reach the output LOCAL through free resources. Reaching a
        leased retained DST only establishes a possible branch from that DST.

### 3.7.4. Shared wider search for remote held trunks

        For a remote held trunk with no retained route, share the wider free
        search allowance between tracing backward from the input and forward
        from the placed driver. The forward trace uses the work left when the
        backward trace fails. Both traces honor the same Tile corridor, visit
        limits and packed reservations. A free JUMP whose two ends are inside
        the rectangle between the fixed driver and sink may cross back to
        another lane. If either end is outside that rectangle, apply the
        normal overshoot check. A search that can preempt a route always
        applies the normal check.

### 3.7.5. Sink placement and reconnection

        Probe packing along the forward trace for an unfixed sink.
        The fixed sink trace uses at most the hop count already
        proved during placement. After a sink move, first reconnect
        Fanout inputs whose drivers are within the direction switch distance.

### 3.7.6. Second-pass direction switches

        When a backward trunk search switches to forward sink placement and
        those sites require a neighboring cell to move, restart the forward
        search with the original sink heading. Allow neighbor moves immediately
        on this second pass. Starting backward from the last rejected sink
        position can force an input driver to rebuild its entire output tree.

### 3.7.7. Input ordering for candidate sinks

        For Moving Fanouts, check a new sink's other inputs in the signal
        order used when reserving their Landings. Changing that order can
        admit a placement where an existing driver then fails to reconnect.
        In Moving Trunks, rank independent inputs at candidate sink sites
        by increasing free direct DST count. Keep the actual Landing
        lease order unchanged. This ranking avoids spending the check’s
        state budget on flexible inputs before testing a blocked pin.

#### 3.7.7.1. Free DST counts and signal order

            Exclude occupied DSTs and the proposed route from this count.
            Keep the triggering signal first and preserve input order on ties.
            When multiple pins share a signal, retain the original signal groups.
            The count only orders the search. A pin with no free direct DST can
            still use a JOINT, LOCAL or a compatible shared path.

### 3.7.8. Sink packing and placement budgets

        When Moving Trunks tries a sink placement, each packing choice at
        a target Crossbar gets one allowance of 32,768 states to check
        the other inputs against proposed Landings for the triggering pin.
        Free and occupied arrivals spend that allowance together. Once the
        placement has used it, continue with the next packing choice.
        Each fastSearch() root still starts its own timer.

#### 3.7.8.1. Placement near the old sink

            During Moving Trunks, check whether the sink has at least two
            distinct placed signal drivers grouped far from its original site.
            Include unrouted inputs and ignore distributed signals. Measure
            the distance from the original site to the drivers' bounding
            rectangle using the larger axis distance. If it exceeds the
            rectangle's longest span plus twice the direction switch distance,
            aim first at the center of the group. Accept packing sites inside
            the rectangle expanded by one switch distance on each side.
            Use the same per-start allowance as the nearby search below.
            Skip this preference for feedback to the triggering driver.
            If no site works, continue with the usual placements in this call.

            Favor the old site when the sink drives a nearby routed output.
            On a retry, check for routed loads near both the original sink site
            and its current position. This preserves the original preference
            while accounting for short branches built during the first attempt.
            During Moving destinations, also use a preferred site when at
            least two connected inputs come from outside the moving cluster.
            Count the connected inputs of each of their drivers, ignoring
            distributed signals throughout. Aim at the driver with the most
            connected inputs only if it has more than the sink itself. Otherwise
            aim at the old sink site. This helps keep upstream routes intact.
            If every start in the Forward trace is more than twice the direction
            switch distance from the preferred site, first try to reduce the Manhattan
            distance to that site by at least half. Measure from the closest start.
            Divide 32,768 by the number of starting points in this pass.
            Give each start that many states, with a minimum of 200 and a
            maximum of 4,000. Each root counts independently. Keep the usual
            packing and Landing checks. If this pass fails, restore the full
            placement range and try the ordinary search in the same call.

            During Moving Trunks, a sink may also drive an unrouted input
            of its own source. If the original pair is within the direction
            switch distance, first try sites within that same distance of
            the receiver on each axis. JUMPs retain the full overshoot
            allowance during this search. Measure at the packing
            Tile. Apply this preference to free departures, newly connected
            branches and paths after occupied Takeoffs. The first probes
            after occupied Takeoffs use up to 4,000 states from the existing
            suffix budget. Keep the ordinary placement search available when
            no nearby site can complete the move.

            When retracing to a fixed sink, check the one-JUMP options at
            every start first. Keep the usual distance order with up to
            eight starts. With more starts, give the branch that found the
            placement a 4,000-state search before probing the alternatives.
            Aim at the fixed sink, then try the preferred heading if it
            differs. Both searches must reach the same fixed input within
            the JUMP count of the placement trace. If neither succeeds,
            keep the other starts eligible in the same call.

### 3.7.9. Output rebuild order for smaller groups

        When rebuilding outputs of one physical driver with no surviving exit,
        order the sinks by distance from that driver.
        For fewer than 16 outputs during destination placement, check whether
        another ordinary input shares a Tile with its source. Ignore the
        trigger pin and distributed constants. If changing sites would
        separate such an input, keep the distance order.
        Otherwise try sinks that drive at least 16 loads on a port first.
        Preserve distance order within both groups. Testing these sinks
        early leaves the driver free to try a different site before a
        sibling has moved, even when a remote input needs reconnecting.

### 3.7.10. Local Landing before incoming JUMPs

        When a fixed driver shares a resource Tile with a movable sink, check
        for local Landing at the current sink position and at other legal
        positions on that Tile before walking incoming JUMPs.
        When free Landing exhausts without an ingress at a movable sink's
        only mapped Crossbar, check another legal position on the same resource
        Tile for free Landing before starting occupied endpoint proofs.

### 3.7.11. Packed sink input checks

        For a packed trunk sink candidate, first check whether each other input
        can Ground on its own. Reject a candidate with a disconnected input before
        trying combinations with the triggering input. A check that reaches its
        work limit leaves the simultaneous Landing search available.
        With a nearby driver hint, start with four JUMPs and spend at most half
        the root allowance, up to 4,000 states, on that short placement scan.
        The short and deep passes share the same root timer and state allowance.
        When fixed Landing can follow LOCAL links outside the sink Crossbar,
        run a STEP pass over the complete backward route.

### 3.7.12. Retained branches and wider Backward retries

        In Moving Destinations, try retained branches nearest the old sink first
        when selecting a placement. Prefer the trigger's retained prefix to
        equivalent starts borrowed from sibling routes.
        For a moved sink's Fanout input, try free Backward Landing at the
        current placements if the Forward search failed and a free first JUMP
        needs seven Tiles of overshoot. Do this before occupied endpoint proofs.

## 3.8. Moving sources (test family 8)

    Probe packing along the backward trace for an unfixed driver. A driver with a completed
    tree first tries the new connection from its current placement. When a new
    remote trunk has one output LOCAL and one sink Crossbar and its Forward
    trace fails, try a bounded free Backward proof before occupied Takeoff.
    Use seven-Tile bounds for this proof when a free direct Takeoff is outside
    the ordinary five-Tile bounds and inside seven.

### 3.8.1. Relocation and reconnection

        When the driver can relocate,
        the placed probe allows up to 4,000 states for free
        Landing and 4,000 for occupied Landing. The relocation pass selects a
        placement and releases its trial path. A fresh search routes the selected
        fixed endpoint. Reconnect other connections affected by the relocation
        through recursive calls before returning.

### 3.8.2. Connection order and Landing allocation

        Keep the original order within each group. A longer connection can otherwise
        consume routes needed by a nearby driver and force its entire tree to move.
        Order the tasks before allocating Landings because the leases refer to
        individual input tasks by address. For any new placement, give inputs
        from drivers held by the active recursion priority over that distance
        ordering. Keep the order within both groups. A held driver cannot move,
        so test these connections before relocating other drivers for a
        placement that may fail. Lease all input Landings before routing.

### 3.8.3. Candidate placements and preemption

        For both driver and sink Moving, first trace candidate placements and
        reconnect the affected inputs and outputs with their neighboring cells held
        in place. When preemption is disabled, check the connected component of
        a held Fanout input after the immediate connections fail. A complete
        scan that reaches neither the driver nor a retained branch rules out
        longer detours at those positions. Reaching a search limit leaves
        connectivity undecided.

#### 3.8.3.1. Fixed-position preemption

            When preemption is enabled, if ordinary reconnection of an input fails
            and the driver has a retained prefix or an existing tree, try Landing back
            to the driver's current site before rejecting the new placement.
            Use the same fixed-position search as the first step of driver Moving.
            This lets the first pass use an occupied path with proven replacements
            without relocating the driver. If no placement completes and an incident
            connection needs a neighbor to move, restart from the original heading.

### 3.8.4. Reconnection passes and direction switches

        After that start, a change of trunk Landing uses the driver's live
        placement for the next Takeoff probe.
        In the second pass, try each incident connection at its placed endpoints
        before recursively moving its upstream driver or downstream sink.
        Each pass has the ordinary search limits. Section 7 describes how a
        first-pass timeout starts the second pass inside the active call.

### 3.8.5. Incomplete placements and failed Takeoffs

        A rejected placement must restore the original incident connections
        before the suspended trace continues. A successful placement must
        finish all affected connections in the current call.
        When tracing backward to a candidate driver, check an occupied Takeoff
        before testing simultaneous Landing of the candidate's inputs.
        This avoids repeating that search for an exit already rejected by
        the preemption check.

#### 3.8.5.1. Caching failed input checks

            During the free driver scan, keep a failed simultaneous input check
            with that exact packing choice. Record which busy nodes and proposed
            Takeoff nodes prevented Landing. Another path can reuse the failure
            only if all of those nodes remain blocked in their respective masks
            and the published routing revision is unchanged. Preserve the indication
            that a transit replacement might help. Always check again in the pass
            that allows those replacements. Discard incomplete checks and checks
            that inspected a busy node on another Tile. The record lasts only for
            the current driver search.

### 3.8.6. Input ordering by signal and available exits

        In Moving Trunks, rank independent inputs at candidate driver sites
        by increasing free direct DST count. Driver probes have no
        triggering input because the trunk leaves the cell. Keep the actual
        Landing lease order unchanged. This ranking avoids spending
        the check's state budget on flexible inputs before testing a blocked pin.

#### 3.8.6.1. Free DST counts and signal order

            Exclude occupied DSTs and the proposed route from this count.
            Keep the triggering signal first and preserve input order on ties.
            When multiple pins share a signal, retain the original signal groups.
            The count only orders the search. A pin with no free direct DST can
            still use a JOINT, LOCAL or a compatible shared path.

### 3.8.7. Output rebuild order

        When rebuilding outputs of one physical driver with no surviving exit,
        order the sinks by distance from that driver.

### 3.8.8. Output rebuild order for larger groups

        For at least 16 outputs, keep the distance order if any sink is
        within the direction-switch distance. With all endpoints placed
        and no nearby sink, connect the sink nearest
        their mean Tile coordinates first. Round down and use Manhattan
        distance. Break ties by driver distance and then original order.
        This first trunk can provide branch points that a short connection
        to the nearest load would leave outside the allowed overshoot.
        Keep the distance order for the remaining sinks.

### 3.8.9. Displaced outputs and sibling budgets

        With preemption enabled, a displaced output that cannot reconnect at
        its current placement gets a backward search from Landing before
        relocating a movable sink. Keep both endpoints fixed during this search.
        For a trunk, allow 4,000 states each for free and occupied paths after
        the forward and mapped Takeoff checks. For a Fanout, allow 16,384
        states for free paths and normally 8,000 for occupied paths.
        During the pass that holds neighboring cells in place, use the held
        endpoint limit of 32,768 forward states for the final Fanout retry.
        This leaves time for another placement or for moving the sink in
        the recursive pass. A retry after sink relocation fails still uses
        the ordinary connection search.

#### 3.8.9.1. First and subsequent rebuilt siblings

            For the first rebuilt sibling, allow 32,768 occupied states if the sink
            drives any nonglobal connection. Even a single downstream connection can
            force a second cell to move. Once the same physical output has rebuilt a
            sibling, use that allowance only for a sink with at least 16 downstream
            connections on one output.

### 3.8.10. Occupied Takeoff and replacement validation

        Keep the initial occupied Takeoff attempt within 8,000 so that it
        cannot exhaust the Landing allowance. When an occupied incoming
        JUMP requires both SRC and DST, allow 16,384 states for its first
        full-depth check. All attempts consume the same occupied allowance.
        Verify the replacement routes before transferring the JUMP.
        Use STEP to deepen the backward trace within the direction-switch distance.
        After the move reconnects a sibling of the same physical output, this
        probe can still prove Landing replacements. Leave occupied Takeoff
        replacements to ordinary Fanout routing and Moving.

### 3.8.11. Held sinks and nested reconnection

        A sink held by an enclosing move keeps its full fixed-position search.
        After reserving the new placement's input Landings, reconnect its
        outputs to sinks held by the current or enclosing moves before moving
        other input drivers. If a held output fails, reject this candidate
        immediately. On success, recheck all displaced outputs after input
        routing because nested moves can change their bindings.

#### 3.8.11.1. Unfinished connections after nested moves

            If a nested attempt leaves a cell
            at a new placement, carry its unfinished inputs and outputs through the
            enclosing move's retries. The enclosing move finishes those connections
            before it can report success. An input may use a completed
            sibling's Landing and lease a different LOCAL on the same Crossbar.

### 3.8.12. Existing driver placement checks

        Moving Trunks checks the existing driver placement for a free path from
        the output LOCAL to the input LOCAL on the sink Crossbar before tracing
        any JUMPs. It checks alternative driver positions for a local path
        before preemption.

#### 3.8.12.1. Free retraces from a mapped Takeoff

            For a remote placed Fanout with a free direct Takeoff that needs the
            seven-Tile corridor, reserve part of the placed Landing allowance
            to trace back to its exact first arrival. Publish the complete path
            with the mapped Takeoff and Landing leases.
            For a held input after driver relocation, check the new mapped site for
            a free Takeoff and Landing before repeating an occupied placement route.
            The bounded retrace can use up to two extra JUMPs within the existing
            seven-Tile corridor.

### 3.8.13. Short probes for held inputs

        When an enclosing move holds a sink within five Tiles of its mapped driver,
        a free first JUMP can land one Tile beyond the overshoot limit if one free
        return JUMP reaches the sink Crossbar and Landing completes there.

#### 3.8.13.1. Reverse joins at remote first arrivals

            For a held input more than five Tiles away, check the free first arrivals
            from the existing mapped driver before searching alternative placements.
            Reverse Landing can join any of those arrivals in up to three JUMPs.
            Check each joined suffix against the mapped driver's corridor and Takeoff.
            Continue the active trace if that suffix cannot be joined to the driver.
            This probe uses the ordinary five-Tile corridor and up to 2,000 states
            from the free placement scan's allowance.

#### 3.8.13.2. Longer suffixes before driver relocation

            If the short probe fails and the held sink lies within ten Tiles on each
            axis, check up to eight suffix JUMPs in the same five-Tile corridor
            before trying to move the driver. Use the remaining free placement work.

### 3.8.14. Relocated-driver scan bounds

        When Moving destinations holds a sink whose input needs a relocated
        driver, use STEP within seven Tiles of overshoot after
        the initial free placement scan.
        Use up to 4,000 states from the same scan allowance.
        Limit candidate placements with those bounds and retrace the selected
        free route within the same corridor and the proved JUMP count.
        When searching for a driver placement, give each Landing entry an initial
        2,000-state search before retrying with the normal root allowance.

### 3.8.15. Initial and occupied driver placement passes

        When Moving Trunks holds a sink and searches for a new driver site,
        try nearby depths before the first STEP toward the old position.
        The ordinary backward scan starts with room for a JUMP and a turn.
        A one-JUMP probe can still request just the direct route. The same
        state allowance and deadline cover all depths within that scan.
        The separate short Takeoff probe for an already placed driver
        checks up to eight levels before the deeper fixed search.
        For occupied Landing with a movable driver, try up to two JUMPs and
        32 states at each eligible entry before the ordinary per-entry search.
        When rechecking a selected driver position, the same first pass checks
        exact one-JUMP Takeoffs across the eligible entries.
        Both passes use the same occupied placement allowance.

### 3.8.16. Current-site probes and rejected Landings

        Probe an existing driver tree before moving its driver. If this
        probe found no path, enabling child moves cannot change that result
        at the restored placement. Repeat the probe only when it reached a
        placement whose incident connections needed a neighbor to move.

        A relocated driver has to reconnect its existing output trees before
        Moving can change any neighbors. Keep failed output checks only for
        this call. After restoring the initial placement and routes, the pass
        with child moves can reuse a failure at the same Tile with every
        cluster member in the same slot. The trial still counts toward depth.
        Retry interrupted checks and failures during incident routing.

        A sink move can also reuse a failed output check across its own
        two passes. First lease the new input route. Require every endpoint
        and passthrough to occupy the same Tile and slot and every trigger
        fragment to match the previous physical path. Repeat the check for
        occupied Takeoffs and for separate calls from a parent driver.
        An input or output that needs a child move after a successful fork
        check must still get its second pass.

        When a retained fork still needs a path from the moved output,
        `fastSearchCanReachStart()` checks the exact DST backward first.
        It follows incoming JUMPs and uses `localSearch()` inside each Tile.
        It sees the old trunk released and the retained branches reserved.
        The check examines up to 50 nodes within the output's state budget.
        If all incoming paths end before reaching any mapped output LOCAL,
        skip the forward attempt for this fork. If the check reaches a LOCAL
        of the driver, runs out of states or lacks complete reverse topology,
        let the ordinary forward search choose the path. This check covers
        all mapped outputs at once. Skip the separate predecessor probe
        when tracing from each of them under the same leases.

        When the fork is within the direction-switch distance of a mapped
        output, the Takeoff shares one hop's allowance across those starts.
        Exhausting that allowance rejects this placement and preserves the
        fork. A backward trace here would immediately repeat the same join.
        Remote forks retain the forward and backward searches. See test 8.182.

        For a remote input with a held sink, Moving Trunks and Moving
        Fanouts can both try the current driver before relocating it.
        When the first trace reaches the wider corridor, check the connection
        backward and then forward using the remaining free search budget.
        Stop at the first complete route.

        When a held sink needs an input from a driver with a large routed
        tree, try replacement Landings before replacing its Takeoff at the
        current site. This leaves the existing exits available to siblings.

        If a replacement proof fails at an occupied Landing and the sink can
        move, trace forward from the original driver to a new sink position.
        A failed input on a rolled-back driver site must not suppress this
        forward trace while neighbors are held. Both directions consume the
        same placement depth.
        With a fixed sink, continue the active backward trace for other driver
        positions. Keep the incumbent route leased until a replacement succeeds.

### 3.8.17. Direction switches and typed Landing

        A direction switch at a nearby arrival uses up to half of that entry's
        work. The reverse trace can still try a direct Takeoff from a later DST.
        Start with up to six reverse JUMPs and keep typed LOCAL Landing
        inside the same wider corridor. Use at most half the wider pass's
        allowance on this first scan and give the rest to the full reverse scan.

### 3.8.18. Shared STEP depth for Landing and Takeoff

        Subtract each intermediate Landing LOCAL or JOINT from the current
        depth before tracing JUMPs. The Takeoff can use whatever depth remains.
        Inspect the other Landing entries before increasing the depth. Share
        one fixed-search root time and work allowance across the STEP passes.
        For an external Landing, combine the minimum number of JUMPs from
        the fixed driver with the minimum local depth to each mapped input.
        Skip impossible depths. Once this bound is known, advance by one
        level at a time so a longer Takeoff cannot hide a shorter one. The Tile-distance search
        reads the ordered neighbor lists built from resolved JUMPs and LOCAL links
        during topology loading. External Landing paths that enter the same DST
        share its JUMP work within a STEP.

### 3.8.19. Wider Takeoff before deepening a held search

        When the nearby retained Landing pass exhausts its allowance on a
        held input with a remote mapped driver, try the wider Takeoff before
        the deep retained Forward trace.
        A narrow placed-driver proof can also report an eligible wider JUMP it
        did not try. Use the remaining Forward allowance for that Takeoff before
        deepening the retained search for the held input.

#### 3.8.19.1. Wider Landing for displaced Fanouts

            Use the same wider Backward check for a displaced Fanout of the moved
            driver's output. Charge it to the remaining driver trace allowance before
            proving replacements for occupied endpoints.

### 3.8.20. Held Fanout input checks

        If the Forward Landing allowance runs out on a held Fanout input with
        a nearby mapped driver, use the remaining driver trace allowance for a
        free Backward proof before testing occupied endpoints.
        For a nearby fixed input of a moved cell, try a free Backward proof
        within seven Tiles before replacing an occupied endpoint if the Forward
        trace encountered an eligible wider JUMP. Share its remaining Landing work.
        For a held Fanout input in Moving Trunks, try the placed driver after
        the nearby branches and before the deep retained scan. Retry within
        seven Tiles when the first Backward search finds a wider JUMP.
        The free and occupied scans each have their own placement scan allowance.

### 3.8.21. Occupied scans and mapped-driver checks

        Limit each initial occupied Landing trace to 2,000 states before
        deepening. Both passes charge the same occupied scan allowance.
        If a narrow occupied Landing trace excluded a JUMP that fits within seven
        Tiles, a held driver may retry that entry using the same scan allowance.

#### 3.8.21.1. Occupied checks at a held mapped driver

            For an input of a held Moving destinations cell, also check the mapped
            driver when a narrow occupied Landing trace excludes a wider JUMP or
            reaches 2,000 states before finding a Takeoff. Use the seven-Tile corridor
            and STEP with the same occupied scan allowance before
            deepening the driver placement search.
            Typed Landing and physical JUMPs use the same remaining scan work, so
            the last entry can spend only the work that remains after earlier entries.

### 3.8.22. Bounded placed probes and wider predecessors

        For a distant sink, share a bounded placed probe across its first
        anchors before trying endpoint relocation. Moving Trunks and nested Trunks
        in Moving destinations apply this allowance to both mapped driver LOCALs
        and retained partial routes. Keep part of the retained allowance for the
        occupied Landing proof in both Trunk contexts.
        For an occupied Landing, retry the retained DSTs within seven Tiles
        when the first reverse proof excluded a free JUMP at that limit.
        First check whether the wider predecessor graph can reach a retained DST.
        A complete disconnected component rules out the wider path search.
        Both checks use the work left in the original Landing allowance.

### 3.8.23. Short returns to retained branches

        After the immediate checks, try a two-JUMP return to a nearby retained
        Crossbar. Both overshoot limits share up to 2,000 Landing states.
        An input Fanout held by an enclosing move can use a three-JUMP return
        through a LOCAL relay within the same Landing allowance.
        If there are nearby retained branches, the short reverse probe can also
        join a farther branch that fits within three JUMPs. Give each ingress a
        small initial share before using the remaining allowance for deeper checks.
        A held input Trunk with a retained prefix can also use three JUMPs when
        its two-JUMP pass identifies an eligible seven-Tile retry.

### 3.8.24. Immediate returns and wider Fanout probes

        For a moved input with a nearby placed driver, check immediate retained
        Landing and then a free one-JUMP driver Takeoff before deeper detours.
        When a retained DST is on the sink Crossbar, Moving Fanouts can use
        the remaining nearby allowance for a four-JUMP return from another
        retained Crossbar before starting the longer same-Crossbar search.
        When the free placed Fanout probe has tried a wider nearby return or
        spent its nearby return allowance, check Landing from remote retained
        DSTs before the deeper retained Forward search. Share the existing
        Landing allowance. Apply the same order when a Fanout inside an
        enclosing move exhausts its nearby return allowance.

### 3.8.25. Wider departures and placed Takeoff

        In Moving Fanouts, if the narrow probe found an eligible wider JUMP
        and the two-JUMP retry fails, trace forward from retained DSTs within
        five Tiles of the sink. Use at most six JUMPs and the remaining work
        in the same allowance.
        If the retained route fails and the mapped driver has a usable output,
        try its free Takeoff before proving an occupied retained Landing.
        Apply the same order to an input held by an enclosing Trunk move.
        A placed Moving Fanout uses the full seven-Tile Takeoff allowance only
        once for the same mapped endpoints.

### 3.8.26. Same-Crossbar and remote retained starts

        A retained DST on the sink Crossbar can reach a different Landing
        DST on that Crossbar through a free detour. For that return,
        try five Tiles and then seven if a free JUMP requires the extra room.
        Both passes share up to 8,000 states from the existing Landing allowance.
        If nearby branches fail, the bounded retry can trace to a retained DST
        outside the nearby Landing radius before a deep Forward attempt.
        When every retained branch is remote, try a bounded Forward trace and
        the free driver Takeoff before spending the reserved reverse Landing work.
        The typed and remote reverse probes leave up to 2,000 states of the
        shared Landing allowance for the subsequent retained Forward trace.

### 3.8.27. Occupied Landing and per-departure budgets

        Before the long Forward search, a held trunk without a retained branch
        can spend its reserved occupied Takeoff work on a free arrival through
        an occupied Landing JOINT. A distant placed Trunk can use the same
        proof at its original endpoints after its short free backward pass.
        Lease the JOINT after proving the request and all affected replacements.
        After the immediate Landing scan, give each start an initial allowance
        divided across its first anchors before the full pass, both when selecting
        a sink placement and when retracing it.
        Apply the per-departure allowance to retained branches in ordinary placed
        Moving traces as well, so a first JUMP leaves work for the other departures.

### 3.8.28. Shared first-JUMP allowances

        JOINT alternatives and depth passes to the same first JUMP share its
        allowance for that search root. When every retained start is remote and
        the Fanout can relocate, use the initial placement allowance for the
        placed trace before proceeding to relocation.
        In a mixed set of retained starts, each remote branch still has this
        initial limit. A nearby branch's unused work cannot grow that limit.
        At a placed driver, divide the Landing allowance using the first
        arrivals found by the shallow scan, including when Moving holds the sink.
        Alternate JOINT paths to the same first anchor use its one share of
        Landing work.

### 3.8.29. Shallow and deep placed Takeoff passes

        Check placed Takeoffs through four JUMPs before the eight-JUMP pass.
        Both passes share the first anchor's allowance.
        Before relocating the driver, keep the deeper placed probe within the
        initial placement allowance. Its two-JUMP Forward pass can reach a
        Landing approach through a LOCAL relay before trying longer detours.
        After the driver is fixed, the two-JUMP occupied Landing scan only checks
        entries whose incoming SRC Tile is the driver Tile or one JUMP from it.
        For a distant placed Trunk with no retained branch, check a free backward
        route of at most four JUMPs before the long Forward pass. Limit the work on
        each ingress and charge it to the shared Landing allowance.

### 3.8.30. Remote held sinks and wider JUMPs

        With a remote sink held by an enclosing move, a single mapped driver
        LOCAL and one sink Crossbar, try a Backward Takeoff before the long Forward
        detour. Charge the proof to the placed connection's Landing allowance.
        This covers nested Moving Trunks and moved drivers that have lost their trunk.
        When a free JUMP exceeds five Tiles of overshoot and fits seven, retry
        within the same allowance.

### 3.8.31. Arrival checks before typed Landing

        For a held sink with a single mapped driver, a complete check of the sink's
        free component can rule out both directions of the placed driver's Takeoff.
        The check includes the direction switch and held-route overshoot.
        Begin typed Landing only at inputs reachable from physical DST arrivals
        or resolved LOCAL ingress through available Crossbar nodes.
        For a route that needs a resolved LOCAL ingress, check its free component
        for a physical arrival before enumerating alternate typed paths.
        Prove occupied Takeoff with its reserved Landing allowance.

### 3.8.32. Occupied entries and deeper reverse tracing

        For occupied Landing, check direct JUMPs from retained DSTs across all
        compact entries before spending work on two-JUMP approaches.
        When more than one entry needs a deeper reverse trace, give each a
        small share of the work first. Deepen the entries that reached a
        search limit or exposed a wider approach. Keep the already refused
        suffixes for those entries so the deeper trace can skip them.
        When Moving Trunks proves an occupied Landing from the placed driver
        in the seven-Tile corridor, it tries each eligible DST with the short
        allowance first. Deeper proofs share the remaining work.

### 3.8.33. Held Fanout arrivals and moved outputs

        During Moving Trunks, a held Fanout with a retained arrival on its
        sink Crossbar tries the bounded paired cut after the shallow free
        checks. This gives the replacement proof time before the deep free
        trace explores paths through other Crossbars.

#### 3.8.33.1. Paired cuts from occupied incoming JUMPs

            A held Fanout in Moving Destinations can also trace back from an
            occupied incoming JUMP to its retained tree. The existing paired scan
            allowance covers both the five-Tile and seven-Tile attempts. The
            incumbent must have a complete replacement before the leases change.

#### 3.8.33.2. Mapped arrivals for moved outputs

            During Moving Destinations with preemption enabled, a moved output with
            a nearby sink and a free wider Takeoff tries its mapped arrivals after
            the shallow retained checks. This pass bounds the suffix to seven JUMPs
            and shares the connection's Landing allowance across input arrivals.

### 3.8.34. Exhausted Landing and reserved JOINTs

        If the initial Landing walk uses its allowance while checking both
        nearby and distant retained branches, the free placed Fanout probe can
        check its remote driver before the deep retained search. The wider pass
        uses the driver's reserved Landing work for up to twelve suffix JUMPs.
        Omit JOINTs reserved by other packed inputs from the placed sink's free
        component. If it cannot reach a retained branch, skip the free trace and
        prove any occupied Landing or Takeoff separately.

### 3.8.35. Fixed endpoints and occupied retries

        For a separate fixed driver and sink, use the Forward corridor for the
        Forward check. Keep the backward Takeoff eligible where wider JUMPs or
        dedicated LOCAL links can extend its reach. When the check exhausts the
        component, use its DSTs to screen occupied first JUMPs before tracing
        their free suffixes.
        If the exhausted component has no resolved incoming arcs, an occupied
        Takeoff must jump directly into a mapped sink Crossbar. Try those Takeoffs
        with the local Landing check while the checked leases remain current.

#### 3.8.35.1. Short occupied proofs for held Fanouts

            For a held Fanout input without a partial path, try short occupied Landing
            from the retained tree. Then try a short proof from the placed driver with
            bounded approach and replacement work before searching the retained tree deeper.

### 3.8.36. Direct Takeoff and retained DST returns

        When a free direct Takeoff leads to the mapped input of a moved cell,
        try it during the immediate driver check, including when the JUMP crosses
        the direction-switch distance.
        When a retained DST on the sink Crossbar needs a return through other
        Tiles, check short returns first. If the placed driver is remote, try
        its free route before spending the remaining work on longer returns.
        For a held sink, skip the ten-JUMP Takeoff pass when the resolved JUMP
        spans cannot reach Landing range from any mapped driver output. Continue
        with the ordinary Forward pass.

### 3.8.37. Full placement roots and shared probe work

        After the initial open placement scan fails, a full Forward placement root
        tries up to three JUMPs, then up to eight, then its deeper pass. The passes
        keep the same angle order and share the root's state and time allowance
        and each first anchor's state allowance.
        The shallow probe from a placed driver also shares work among the direct
        exits from each first arrival. It keeps their angle order and limits each
        early exit before it can consume the arrival's entire allowance.

#### 3.8.37.1. Queue handoffs and failure

            An unbound Fanout already
            scheduled in Moving destinations follows that queue when only its
            driver moves. A failed ordinary connection
            hands off to its next routing stage. An unresolved Moving connection
            terminates routing.

### 3.8.38. Reconnection and stage completion

        Endpoint retargeting reconnects affected bindings in the requesting call.
        A moved endpoint's inputs and affected outputs finish in that same call.
        When reconnecting a single moved driver's outputs with no surviving route,
        start at nearby sinks so they can supply branches for later outputs.
        The call can try another placement and finish those connections before
        returning. If it runs out of alternatives, report the connection that failed.
        At stage completion, an unfinished physical binding is a hard failure
        reported directly from the binding.

## 3.9. Const inputs preemptions ans restorations (test family 9)

    For tile-local Const routes, placement restoration retains the affected
    Crossbars and their Const peers.
    `pnr.moving_constant_alias` reproduces the erroneous unplaced-top task and
    requires exactly one physical task for an existing binding, for both values.
    `pnr.constants` verifies that both values actually route to completion across
    incremental runs; it does not merely check task discovery.

## 3.10. Angle-guided tracing

### 3.10.1. Target direction

        `fastSearch()` tries the target direction first, then nearby angles. At the
        same angle it prefers shorter JUMPs. `localSearch()` uses `tryJoint()`
        to walk connected LOCALs and JOINTs. It excludes busy or reserved nodes
        and tracks the active chain with masks. If a child fails, the parent
        tries its next choice. Hops away from the destination remain eligible.

### 3.10.2. Direct JUMPs and internal chains

        Each recursive Tile call tries its direct JUMPs before searching internal
        LOCAL or JOINT routes. Both groups use angle order. On the internal fallback,
        the call computes `STEP = max(1, ceil(1.5 × square_distance))` using its
        own Tile and the destination. Each JUMP and each intermediate JOINT or
        LOCAL consumes one level of the same depth. Direct Takeoff and Landing
        at the mapped pins add no intermediate nodes. Compact wires count the
        same as the corresponding sequence of individual arcs.

        A one-JUMP probe can therefore finish through a direct DST to LOCAL.
        If reaching the pin requires two JOINTs, the route needs depth three.
        The same rule applies in reverse from the input to the driver.
        A branch cut off by that bound can be tried again under 2 × STEP,
        3 × STEP, and up to 10 × STEP, within the enclosing depth limit.

        For a mapped pin, localSearch checks every reachable node at one
        depth before descending to the next. A longer path cannot claim a
        shared node before a shorter one. Placement and fixed retrace both
        charge the intermediate nodes on the selected path. A search wholly
        within a Crossbar has STEP one. Each recursive layer checks the paths
        at that depth before opening the next one. See test 3.24.

        The STEP depth is the route length limit. Stored fragment counts
        are diagnostics because one compact fragment can encode two JOINTs
        and a JUMP. A retrace that must improve a route uses a smaller depth
        limit before searching. Replacement proofs during preemption follow
        the same rule for transit nodes, Takeoff and Landing. Angle order
        and the existing direct JUMP priority apply within a pass.

### 3.10.3. Direction-specific depth passes

        Forward and backward roots compute STEP from their own start and target.
        After any bounded endpoint probes, they search at STEP, 2 × STEP, and up to
        10 × STEP, subject to any smaller depth supplied by the caller. They deepen
        only when a branch reached the current depth limit. The same schedule applies
        to Takeoff and Landing after a direction switch. All passes share the root
        timer and state allowance. A backward root charges each forward Takeoff join
        against that allowance. The Takeoff can use only the depth left after counting
        the backward suffix in the current STEP. An exact Forward join requests a
        deeper backward STEP when it reaches that remaining hop limit. A held remote
        Fanout uses the full allowance when both overshoot bounds are equal.
        Only fixtures with a larger second bound reserve work for extra JUMPs.

        A recursive JUMP keeps the depth limit of its root pass. At each Tile
        the trace tries direct exits first, then JOINT and LOCAL bridges using
        the remaining depth. Only the root starts the next STEP. For example,
        nine unit JUMPs with eight intermediate JOINTs need depth 17. The first
        STEP of 14 reaches seven JUMPs. The second pass reaches all nine.
        Tests moving_source_trace and 2.2_trace_forward_depth check both directions.

### 3.10.4. Wider retries from mapped endpoints

        On a wider retry from a mapped
        driver, each nearby forward join can spend at most 250 states. Charge
        all joins against the same backward allowance so that later arrivals
        remain eligible. Endpoint checks and the active Tile visit limit still apply.

#### 3.10.4.1. Exact Takeoffs

            Check short routes first for exact Takeoffs, including a Landing DST on
            the driver Crossbar or an adjacent Crossbar. At the hop limit, expand only
            the exact DST. Leave other arrivals eligible when the search deepens.

            For a longer Takeoff, minDistance() estimates the fewest remaining
            JUMPs from the Tile coordinates. Divide each axis distance by the
            largest JUMP span on that axis and round up. Use the larger answer
            because a diagonal JUMP can advance on both axes. The device records
            these spans when it builds the reverse topology. The calculation
            reads no clock and visits no routing nodes. If the target DST has
            just one incoming JUMP, estimate the distance to its SRC Tile
            and count the final JUMP separately. With one hop left the
            current DST must connect directly to that SRC. When the first
            JUMP leaves two hops and lands on a different Tile, check the
            physical neighbor table for a JUMP to the SRC Tile if available.
            Restrict this check to the first JUMP so it preserves the work
            distribution among deeper paths. A deeper STEP can still use
            a detour or JOINT through the same first arrival.

            Skip a departure if its minimum exceeds the depth left in this STEP.
            Within one fixed Takeoff, remember failed continuations by Tile and
            DST. Reuse a failure only at depths already covered, unless the
            search exhausted all continuations. A refusal by the caller, an
            earlier path lease or an interrupted search cannot prove failure
            for a different path.

### 3.10.5. Using work left after a wider pass

        When the wider pass finds a long route, its unused work can trace a
        shorter path through the placed driver's exact first arrival.
        An occupied Takeoff can share a bounded reverse component across its
        candidate first arrivals. Record a busy DST as a possible first arrival
        and require free transit after it. A complete component rules out
        unconnected first arrivals before their occupied leases are evaluated.

### 3.10.6. Local and compact endpoint searches

        For each Crossbar transit pass, try direct exits first. For the remaining
        exits, localSearch() visits each available LOCAL and JOINT at most once.
        It expands one layer per recursive call and records the first path to
        each exit. A layer with no new nodes ends the recursion. Cycles and
        converging chains cannot multiply the number of node visits.

        fastSearch() selects exits in angle order. The scan removes a choice
        before invoking the callback. Each SRC in forward transit and each DST
        in reverse transit can reach that callback once per pass. The bound
        applies separately to each Crossbar scan. A deeper STEP can start a
        new scan after a depth cutoff. A fresh search reads the current leases.
        When a chain reaches a possible exit, check eligibility before signaling
        that the path to that exit would need another STEP.

        `localSearch()` follows directed arcs inside a Crossbar without filtering
        them by angle. Takeoff starts at the output LOCAL and follows successors
        to a SRC. Landing starts at the input LOCAL and follows predecessors to
        a DST. Both can cross any number of LOCALs and JOINTs within the search
        budget. The compact endpoint table covers paths with up to two JOINTs.

        For transit, `localSearch()` finds the reachable exits. `fastSearch()`
        orders the JUMPs by angle and distance. For each selected exit,
        `localSearch()` can supply the chain of internal nodes in either direction.

        A reachability check can visit each node once while occupancy stays fixed.
        When assigning several inputs together, the search marks nodes on the
        current path and clears those marks on return. If one input blocks another,
        it can try a different JOINT assignment to the same DST. Only the
        placement check with remaining sibling inputs enables this behavior.
        Test 3.2 also checks that ordinary searches offer a rejected SRC or
        DST once when two internal paths reach it.

### 3.10.7. Shared fanout branch selection

        A driver path stores its physical steps once. A branch starts with
        WIRE_FORK and stores only the steps from that node to its own input pin.
        The fork identifies a Tile, node type and node number on the same physical
        output. It has no lease. A branch can itself own later forks.
        The owning path supplies all steps before the fork, including the JUMP
        that reaches it. A sink attached directly there needs only the reference
        and its pin.

        When an owning sink moves, the child that branches furthest along its path
        takes over the trunk. Earlier children still refer to the same nodes.
        Moving a driver replaces each independent trunk once, up to the first
        fork. For later branches, check whether the fork can reach any
        already connected DST in reverse. Skip the branch search only when
        that check proves disconnection. A cutoff leaves the branch eligible.
        Give a single backward search at most one Moving trace budget and
        keep at least half the remaining states for a direct Takeoff.
        When the backward trace runs out of states, try the same DST
        from the driver as described in section 2.4.4. Exhausting that
        allowance cannot justify moving the fork. When the backward trace
        runs out of paths with states left, keep each outgoing branch at the next JUMP.
        A private approach may advance to its next DST while it feeds no
        earlier child. A trunk ending at the fork Tile has no further JUMP.
        Reconnect that sink in the same move, leaving the other branches intact.
        Prove the retained branches together before publishing the placement.
        A later trunk may use a fork on an already proved path.

        Older captures sometimes contain identical leading fragments with
        no shared flag. Compare contiguous physical steps of the same driver
        and convert copies to references only when committing the move.
        Test 8.144 follows all seventy sink paths to the new driver. Test 8.151
        checks a split at a blocked fork while keeping 68 downstream loads.

        During an input packing check, the owners of busy nodes stay fixed.
        Reuse those answers for one input while backtracking, checking each
        sibling's selected path separately. A failed probe that skipped a
        possible transit cut must be reconsidered when cuts become available.
        A dedicated link may depend on a lease in another Tile. Record
        each blocking remote node and verify its occupancy again alongside
        the local masks and route revision. Only a completed check can rule
        out a later placement in 8.131.

        When every signal is distinct, each recursive call reports the
        earlier input nodes that blocked its paths. If none belongs to the
        last input chosen, changing its path cannot unblock the remaining
        inputs. Return to the earlier input that holds a needed node.
        Repeated signals can benefit from sharing, so they still try all
        alternatives. All these masks belong to the current packing check.

        For a shared fanout, the router checks that the existing branch point belongs
        to the same driver. It asks `localSearch()` for the remaining path and commits
        only the new arcs and input pin. If a lease fails, the sibling keeps its route.

        When several fanout branches compete for search time,
        `fastSearchCanReachStart()` walks backward from the mapped sink pins to
        check whether any branch can reach them through free nodes. It shares
        the predecessor traversal with the occupied Takeoff check. Only an
        exhaustive result can rule out every free connection. Hitting a limit
        leaves the branches eligible.

## 3.11. Clock Routing (test family 11)

    Clock routing is the first top-level stage and is implemented by `RouteClocks`.
    It is independent from the four ordinary routing stages and from Const routing.
    Clock tree search reads the forward SRC mask. Any request to learn a mark
    goes through `TraceRouteForward` and its complete next-Tile SRC-mask condition.
    A direct destination anchor does not need an outgoing jump. Dedicated
    LOCAL-only pass-through edges have no SRC to mark.

# 4. Remote Fanouts with fixed endpoints

Use the ordinary `fastSearch()` trace from the mapped output LOCALs.
Use `localSearch()` for the internal arcs in each Crossbar. The trace
keeps both placements and all completed sibling leases in place.
A blocked JUMP stays occupied. The forward trace records the SRC and DST
together. If the trace switches direction first, the backward Landing check
can report the same pair from the input Tile. Preemption checks their
owners after the free trace returns.
A replacement is eligible only if the complete path uses both ends
and every displaced route can reconnect before the leases change.

## 4.1. Occupied JOINT and interior JUMP fallbacks

    When these probes fail for a Fanout input held by an enclosing move, the
    remaining allowance can also prove typed Landing through one occupied
    sink JOINT. Keep the sink and completed sibling placements while checking
    the incumbent's replacement.
    If the free paths fail, a remote held trunk or Fanout can use bounded
    remaining work to prove a path through one occupied interior JUMP. A held
    Fanout may draw from its Forward allowance when more work remains there.

## 4.2. Bounded occupied proofs and paired leases

    For a held Fanout just beyond the direction-switch distance, try the same
    bounded interior proof after the ordinary placed searches fail.
    These bounded Fanout proofs apply to protected endpoint probes as well.
    Within the direction-switch distance, a held Fanout can also use an occupied
    final JUMP when otherwise free typed arcs lead from its DST to the input.
    The proof transfers the paired SRC and DST together and keeps the same Tile
    and state limits. Every incumbent must have a complete replacement.
    The requester takes both leases only when all affected routes have complete
    replacements. The requester's own tree stays protected.

# 5. Active path marks

A recursive search frame owns its active path marks. Allow three visits to
a Tile on one candidate path. The forward and reverse directions share the
visit count at their join. A backward frame removes its trial edges on every
return so a full retry starts from the same Landing ingress with a clean path.

# 6. Timing search work

Each routing stage defaults to 1,200 seconds. Set `SCALEPNR_ROUTE_STAGE_TIMEOUT`
to change this value for a run. Individual stage overrides take precedence.
The stage deadline continues through nested Moving calls.

Each root starts its own search timer. Forward and backward traces
check the clock on entry and every 16 recursive Tile expansions.
Forward and backward transit, endpoint joins and replacement proofs sample
the clock every 64 node probes. This includes the proof that reconnects
a retained tail. Moving checks the same interval when scanning a route
prefix or probing driver and sink candidates. Every probe still checks
cancellation flags. Other
Crossbar scans and Moving route snapshots sample every 16 probes.
An exact Takeoff has no sink to probe on transit Tiles. It checks its
target DST directly and uses the normal expansion and node timers.
The coordinate estimate itself never reads the clock. State limits,
stack bounds and leases still apply on every probe.

## 6.1. Deadlines and nested search timers

    Search roots check their deadline before returning. Preemption has no
    separate timer. It checks for cancellation during replacement proofs
    and before publishing them. The connection and stage deadlines, stack
    checks and replacement state budget still apply.
    The caller suspends its search timer while a nested search or placement probe is active.
    This includes the packing eligibility check at a reached or marked anchor.
    When a moved cell's input reaches a DST, its localSearch timer pauses
    while Moving assigns the remaining inputs and proves any transit
    replacements. Those searches keep their own timers. The connection
    deadline and the shared input state budget remain active.
    When retracing a fixed driver with known output Tiles, skip placement
    probes outside those Tiles. Other Tiles can still carry transit JUMPs.

# 7. Connection deadline

The outer routing request starts a connection timer of twenty seconds by default.
Set `SCALEPNR_ROUTE_CONNECTION_TIMEOUT` before startup to select a positive
whole number of seconds. Empty, zero and invalid values keep the default.
Each new fastSearch() or localSearch() root first checks the current
connection deadline. If it is still live, the root gives the connection
the full configured interval from this point. This includes nested roots
in Moving and preemption. Returning to the caller keeps the latest deadline.
Recursive expansions and STEP retries using the same search budget leave
it unchanged. A connection with many roots can exceed the configured
interval in total. The stage deadline stays fixed.

Each fastSearch() or localSearch() root holds its state counter and timer
in one stack-local `RouteSearchBudget`. The caller can supply an explicit
state limit. The default is 32,768 states. Recursive steps, STEP retries
and overshoot retries spend the same allowance. A new child search gets
its own counter. On return the parent resumes with its remaining states.

A caller can still divide a fixed allowance among several starts and
charge the states they actually use. During preemption, Moving a displaced
endpoint suspends the caller's replacement allowance until the move
returns. This lets the child prove its own replacements even when the
parent spent its last state.

Individual search roots still have one second each. The parent search
timer pauses during nested work.
Hard timeouts record the active net and its enclosing request.

`TIMEOUT_CONTROL_IGNORE_IN_FIRST_MOVING_ATTEMPT=1` is the default for both
driver and sink Moving. While neighboring cells are held, a one-second
search timeout ends the pass immediately. Moving records
`MOVING_FIRST_ATTEMPT_TIMEOUT`, restores the original placement and routing,
then starts one pass with child moves enabled and all 15 trials available.
This stays in the same call.

The outer move gets the full configured time when it switches to child moves.
This applies when held placement fails normally or hits a search or connection
timeout. An expired connection starts that deadline as it unwinds. The restart
cannot grant it twice. Nested moves share the same connection timer.
The second pass enforces hard timeouts. Stage deadlines
and watchdog cancellation remain in force throughout. Set the environment
variable to `0` to make first-pass timeouts hard failures too.

Moving checks the deadline while reading affected bindings and between
releasing routes, placing the driver and tracing from the new placement.


# 8. Reporting and clock calibration

Failure reporting and rendering run after the connection timer stops.
Stage cancellation and typed Landing share a reading between their deadline
checks. On x86 with an invariant timestamp counter, elapsed time uses `rdtsc`.
If CPUID omits its frequency, the process calibrates it once against
`gettimeofday()`. The periodic reporter uses `gettimeofday()` to schedule
its wall-clock wait.


# 9. Stack limits

A branch that runs low on stack space returns to its caller, which
can then try shorter paths. A shortened deadend proof leaves the node eligible
for future searches.

# 10. Fabric and connectivity

## 10.1. Tile and node identities

    **Tile / mesh / CB:** a Tile is a grid location with resources and associated crossbar routing; the mesh is their grid. A crossbar (CB) connects routing tracks and local resources.
    Resource positions and routing-node positions are different identities; a cell pin maps to a local routing node.

    **LOCAL, JOINT, SRC, DST:** LOCAL connects to local resources or a loaded local relay; JOINT is an internal connecting node; SRC leaves a crossbar; DST receives a jump.
    SRC/DST describe fabric roles, not the logical driver and sink. A terminal input LOCAL must not be treated as a jump.

## 10.2. Numeric masks and resolved JUMPs

    **Masks and jumps:** bitmask tables describe legal typed connections inside a CB, directly or through joints/locals.
    After selecting a SRC, `dst_by_src` resolves its numeric destination and grid displacement. Backward tracing reads the incoming JUMPs for a DST from `src_by_dst`.
    Each resolved JUMP stores one numeric endpoint in `node`. During topology loading, a SRC with multiple candidate DSTs produces a warning and candidates on its own Crossbar are ignored.
    Numeric jump IDs encode a nominal Tile offset and a lane. The name parser uses the technology map's representative offsets. Resolved jumps can span extra grid columns or rows and can exceed the encoded range. The synthetic routing puzzle packs its physical mesh offsets directly into the IDs.

## 10.3. Crossbar loading and types

    **Crossbar loading and type classification:** read database connectivity, compare configurations and group equal ones into shared `CBType` objects rather than copying a configuration into every Tile.
    Different numeric connectivity needs a different type/subtype; equal immutable tables and annotations can still share storage. Each Tile keeps its own mutable `CBState` occupancy and deadends.
    Fabric loading also resolves incoming LOCAL links, the maximum JUMP span, and the reverse Crossbar and DST direction masks. Routing uses those tables across calls to `routeDesign()`. A bounded search filters incoming JUMPs for its current window as it reads them.

    **Node names:** annotations for pin associations, diagnostics and export, not strings to search during crossbar routing.
    Numeric masks and resolved transitions determine whether a connection exists.

## 10.4. Sparse Tiles and physical connections

    **Sparse routing Tile:** a location with a poorly connected crossbar neighborhood. Packing limits each resource type there to `SPARSE_ROUTING_TILE_LOAD_MAX`, normally 50%.

    **Direct resource route:** a dedicated or local pin connection that does not require an ordinary crossbar jump; its endpoint identity still belongs in the route.
    **Physical fork:** an extra tap on a fixed inter-Tile wire, distinct from a logical fanout; this model intentionally omits additional physical taps.

# 11. Routes and ownership

## 11.1. Bindings and route trees

    **Driver / sink / binding:** the driver is an output pin; the sink is an input pin. A physical binding identifies those endpoints and their particular routed connection, even when logical net names are aliases.
    Routes are stored driver-to-sink, including routes discovered by backward tracing.

    **Trunk / fanout / sibling:** the trunk is the first routed connection from a driver; a fanout adds another sink; siblings share that driver and existing tree.
    **Anchor:** the first Tile whose CB path the search must build. Forward search selects the Tile's SRC and backward search selects its DST. A neighboring retained route supplies the physical connection at the boundary.
    **Branch point:** a connection on an existing route tree from which a new branch can start.

## 11.2. Fragments, leases, and commit

    **Prefix / suffix / fragment:** a prefix is the source-connected beginning; a suffix is the continuation toward a sink; a fragment records part of the physical route and its node usage.

    **Lease / owner / commit:** a lease reserves a numeric resource for a route owner; committing records accepted routing and its ownership.
    Shared routes may have several dependent owners. Speculative paths must not leave live occupation, and a busy bit must have a real owner.

## 11.3. Unrouting and movement

    **Unrouting:** remove whole CB visits of the selected route or private branch. An adjacent Tile keeps its complete CB path. Its jump can describe the next anchor without leasing the unrouted Tile's node. Surviving wires keep their leases and persistent deadends stay marked.
    Moving a driver replaces the common trunk up to its first fork. Moving a sink releases only its own branch or the terminal part of its sole trunk. A shared anchor stays leased by a surviving binding.

# 12. Work and failure

## 12.1. Run admission and task ownership

    A run admits part of the design. A routing task owns one physical connection
    and returns with that connection complete or failed. Recursive work can
    complete connections before their first dispatch, so dispatch checks live
    completion. A rejected placement leaves the active request available to try
    another candidate. Before moving a driver, save the bindings on incident
    nets and on other nets in the affected physical source trees. Look up
    these other nets in `source_route_nets`, the same index used when removing
    a source tree. Check each binding separately because unrelated bus bits
    can share a net. If the placement fails before its new route commits,
    restore the saved paths, leases and Tile registrations.

## 12.2. Connection and stage limits

    The ordinary connection, Moving fallback, nested routing and replacement
    proofs share one connection timer. Each search root renews it as described
    in section 7.
    On a hard timeout, routing reports both the outer connection and the
    connection active at the cutoff, then terminates the request.

    A terminal failure in any stage stops dispatch. A cancellation returns to the
    active connection's enclosing call for its deadline or watchdog report. Failure
    reports preserve live state and show the failed path and node ownership.

## 12.3. Failure images and report

    `routing_failure1.png` centers on the placed driver and `routing_failure2.png`
    centers on the placed sink. An unplaced endpoint has no image.
    `routing_failure3.png` centers on the midpoint of the placed driver and sink
    resource Tiles. Round each midpoint coordinate down to a Tile. Use the
    failure location as the overview center if either endpoint is unplaced.
    Each PNG covers a 10 × 10 Tile window, shifted inside the device near its edges.
    Each view highlights the failed net. `routing_failure.txt` records the image
    centers, the routing failure location, each placed endpoint's resource
    position and the numeric LOCAL nodes on its mapped Crossbars.

## 12.4. Run-based PnR contract

    The global execution contract is [run-based PnR](pnr.md). Routing must
    finish the current admitted part before the next run. Earlier runs' placements
    remain fixed during placing, but Moving may relocate their logic
    cells in both forward destination tracing and backward source tracing. This
    includes cells marked `outline.fixed` and `pnr_completed`; physical I/O sites
    remain constrained. Moving selects a packable location along angle-guided
    tracing, then routes the moved cell's inputs by recursively moving their
    sources. It does not prove input routability with a separate broad search
    before selecting the location.

## 12.5. Outline freeze and reopened cells

    An outline freeze alone does not make the driver a fixed endpoint for the
    backward search. A driver marked `pnr_completed` or `pnr_reopened` can
    also try a different position on its current Tile. A fixed member without
    either flag still prevents the cluster from changing lanes. An enclosing
    move that requires the existing driver placement still takes precedence.
    A committed move clears `pnr_completed` and updates the placement target.
    A reopened cell retains its outline freeze and stays eligible for later Moving
    requests until the run reconnects its affected ordinary and protected clock routes.

## 12.6. Ownership across runs

    Earlier routes retain their ownership by default, but
    `pnr_preserved` does not forbid validated transit preemption by a
    later run. New fanouts may extend those trees. Infrastructure and endpoint
    protections still apply, and every affected connection must be complete
    before the current run succeeds.

## 12.7. Numeric connectivity and annotations

    Numeric crossbar masks and resolved numeric jumps define legal connectivity.
    Node names and connection names annotate diagnostics and exported fragments;
    missing textual connection annotations must not veto a valid numeric transit.
    `fpga.numeric_transit_annotations` exercises named resources without textual
    connection records across three physical jumps, beyond immediate landing.



# 13. Diagnostic Log Retention

## 13.1. Selecting and retaining task diagnostics

    When `SCALEPNR_PROFILE_TASK_NET` selects a connection, its brief connection
    phase records also go directly to stdout so later history eviction cannot
    erase its expansion and accepted-fragment counts.

## 13.2. Profiling selected tasks

    Set `SCALEPNR_PROFILE_TASK_NET` before startup to a route name or a distinctive
    substring. Separate several names with semicolons or newlines. Empty entries
    are ignored. A single `*` selects every task. `TASK_TIME_BEGIN` and
    `TASK_TIME_END` cover selected tasks and their nested input routing,
    with parent IDs, inclusive and exclusive times,
    candidate coordinates, anchor, cache result and search counters. These emit
    one pair per operation, not one record per expanded node. Candidate rejection
    records describe the failed input without enabling full tile-state tracing.

    Moving writes a MOVING_PLACEMENT_ROOT record for each starting point
    searched during open placement and the fixed retrace. It identifies
    the Tile, node, target, root_state_limit and number of placement probes.
    The states_including_nested field counts Moving destination states
    across the attempt and its incident routes. The elapsed_us_including_nested
    field measures their combined wall time in microseconds.
    A deep search for a new site allows 32,768 states per starting point.
    The fixed retrace gives each alternative 32,768 divided by the number
    of starting points, with a minimum of 200 states. Each starting point
    has an independent timer and state counter. The branch that found the
    placement also gets the initial search described in section 3.7.8.1.
    MOVING_INPUT_CHECK records input checks taking at least one millisecond
    or exhausting their allowance. It includes the slot, Takeoff, states
    tested, elapsed microseconds and remote blockers retained for reuse.

    SCALEPNR_TRACE_MOVED_OUTPUT selects a driver name and prints each
    retained DST, branch count, placement, result and state count.
    Set SCALEPNR_DEBUG_ROUTE_NET for the same connection to include the
    individual backward search steps. Verbose logging adds time to the search.

## 13.3. Attribution and finished task timing

    `fpga.task_timing` checks selection, nested attribution, scope restoration and
    constant record count for a large simulated search.
    Moving also retains process CPU time on each finished task's `END` record.
    If the stage deadline expires between attempts, those records show which
    recent routing tasks consumed CPU before the scheduler reported an unfinished connection.

# 14. Main routing method

## 14.1. Angle-priority tracing requirements

    **99% of routing should be done using angle-priority route tracing with recursive calls each containing iterator++

    **During angle-priority tracing iterating next hop should be selected by simple mask AND-XOR, no cycles !!!

    **All routing tracing must iterate candidate nodes recursively through the
    space of possible routes.** This applies to every routing stage, direction,
    helper, bounded direction change search and Moving trace. Each recursion frame retains its
    current node and next candidate. Descending explores that candidate's
    continuations; returning resumes the parent's next candidate rather than
    restarting its already explored alternatives.

## 14.2. Permitted search acceleration

    Optimizations, filtering, direction guidance, caches and hints may accelerate
    this traversal, but must preserve its depth-wise node iteration and general
    search algorithm. Do not replace it with repeated searches from the roots at
    increasing depth, or repeatedly reconstruct and re-expand explored prefixes
    to emulate another traversal order. A suspended search must retain the
    continuation needed to resume its node iteration. Memory or performance
    optimizations must not silently change this contract.

## 14.3. Direction-driven placement traces

    Source and Destination Moving use direction-driven traces, not broad route
    searches. Their recursion over input cells is a dependency traversal: each
    nested call tries a new placement and tries to route that cell's inputs. Only bounded
    landing/takeoff helpers perform combinatorial wire search. They retain their
    own search limits; those limits are not input-proof budgets for Moving.

## 14.4. Resolved Tile bounds

    Fixed-endpoint traces check each JUMP's resolved Tile coordinates.
    On either axis a JUMP can end up to five Tiles outside the range between
    its departure and the target, and up to five Tiles outside the full trace's
    start-to-target range. This also bounds a series of small retreats.
    When the backward trace retries the old heading after installing a driver
    with one mapped Crossbar, it still uses that Crossbar for the JUMP bounds
    and physical depth limit.

### 14.4.1. Aim driver placement toward its input sources

        When tracing backward to choose a new driver site, first aim toward
        an input source held by an enclosing move. If there is no held source
        and at least two inputs have placed drivers, aim toward the average
        of their Tile coordinates. Count each input once and exclude distributed
        sources. The old driver position remains the heading for fewer inputs.
        Keep the existing Takeoff probes at the live driver. When using the
        average for direction and the original endpoints are within five Tiles,
        first try sites inside the rectangle containing the input sources and
        sink Crossbar, with five Tiles of margin. For longer connections, keep
        the first reachable site eligible even outside that rectangle. Also
        skip this preference for a driver feeding an enclosing move. Its other
        sinks can lie outside the rectangle. If the first pass skips sites and
        cannot connect, the retry can use the remaining work to try farther
        sites. Neither the direction nor the rectangle proves routability.
        Moving still has to reconnect the inputs before accepting the site.

## 14.5. Driver candidate checks and fallback

    Before selecting a driver placement, Moving Trunks checks that the candidate
    Crossbar admits every JUMP of the traced suffix under these same bounds.
    For a trunk whose endpoints are within twice the direction-switch
    distance, compare the completed inputs at both ends. At the root, if
    there is no existing output tree and the driver has more completed
    ordinary inputs than the sink, try Moving destinations from the placed
    driver first. Exclude distributed sources from both counts. Keep the
    driver fixed during this attempt and reconnect the sink in this call.
    If no placement was installed and the attempt failed, continue with
    the ordinary backward placement search.

### 14.5.1. Try a Forward fallback after a refused Landing replacement

        When the driver has no existing output tree and a Landing replacement
        is refused, the sink may need a different position. This applies to sinks
        in the active placement group and in completed groups. On the first
        pass of Moving Trunks, unwind the backward trace and try tracing forward from
        the placed driver to a movable sink once. Skip this attempt if the
        input comparison already selected a forward trace.
        When another owner blocks the driver, count how many times the
        forward trace installs the triggering connection with neighbors
        held. Count it only when the sink reaches the callback that
        reconnects its other inputs and outputs. If every allowed trial
        reaches that callback and another connection needs a child move,
        start the second pass with the sink. Restore the original placement
        first and check each new route against the live leases.

        If the sink fails, the driver can still move. On the pass allowing
        child moves, continue the backward search after a refusal. If it
        fails, try the forward trace unless already tried in that pass.
        Finish all affected connections before returning success.
        Regression 8.201 checks this order for a blocked driver and a
        reachable sink with five inputs.

### 14.5.2. Try the LUT output after a generated source fails

        When Moving Trunks exhausts its placement attempts, try the original
        LUT output if the generated source has no other routed branches. Check
        the placed sink first and use the same sink-moving search if needed.
        A successful connection selects the LUT output for later fanouts of
        the signal. An existing route keeps its own fabric source and leases.

## 14.6. Nested driver inputs and held sources

    At the root of Moving Trunks, a sink can also drive an input of the
    same driver. If that driver already has a completed branch and the
    current positions fail, check the return connection from the sink.
    Prefer Moving destinations from the existing tree if the feedback input
    has a completed route or a free Landing in the local search table.
    Otherwise try the backward driver placement search first. A longer
    JOINT chain or a replacement may still work, so the check only chooses
    the search direction. When a return connection still needs routing
    in Moving Trunks, rank branch points by distance to the feedback
    receiver. Keep the retained prefix ahead of sibling branches. This
    lets a new sink reach the driver even when the tree extends far
    from it. With completed feedback, continue ranking by distance to
    the old sink. When extending the existing tree, keep the driver
    in place and reconnect the feedback and other
    affected connections before returning. If a forward trace installs a sink
    but needs a neighbor to move, restart that trace from the original heading
    with child moves enabled. Extend the same tree on both passes. Starting
    a backward search at the last rejected sink can force a distant input
    driver to move. If the forward search installs no position, continue
    with the normal backward placement search.

### 14.6.1. Reconnect the held input within the same move

        When a completed enclosing route holds the source of a driver's input,
        aim the backward placement search toward that source. The driver must
        reconnect both the sink and the held input. First try driver sites in
        the rectangle between them with the usual five-Tile overshoot.
        If this skips a site and the first search fails, allow distant sites
        in the existing retry with the remaining scan budget. Keep the current
        placement eligible throughout.

## 14.7. Compatible Landing for packed inputs

    Moving checks that the packed inputs have compatible local Landing paths
    with the selected Landing or Takeoff in place. Inputs of different drivers
    need separate Crossbar nodes.

### 14.7.1. Follow incoming dedicated LOCAL links

        A mapped input can also have a LOCAL predecessor on its own
        Crossbar without an incoming JUMP. Check backward through the
        JOINTs until a distinct LOCAL is reached, visiting each JOINT once.
        A cycle by itself cannot supply the input.

        A dedicated LOCAL link can lead to a disconnected chain. At each
        linked Tile, `localSearch()` follows predecessors until it reaches
        the driving output or a DST with an incoming JUMP.

### 14.7.2. Bounds and leases for remote Landing paths

        Use the same placement state allowance and keep the remote nodes within
        the rectangle between the driver and the candidate extended by the
        seven-Tile held-input margin. Check leases and packed inputs on each
        visited Tile. Only the candidate Crossbar's nodes are reserved here.
        The remote path can still be blocked when a sibling input is routed.

### 14.7.3. Check Const paths before accepting the sink site

        Before accepting a sink site, check that the
        selected Landing leaves a Const path for every moved and rehomed endpoint.

## 14.8. Transit candidates and Landing leases

    During Moving Trunks, check a moved sink's other inputs as well as
    a moved driver's inputs. While neighbors are held, try sink sites
    with free input Landings. If an input could use a transit DST, remember
    that possibility in the current call. Give the driver search its turn
    before admitting those sink sites in the pass with child moves enabled.
    When child moves are enabled, revisit the sites reached with free
    inputs before considering additional transit cuts. Keep only their
    placement keys in the enclosing call. Section 7 defines the shared deadline.

    If the first pass connected all inputs at a site before an output
    failed, remember that site as well. During the short nearby search
    with child moves enabled, skip previously tried slots that never
    finished their inputs when a slot that did is known. Do not charge
    a placement trial for a skipped slot. The ordinary search can still
    try it if the preferred placements fail. Recheck every route when
    installing the placement. Only the site preference survives rollback.

    After installing the placement and its triggering route, finish local
    Const inputs and select compatible Landing paths from the live Crossbar
    state for the remaining inputs. Claim their DST, JOINT and LOCAL nodes
    and pin leases together before reconnecting any of these inputs.

### 14.8.1. Prove replacements before claiming a transit DST

        If a selected path needs a transit DST,
        claim the free nodes first and prove every affected replacement before
        acquiring that DST. For the outer Moving Trunks request, each slot
        shares 131,072 states across its input replacements. A single owner
        can use the remaining allowance. Nested moves keep the 4,000-state
        limit. An enclosing proof with less work left keeps its smaller limit.
        Prove the replacements while the Landing choices are still on the
        recursion stack. If a proof fails, keep the original routes intact
        and release the provisional claims for that choice. Try another
        compatible transit DST at the same slot with the remaining states.
        Continue to the next placement when the choices or states run out.

### 14.8.2. Keep other inputs’ leases occupied during reconnection

        Only the current input can take over its Landing leases. The other inputs'
        resources stay occupied during routing and preemption, including while proving
        replacement paths. Release unused claims when the input recursion returns or
        abandons the placement.

## 14.9. Placement ranking and fixed Takeoff retries

    Placement searches use the old coordinates to rank JUMPs while the new
    endpoint is still unknown. Direction reversal uses the same ordered routing nodes and typed
    Crossbar arcs as the rest of the search. The five-Tile distance triggers
    the reversal. For a placed input, try direct Landing only on a Crossbar
    that maps that input. Check the distance to each mapped Crossbar before
    pausing the Forward timer to start reverse Landing. These filters apply
    to the placed input trace and its occupied Takeoff suffix. The immediate
    Takeoff probe keeps its separate long-JUMP checks, and a movable endpoint
    can still inspect candidate placements. The reversed search can explore the fabric within its
    ordinary time, depth, state and visit limits.

    When a movable sink needs an occupied Takeoff with one displaced route,
    check the common departure once if it belongs to the other driver’s Tile.
    For a transit owner, check whether the next JUMP prevents replacement.
    Try replacement with the endpoints fixed. If that fails and an endpoint
    can move, keep tracing the requester. Wait until it reaches a candidate
    sink before recursively relocating the owner. A partial route can end
    without reaching any placement, even when the owner could move.
    These checks share 4,000 preliminary search states.
    After those states run out, Moving can still trace a path to a sink.
    A complete candidate must prove every affected replacement before the
    router can change the occupied routes.
    In a sink placement scan, direct Landing and longer suffixes share
    32,768 replacement states per physical Takeoff and 65,536 across
    the scan. A smaller enclosing allowance still applies. Exhausting one
    departure leaves work for a different JUMP. The fixed retrace checks
    the accepted placement with its own scan allowance.

### 14.9.1. Skip equivalent chains on a fixed Takeoff retry

        For compact Takeoffs, `fastSearch()` orders SRCs by angle and resolves
        their JUMP targets. `localSearch()` chooses the Crossbar path to each
        SRC, preferring free JOINTs and excluding reserved JOINTs.
        Moving and Fanouts check placement, leases and replacement routes
        in callbacks. Skipping an ineligible target leaves its JOINTs available.

        A selected departure can lead to several continuations. One may
        block the displaced route while another leaves its bypass free.
        Explore these within the same callback. If the callback rejects
        the departure after trying replacements, consume the SRC and
        exclude its occupied JOINTs for the rest of this call.
        Another SRC can still use a different path. A fresh search starts
        with the current leases and reservations.

        **Finish each connection within its active request.**
        If the placed Basic search exhausts, try Moving Trunks from the same call.

## 14.10. Moving fallbacks within the active request

    If the placed Fanout search exhausts or its trunk is missing, try Moving
    destinations from the same call. Both fallbacks retain the original
    connection deadline and keep the existing prefix available to the search.

### 14.10.1. Check first arrivals for remote held Fanouts

        For a remote held Fanout with an incomplete prefix, check the placed
        driver's free first arrivals within the ordinary corridor before deepening
        the retained search. A complete path replaces the partial binding and
        keeps the driver's other branches connected.
        During Moving Trunks, a held Fanout input with an empty binding and only
        distant retained branches checks the mapped driver's first arrivals within
        seven Tiles before tracing those branches deeply. This check uses the
        remaining connection allowance.

### 14.10.2. Try a wider corridor before a nested input move

        Before moving a nearby input in a nested destination call, try the wider
        corridor from the existing driver when a free first JUMP fits that corridor.
        A bounded free proof keeps the input in its current position.

## 14.11. Retry allowances and displaced bindings

    A remote placed trunk without retained branches can use the same
    first-arrival trace after its forward search fails. Use the held-route
    bounds and the remaining Landing allowance before occupied Takeoffs.
    Each terminal arrival receives at most one third of the full retry allowance.
    Allow eight detour JUMPs plus one JUMP per five Tiles of endpoint
    distance, rounded up, with a minimum of sixteen suffix JUMPs.
    If this distance increases the suffix limit, a failed first-arrival
    check can use up to 2,000 remaining Forward states to trace typed
    edges from the placed output, including LOCAL relays before the first
    SRC. Keep the same Tile bounds and the remaining Landing allowance.

### 14.11.1. Account for Moving work and dispatch displaced bindings

        Moving retains its own cumulative time budget and reports a subtotal of the
        enclosing stage's work. The scheduler releases unattempted Fanouts after all trunks complete.
        A displaced binding also tries Moving within its owning request when its
        placed reconnection exhausts in Basic or Fanouts.

### 14.11.2. Stop dispatch on terminal failure

        A hard timeout, stage deadline, watchdog cancellation or exhausted Moving search terminates
        dispatch. Rejected placements can be retried within the active request.
        Unfinished work stays with its owning call until that call completes or fails.

# 15. Routing failure

Capture a terminal failure with the active connection, Tile state, ownership
audit, backward report and failed-net PNG. Stage-wide cancellation records
the active connection and enclosing task CPU times. The failure history also
records the rejection that exhausted a Moving destination's placement search.

## 15.1. Report exhaustion and keep unproved requests active

    Exhausted traces in Moving Trunks (Basic moving), Moving destinations
    (Fanouts moving), Clock, and Const write diagnostics before exiting or throwing
    for the incremental-run caller. An unproved preemption leaves the requester
    search active so it can try another candidate. Moving deadlines and invalid
    task data remain hard errors.
    Partial growth, a leased takeoff, a changed placement, and a `retryable` flag
    are not successful task completion.

## 15.2. Complete-only retries and stage progress

    Moving gives each unfinished input one complete-only attempt at the current placement
    before trying a source move. Each deficient Moving progress window reports the
    active connection, enclosing tasks and engine counters while the search is
    still active. After detection the watchdog continues to report the active
    call tree once per window, even if a nested move has yet to return.
    Reporting consumes no attempts. If every diagnostic attempt completes
    its route, the stage starts a new progress window under the existing deadline.
    An incomplete diagnostic attempt leaves the watchdog armed through the end of
    its diagnostic allowance.
    Moving Fanouts samples distinct unfinished bindings across the stage queues.
    Connections completed during recursive routing count as progress before the
    scheduler removes their queue entries.

## 15.3. Deadline polling and packing diagnostics

    Fixed-endpoint Moving forward traces poll the stage deadline during transit.
    Stage cancellation ends the remaining anchors and records the active connection.
    Forward placement traces also poll during Crossbar transit, including on paths that never reach a Tile eligible for a placement probe.
    Automatic Moving packing traces record every candidate and its result. Full
    Crossbar snapshots and per-slot packing diagnostics are included until the
    trace reaches 1 MiB. After that, when the packing preview rules out a Tile,
    record the rejection without trying its individual slots. A recursive move
    can change occupancy, so discard the preview results when that call returns.
    Set `SCALEPNR_ROUTE_PACKING_TRACE=1` or use candidate
    replay to keep full details throughout the scan.

## 15.4. Cancellation and congestion reports

    The stage scheduler reports deadline or watchdog cancellation, including when it interrupts recursive input or output routing after a placement has been published.
    Report the active output connection and its enclosing Moving request when the
    deadline interrupts a fixed-endpoint trace of a relocated cell's cut output.
    Automatic congestion tracing starts within the 100 ms window before the deadline. Once the deadline has passed, the scheduler records the active connection stack and cancels the search.
    The deadline trace captures the placement Tiles and their mapped Takeoff and
    Landing Crossbars even if the active search remains far from either endpoint.

    Preemption and placement alternatives stay inside their enclosing call.
    Report the active connection and its enclosing requests if a watchdog or
    deadline interrupts the search. A soft failure preserves existing routes
    and leases.

# 16. Shared Crossbar Data

Crossbar configurations read from the device database are compared and grouped
into types. Tiles with the same configuration reference the same type instead
of storing a separate copy of the crossbar configuration for every Tile.
Differences in numeric connectivity, including resolved jump destinations,
require distinct types or subtypes.

## 16.1. Shared tables and read-only lookups

    Distinct crossbar subtypes keep distinct numeric routing mappings, but share
    equal immutable bitmask tables, resolved transitions, and name/connection
    annotation containers. Subtype copies initially share these containers.
    Database preparation detaches only a container being modified, then interns
    equal results using insertion-order-independent content hashes and full
    equality checks. Hash collisions never merge different tables. The temporary
    interning index holds weak references and is destroyed after preparation;
    crossbar types own the shared data for as long as they need it.

### 16.1.1. Use read-only lookups during routing

        Routing uses read-only `get()` lookups on these tables, including missing-node
        lookups, without allocating entries or detaching shared storage. No hashing,
        text matching, or table interning is added to routing searches. Dynamic leases
        and deadend masks remain independent in each tile's `CBState`.

## 16.2. Wires with both routing roles

    During device loading, a wire with both SRC and DST roles can appear as a
    same-Crossbar continuation. Once physical jump arrivals and departures are
    resolved, the loader represents a wire used solely inside that Crossbar as
    one JOINT. It moves the programmable connections and their annotations to the
    JOINT. A Tile with a real jump on that wire keeps the jump roles, so its
    Crossbar subtype can differ from another Tile with the same base type.

# 17. Sparse Routing Neighborhoods And Placement

Database loading builds a numeric crossbar-presence map after assigning the
physical crossbar owners and resolving their subtypes. For this capacity map,
a switchbox must offer at least two distinct outgoing SRCs from one incoming
DST, taking the union of direct exits and exits reachable through joints.
One-to-one transit bridges and local-only fabrics do not count as neighboring
switching capacity. Their routing connections remain available; this rule
only controls packing quotas. Multiple paths to the same SRC count once.
An attached resource view of a crossbar does not count a second time.

## 17.1. Sparse bridge capacity regression

    `fpga.sparse_bridge_capacity` uses neutral node names to check absent neighbors,
    14-lane one-to-one bridges, and branching switchboxes in mirrored layouts.
    It checks sparse flags, preview rollback, and actual packing admission: adding
    a bridge must preserve the 50% quota, while a switchbox can restore full capacity.

## 17.2. Cardinal-neighbor sparsity rule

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

## 17.3. Per-resource placement quota

    `fpga::SPARSE_ROUTING_TILE_LOAD_MAX` in `Tile.h` sets the maximum per-resource
    occupancy percentage, initially **50**. Each sparse tile may occupy at most
    `floor(number_of_positions * SPARSE_ROUTING_TILE_LOAD_MAX / 100)` positions
    of each element type independently. Thus eight positions allow four occupied
    positions, sixteen allow eight, two allow one, and a singleton allows none.
    This is an occupancy quota, not a removal of position bits: any lane remains
    eligible if packing connectivity permits it. A full LUT also consumes its
    paired secondary LUT resource quota.

### 17.3.1. Count dedicated predecessors against the quota

        Packing a tied mux input counts its required dedicated predecessor against
        the same sparse quota. Later placements must leave that capacity available.
        Placing the generated predecessor consumes the capacity already counted for it.

## 17.4. Quota enforcement and packing regression

    The same limit applies to placement, exact-position packing, temporary packing
    previews, generated passthrough cells, and routing-time moves. Pre-smear,
    predicted-capacity and sorting estimates use the reduced capacities too.
    Unassigning a cell or rolling back a preview frees its quota immediately.
    Existing placement caches must be regenerated to evaluate this policy; simply
    loading old placements does not repack them into the new limits.

### 17.4.1. Test quota enforcement on synthetic topology

        `fpga.packing` tests all sixteen cardinal-neighbor combinations, physical
        crossbar versus attached-resource identity, device edges, map regeneration,
        independent quotas for every modeled element type, high-numbered positions,
        exact/ordinary/preview packing, preview rollback, unassignment, singleton
        rounding, and paired LUT resource consumption. Tests use synthetic topology
        and neutral resource names, without a vendor database.


# 18. Device clock resources

The device database identifies clock-capable site pins, dedicated buffer sites,
programmable crossbar nodes, and cross-tile continuations. Database loading
converts these records into the same numeric node roles and masks used by the
rest of the FPGA model. Runtime clock routing does not inspect tile or wire
names. It traverses `local_src`, `local_joint`, `local_local`, `src_joint`,
`dst_by_src`, `joint_src`, `joint_local`, `joint_joint`, `dst_src`, `dst_local`,
and `dst_joint` according to the current node role.

## 18.1. Dedicated wire continuity

    Some dedicated wires pass through tiles without a programmable switch in that
    tile. The loader represents those segments in `local_by_local`. Each entry
    stores a numeric coordinate delta, target crossbar type, target node role, and
    target-node mask. Construction starts from numeric nodes in explicitly loaded
    dedicated-fabric types and expands only their connected tile-connection
    components. This permits pass-through interface nodes to be allocated without
    importing unrelated database wires. If the anchor wire is already a `DST`,
    `SRC`, or `JOINT`, its existing role and number are retained instead of creating
    a duplicate local node.

## 18.2. Buffer placement and clock tree search

    For each declared clock, the router places its dedicated buffer in a compatible
    site whose input and output pins have numeric endpoint mappings. It then routes
    the source-to-buffer connection and builds one shared output tree from the
    buffer to every clocked sink. When a source pin has several legal route-tile
    locals, the router tests their numeric connectivity and commits the first root
    that reaches the initial sink. Later sinks extend the same leased tree, so
    shared clock resources are represented once while each sink route retains its
    complete source-to-pin path.

## 18.3. Stored clock edges and placement protection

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


# 19. Inter-Tile Physical Forks: Intentional Simplification

The loader retains the first inter-CB anchor along each fixed-wire chain.
The Fanout stage uses the supported physical jumps and programmable
Crossbar paths to route each logical sink.

# 20. Intra-CB Wire Continuity

Programmable connections within a Crossbar use its directed LOCAL and JOINT
paths, with SRC departures and DST arrivals at the boundary. A physical wire
used solely within the Crossbar becomes one JOINT during subtype population.

A routing jump must connect different Crossbars, including when its numeric
SRC and DST lane IDs match. Population removes all zero-displacement
entries from `dst_by_src` after JOINT conversion. Forward and reverse
resolution also check the owning Crossbar, including for attached resource
Tile views.

# 21. Tile Routed Nets

Each tile keeps a list of routed nets that currently use any node of that tile.
The list is an index for local routing decisions; ownership of the concrete
route remains with the sink instance route vector.

When a route is committed, every tile touched by its wire fragments must
reference the route net. When a net is unrouted, all tile references to that net
must be cleared.

## 21.1. Binding registration and owner order

    Each authoritative binding registration records the first and last fragment
    positions touching the Tile. Update those positions as the route is published
    so the Tile's owner index reads only the relevant span.
    Emit owners in registration order while reading those fragments. A binding
    appears once per typed node and qualifies for transit if any of its fragments
    does. Shared replicas contribute only explicitly reserved compact anchors.

## 21.2. Endpoint identity index

    Each net also indexes physical route bindings by complete endpoint identity:
    source instance and pin, sink instance and pin, and route identity. Appending a
    new branch updates this index in expected constant time; erasing or retargeting
    a binding invalidates and lazily rebuilds it. Duplicate endpoint identities are
    counted and remain available to consistency-repair code. This avoids quadratic
    binding scans on distributed or high-fanout nets without weakening physical
    ownership checks.

# 22. Node Lookup

`findNetByNode(tile, node_type, node, transit_only)` searches only nets
registered on the tile and then scans their route fragments.

With `transit_only = true`, a local-to-exit fragment at route depth 0 is not a
valid victim. This protects a signal that starts from the tile from being
preempted by another signal that also wants to start from the same tile.

# 23. Unrouting

`unrouteNet(net)` removes all dynamic routing ownership for the net:

- source jump leases are cleared from tile crossbar state,
- transit destination leases are cleared from tile crossbar state,
- final tile pin leases are cleared,
- route fragments are removed from the owning route vector,
- tile routed-net references are removed.

Deadend masks are not removed by unrouting. They describe explored bad
directions, not active route ownership.

# 24. Joint Paths

Joint usage is part of the wire fragment metadata. A route that uses a joint can
be found by node lookup, and a free joint path can be used by a new local start
when the exit node is free.

Outgoing source enumeration must include joint-mediated paths. A local or
destination node with `node -> joint -> src` connectivity is routable even when
there is no direct `node -> src` arc. The crossbar outgoing-source index must
therefore be rebuilt from both direct masks and joint masks after loading or
constructing a crossbar type.

# 25. Route Direction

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

## 25.1. Output buffer sink direction

    The final segment into an output buffer is still a sink-input route. An OBUF
    input pin is handled as the route destination and must be leased through the
    destination local path, not used as the route source.

# 26. Direct Resource Routes

Some source and sink pins are connected by tile-local or dedicated resource
fabric rather than by crossbar source nodes. If a source pin has mapped output
nodes but no routable crossbar output candidate, the router may represent the
connection as a direct resource route. The route contains tile-pin fragments for
the source marker and final sink pin; only the final sink pin is leased.

This rule is generic: it depends only on abstract source/sink pin mappings and
absence of a routable crossbar output candidate, not on any vendor-specific
resource name.

# 27. Regression Tests

Regression fixtures live in `src/tests`. Focused tests, including focused
placement tests needed to reproduce a bug, may be run individually. Do not run
the entire standalone placement suite as part of the routing regression gate.

## 27.1. Routing test scope

    Exclude both `placing.*` and `puzzle.placing*` from ordinary routing regression
    runs; select any required focused cases separately and report their results
    separately. The bulk generated placement suite under `tests/placing` remains
    opt-in. Packing and routing correctness regressions remain included.
    Placement performed inside an explicitly requested full PnR run is unaffected.
    Use a `gpt-6-sol` test runner to execute tests and return a one-page analysis of
    the results and logs before deciding on fixes or further investigation.
