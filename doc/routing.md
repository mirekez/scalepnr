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

Use four blocking search functions for signal routing.

| Function | Responsibility |
|---|---|
| `visitAllFastForward()` | Choose outgoing JUMPs by angle toward the sink and recurse at each reached DST. |
| `visitAllFastBackward()` | Choose incoming JUMPs by angle toward the driver and recurse through their SRCs. |
| `visitAllLocalForward()` | Follow successor arcs through LOCALs and JOINTs in one Crossbar. |
| `visitAllLocalBackward()` | Follow predecessor arcs through LOCALs and JOINTs in one Crossbar. |

Only the fast engines choose JUMP order. They try direct exits first.
A path through one JOINT consumes one additional depth level. The local
engines explore longer chains within the same STEP and call the waiting
continuation while the path is live. Takeoff, Landing, Moving and
preemption use these same functions. Keep the root budget and timer
through each recursive descent. Return to the next choice on rejection.
Never enqueue a continuation.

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

   4.1. **Moving Destinations** first tries to move only the failing
   sink. It can fork from a connected fragment of the same physical
   output while preserving the other Fanouts. It restores connections
   affected by the move and invokes Moving Trunks when necessary.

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

At a reached Crossbar, the trace calls `visitAllMappedPinPaths()` to check the
local path and invoke the packing callback. The callback retraces
the route with the proposed position fixed and reconnects the
affected inputs and outputs. A refusal consumes the current choice.
The trace advances to a different node. Success ends the search.

First hold neighboring cells fixed. If an incident connection
needs a neighbor to move, restore the original state and trace
once more with recursive moves enabled. Each fast or
local search root renews the connection timer and starts its
own search timer. Each slot submitted for fixed
retracing counts toward the placement limit, even on the same Tile.

#### 2.4.2.2. Follow incoming JUMPs

A DST deadend mark limits backward transit. Besides checking for an
existing source or anchor, the backward trace can consider a marked
arrival if placing the driver there could finish the connection.

Trace backward from the mapped input through the loaded incoming JUMPs. Prioritize the angle toward the old source, then shorter hops within
the same direction. Use existing numeric mappings, not wire-name lookups.

At an SRC, try the directly connected DSTs first. For indirect transit,
`visitAllRankedDstRow()` reads `CBType::dsts_reaching_src` in angle order,
skipping the direct DSTs. Crossbar population includes paths through
arbitrary LOCAL and JOINT chains in this table. The table describes
connectivity without considering leases.

For one selected DST, `visitAllLocalBackward()` checks the live LOCAL and
JOINT rows against the blocked nodes and remaining STEP depth. It calls
the next JUMP while the current path is still on the stack. Acceptance
ends the search. Refusal advances to the next DST. If STEP stopped a
branch before it reached the DST, a shorter path to that relay can
still succeed within the same STEP.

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
            choice. The blocking search retains its heading and untried choices
            on the stack. A rejected child resumes the current search without
            repeating earlier placement probes. Keep all blocked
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
        When proving a later trunk, make the old approaches of already
        proved trunks on that output available in the search view.
        Their new paths remain reserved. If the new path still uses a JUMP,
        another trunk can branch from its arrival. If it no longer uses
        the JUMP, another trunk can take it over. Regression 8.210 checks
        both cases before and after installation.
        Check incoming paths before tracing from the new driver. Bound incoming
        JUMPs by the rectangle containing the fork, driver placement and every
        start of that check (mapped output LOCALs or connected DSTs), extended
        by the trace's overshoot allowance. Regression 8.182 checks that a second
        mapped output can widen this rectangle.
        For a fork on the first JUMP, spend at most a quarter of the fixed trace budget
        so dense incoming lanes cannot delay a short Takeoff. If the released
        prefix includes an earlier JUMP, the reverse check can use up to one
        hop allowance or a quarter of the remaining output work, whichever
        is smaller. A fully explored disconnected component rules out that
        fork. A cutoff leaves it open. Regression 8.182 checks both cases.
        For a direct connection, search forward from the new driver's output
        LOCALs to the fork with up to a quarter of the remaining states.
        For a distant fork, try one STEP in the forward direction. This lets
        another Takeoff reach the fork before a winding approach can consume
        ten STEPs. If the short incoming check and the forward STEP both
        reach their limits, check the incoming paths again before tracing
        backward. Use at most one hop allowance or a quarter of the output's
        remaining work, whichever is smaller. Only repeat the check if this
        permits a larger search. Exhausting the incoming paths proves the
        driver cannot reach that fork and allows the existing split checks.
        Otherwise, after a state or depth cutoff, trace backward from that
        exact fork with the remaining work. A nearby fork would switch
        straight back to Forward, so it keeps the full ten-STEP depth.
        If that nearby search reaches its limit, reject the placement
        and preserve the tree. Regression 8.182 checks both distances.
        Both directions see the
        same occupied nodes, released trunk and retained branches.

        If all driver exits fail before the limit, skip the backward search.
        When the fork is unreachable, try the next JUMP on each surviving
        branch. Reconnect the largest remaining subtree first so that smaller
        branches can join its retained JUMPs. Keep every proved trunk in place.
        If a downstream branch survives, reconnect every load ending at
        the blocked fork during the same move. Each input needs a complete
        Landing, whether it owned the shared JUMP or referenced it. Reject
        the move if any input fails. Regression 8.198 covers two independent
        LOCALs at one fork and failure of the second Landing.
        If the last JUMP is unreachable, reconnect a shared input
        during the enclosing move. This applies when all bindings
        end at the same cell and port, or when other packed loads
        fork directly from the owner's input LOCAL and share its pin.
        Sharing only a DST leaves independent Landings. Regression
        8.210 checks both cases. Roll back if any connection fails.
        If the last DST of a private branch is unreachable, keep a sibling
        tree of the same output and route the private sink through a new
        Landing during this move. If no tree survives or the sink cannot
        reconnect, roll back the move. A cutoff alone does not justify
        splitting the tree or releasing a private branch.

        At each proposed placement, set one allowance per moved output.
        If the first retained fork is farther than the overshoot limit
        on either axis, allow 8,000 states per branch of that tree, up to
        131,072 states. A private route keeps its short probe while a
        shared fork can justify more work to preserve its branches.
        Closer forks start with 131,072 states. Regression 8.182 checks
        a distant fork whose two branches need the larger allowance.
        Advancing to another JUMP or splitting the tree consumes the same
        allowance. Exhausting it rejects this placement without declaring
        the fork unreachable. Other outputs and child moves keep their
        own search limits.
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


# 3. Routing functions. They can use each other or intersect.

    These chapters describe how routing algorithms applied in different routing situations.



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


::: {.include file="routing_3_01-backward_trace.md"}
[Backward Trace](routing_3_01-backward_trace.md)
:::

::: {.include file="routing_3_02-forward_trace.md"}
[Forward Trace](routing_3_02-forward_trace.md)
:::

::: {.include file="routing_3_03-landing_route.md"}
[Landing route](routing_3_03-landing_route.md)
:::

::: {.include file="routing_3_04-takeoff_route.md"}
[Takeoff route](routing_3_04-takeoff_route.md)
:::

::: {.include file="routing_3_05-preempt_route.md"}
[Preempt route](routing_3_05-preempt_route.md)
:::

::: {.include file="routing_3_06-trunks_fanouts.md"}
[Trunks fanouts](routing_3_06-trunks_fanouts.md)
:::

::: {.include file="routing_3_07-moving_sinks.md"}
[Moving sinks](routing_3_07-moving_sinks.md)
:::

::: {.include file="routing_3_08-moving_drivers.md"}
[Moving drivers](routing_3_08-moving_drivers.md)
:::

::: {.include file="routing_3_09-const_routing.md"}
[Const routing](routing_3_09-const_routing.md)
:::

::: {.include file="routing_3_10-clock_routing.md"}
[Clock routing](routing_3_10-clock_routing.md)
:::

::: {.include file="routing_3_11-fast_search.md"}
[Fast search](routing_3_11-fast_search.md)
:::

::: {.include file="routing_3_12-local_search.md"}
[Local search](routing_3_12-local_search.md)
:::

# 4. Remote Fanouts with fixed endpoints

Start the forward trace at the mapped output LOCALs.
Use `visitAllLocalForward()` for indirect SRCs inside each Crossbar. The trace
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

    After Moving Destinations exhausts sink placements, fixed-endpoint
    recovery can also reach an occupied final JUMP from a retained branch.
    If the free driver trace fails and no retained Landing allowance was
    set aside, use the driver's remaining Landing work for the paired
    SRC and DST proof. Regression 7.43 checks that the owner takes its
    bypass and the requesting driver keeps its sibling connected.

# 5. Active path marks

A candidate path can visit one Tile up to three times. Each Tile's `CBState`
stores the active net and its visit count. A nested search for another net
counts its own visits and restores the parent's count on return. Restoring
leases leaves both fields untouched. The forward and reverse directions
share the count at their join. A revisit must use
different nodes. Backward endpoint searches reserve SRCs, DSTs, JOINTs
and LOCALs in the Crossbar busy masks while following a branch. Each frame
releases only its own temporary leases on return, including when the search
succeeds or is cancelled. Existing route leases stay in place.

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
    When a moved cell's input reaches a DST, its local search timer pauses
    while Moving assigns the remaining inputs and proves any transit
    replacements. Those searches keep their own timers. The connection
    deadline and the shared input state budget remain active.
    When retracing a fixed driver with known output Tiles, skip placement
    probes outside those Tiles. Other Tiles can still carry transit JUMPs.

# 7. Connection deadline

The outer routing request starts a connection timer of twenty seconds by default.
Set `SCALEPNR_ROUTE_CONNECTION_TIMEOUT` before startup to select a positive
whole number of seconds. Empty, zero and invalid values keep the default.
Each new fast or local search root first checks the current
connection deadline. If it is still live, the root gives the connection
the full configured interval from this point. This includes nested roots
in Moving and preemption. Returning to the caller keeps the latest deadline.
Recursive expansions and STEP retries using the same search budget leave
it unchanged. A connection with many roots can exceed the configured
interval in total. The stage deadline stays fixed.

Each fast or local search root holds its state counter and timer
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
    Forward and backward searches share ordered arrays of SRC offsets and DST directions for each heading. The forward search iterates offsets and lanes directly. When a route fails, the loop checks the next lane against current occupancy. For a typed arrival, visitAllForwardRelays() tries JOINTs and then LOCALs after the direct SRCs fail. For a filtered SRC mask, compact Crossbars use a 256-bit mask of the ranks present in that row, while wide Crossbars scan the ordered offsets directly.
    Population resolves each SRC against the actual target Tile and its valid DSTs. It keeps the first wire annotation for each distinct (Tile, DST) in the loaded order.
    Forward tracing iterates `dst_by_src` directly. Backward tracing reads `src_by_dst`. Both tables use offsets from the current Tile, including attached resource Tiles.
    Two Tiles need distinct CBTypes if their incoming or outgoing JUMPs differ. Until deferred types are active, the loader retains the original mappings for later resolution.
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
        normally start the second pass with the sink. Restore the original
        placement first and check each new route against the live leases.

        If a held sink site connected every input but failed downstream,
        compare the ordinary inputs already routed before the move. Retry
        the blocked driver first when it has none and the sink has one or
        more other inputs, all connected. Estimate the longest driver
        input distance at the sink. It must be shorter than both the
        current longest driver input and the connection being routed.
        Keeping the sink in place then preserves its routes without
        trading the original distance for another long input. Regression
        8.209 covers this case.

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

        A dedicated LOCAL link can lead to a disconnected chain.
        `visitAllDedicatedInputs()` follows the link to its source Tile and
        resumes local search there. The placement check needs to reach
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
        shares 32,768 states across its input replacements. A single owner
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

        Moving asks `visitTakeoff()` for a compact path (`TakeoffSources`)
        or a complete first departure (`TakeoffJump`). Both requests use
        the same SRC scan. A compact path can require a particular SRC;
        otherwise the scan visits eligible SRCs in angle order. It prefers
        free JOINTs and excludes reserved JOINTs. For a complete departure
        it examines the physical targets while the selected path is active.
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
