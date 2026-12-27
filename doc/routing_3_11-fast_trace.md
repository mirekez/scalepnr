## 3.11. Angle-guided fast tracing

`TraceRouteForward::run()` starts a STEP pass in `fastForwardSearch()`
in `FastForwardSearch.cpp`. The backward ingress visitor starts the
corresponding `fastBackwardSearch()` in `FastBackwardSearch.cpp`.
Each pass owns its fixed settings, with references to the root budget
and results. A step holds only the limits and leases of the active path.
One-hop probes use the same directional entry points with a callback
that decides the outcome at the first JUMP.

The forward and backward engines own JUMP order. Each calls the [Crossbar searches](routing_3_12-local_search.md)
to cross a Tile and receives reached nodes synchronously. The next Tile
search runs inside the callback, while the previous heading, live path
and leases are still on the stack. On rejection, the engine continues
with its remaining choices. No tracer advances a JUMP cursor.

See [backward tracing](routing_3_01-backward_trace.md) and
[forward tracing](routing_3_02-forward_trace.md) for the call sequences.

### 3.10.1. Target direction

        The trace tries the target direction first, then nearby angles. At the
        same angle it prefers shorter JUMPs. `localForwardSearch()` uses `tryJoint()`
        to walk connected LOCALs and JOINTs. It excludes busy or reserved nodes
        and tracks the active chain with masks. If a child fails, the parent
        tries its next choice. Hops away from the destination remain eligible.

        On wide Crossbars, a forward scan reads the sixteen lane bits for
        each offset in angle order. A backward scan intersects the remaining
        DSTs with each incoming direction mask. Both remove a selected node
        before its callback and exclude newly busy nodes when it returns.

        When checking whether a sink can be reached in three JUMPs, each
        arrival at the first relay has its own reachable SRCs. The check
        follows each of those SRCs once per Tile. This is safe because the
        check only collects reachable sink DSTs and leases nothing. The
        subsequent route search still verifies the complete path.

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

        For a mapped pin, searchMappedPin() checks every reachable node at one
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
        exits, localForwardSearch() visits each available LOCAL and JOINT at most once.
        It expands one layer per recursive call and records the first path to
        each exit. A layer with no new nodes ends the recursion. Cycles and
        converging chains cannot multiply the number of node visits.

        The trace selects exits in angle order. The scan removes a choice
        before invoking the callback. Each SRC in forward transit and each DST
        in reverse transit can reach that callback once per pass. The bound
        applies separately to each Crossbar scan. A deeper STEP can start a
        new scan after a depth cutoff. A fresh search reads the current leases.
        When a chain reaches a possible exit, check eligibility before signaling
        that the path to that exit would need another STEP.

        Each local engine follows directed arcs inside a Crossbar without filtering
        them by angle. Takeoff starts at the output LOCAL and follows successors
        to a SRC. Landing starts at the input LOCAL and follows predecessors to
        a DST. Both can cross any number of LOCALs and JOINTs within the search
        budget. The compact endpoint table covers paths with up to two JOINTs.

        After ordinary departures fail, a forward trace can follow a
        dedicated link to a mapped input when the current LOCAL has an
        outgoing link to an actual neighbor. The same CBType can appear
        beside different neighbors. Check the target Tile and its base
        Crossbar type before entering the search. Regression 8.118 checks
        that an unmatched link consumes no search states. Regressions
        8.195 and 8.200 also guard against rescanning unrelated transit DSTs.

        For a dedicated LOCAL link, followDedicatedOutputs() resolves the exact
        target Tile and followDedicatedInputs() uses the incoming link index.
        Both resume local traversal in the reached Crossbar with the same
        STEP, time limit, state allowance and path callbacks.

        For transit, the fast search selects the reachable exits and
        orders the JUMPs by angle and distance. For each selected exit,
        use `localForwardSearch()` forward or `localBackwardSearch()` backward.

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
        to the same driver. It asks `findLocalInputPath()` for the remaining path and commits
        only the new arcs and input pin. If a lease fails, the sibling keeps its route.

        When several fanout branches compete for search time,
        `fastSearchCanReachStart()` walks backward from the mapped sink pins to
        check whether any branch can reach them through free nodes. It shares
        the predecessor traversal with the occupied Takeoff check. Only an
        exhaustive result can rule out every free connection. Hitting a limit
        leaves the branches eligible.
