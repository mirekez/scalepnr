## 3.4. Takeoff route (test family 4)

    Takeoff is a situation where forward or backward search finds a route to a source local resource from some transit anchor near to source Tile.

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
