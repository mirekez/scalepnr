## 3.8. Moving drivers (test family 8)

    All Trunks which failed to route are scheduled for Trunks moving substage which finds new places for drivers.
    Moving drivers function traces a direct route from a sink or trunk anchor point. Moving Trunks substage tries to move both sink and driver.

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
