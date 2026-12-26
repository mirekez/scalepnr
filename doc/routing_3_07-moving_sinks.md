## 3.7. Moving sinks (test family 7)

    All Trunks or Fanouts which failed to route are scheduled for Trunks/Fanouts moving substage which finds new places for drivers/sinks.
    Moving sinks function traces a direct route from a driver or trunk branching point. Moving Trunks substage tries to move both sink and driver.

    Trace forward from the driver's mapped LOCAL or a source-connected retained
    branch, aiming toward the original sink. At a reached Landing, check the
    exact packing position, input reservations, and output Takeoffs. Suspend
    the speculative Forward leases while retracing that fixed site. This retrace
    uses the reached path's JUMP count and proves any Takeoff replacements before
    claiming their nodes. When the retrace would take an occupied departure
    and child moves are enabled, first check whether the proposed sink can
    reconnect its existing output branches. If it cannot, refuse the departure
    before moving its owner. Recheck the outputs with the new leases in place
    before publishing the move.

    A pending output can also make distant placements impractical. If every
    held trial connects the inputs and fails on an output, compare the first
    trial with the original sink. If it covered less than half the distance,
    use the existing nearby search before trying to move neighbors. Keep the
    ordinary search available when the nearer sites fail.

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
        by increasing free direct DST count. Use that rule again when
        leasing the other inputs after the fixed route is in place. This
        gives the least flexible pins first choice of the remaining DSTs.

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
