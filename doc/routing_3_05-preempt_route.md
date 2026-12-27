## 3.5. Route Preemption (test family 5)

    Preemption allows Takeoff or Landing functions to break already existent fabric-to-fabric connections (JUMPs) inside crossbar to help current Takeoff or Landing.
    Preemption must find another way to reconnect preempted transit route before breaking it.

### 3.5.1. Replacement depth and visit limits

        Prove a detour for each displaced owner before changing any route.
        The fragment immediately before the cut stays in place and supplies
        the only start. A compact JUMP whose destination is requested belongs
        to the cut, even when the following fragment holds its DST lease.
        If any proof fails, keep the original routes and leases and let the
        requester continue with its next candidate.

#### 3.5.1.1. Search roots

            fastSearchReplacement() starts a one-second timer and gives the
            root at most 32,768 states, subject to the caller's remaining work.
            searchReplacementPath() supplies the endpoints, retained visits
            and projected leases to TraceRouteForward::run(). All reverse
            checks, recursive calls and STEP passes use that same budget.

            TraceRouteForward::fastForwardSearch() calls searchForwardCrossbar()
            at each arrival. Direct SRCs precede paths through LOCALs and
            JOINTs. Each JUMP continues the same trace while the current
            Crossbar path stays leased. An exact retained DST finishes the
            detour. At an input LOCAL, searchLocalEndpoint() works backward
            from that pin to the arrival within the remaining STEP depth.

            Only the proof sees the proposed releases and requester claims.
            A claim overrides a release. The trace returns typed edges so
            preemption can verify every shared fragment. Failure or timeout
            leaves the original prefix and live Crossbar leases intact.

            searchBackwardComponent() can rule out a closed target component.
            If the forward search encounters many failed arrivals, it can
            also check the last four JUMPs backward. Apply these distance
            bounds only if the check completes. An incomplete check leaves
            the forward search responsible for deciding reachability.

#### 3.5.1.2. Tile visits in replacement suffixes

            Count visits in both the retained prefix and tail. The shared
            RouteTileVisit guard counts each new entrance in the projected
            Crossbar and restores it when the recursive call returns.
            Reject a fourth entrance before accepting the replacement.

### 3.5.2. Retained arrival and bridged SRCs

        Keep the same origin through every STEP of the detour.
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
        included, before tracing a replacement from the retained fragment.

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
            fork. For an input LOCAL, use `searchLocalEndpoint()` in reverse once per suffix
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

### 3.5.8. Replacement depth

        Try the direct connection before the normal STEP passes. Each
        intermediate LOCAL or JOINT and each JUMP consumes one level.
        Add the minimum Landing depth to the remaining JUMP estimate.

        Before deepening an off-Tile replacement to an input LOCAL, check
        its incoming component under the requester and released route leases
        when the reverse topology is complete. Reject an origin only if the
        component is exhausted without reaching it. A bounded check that
        reaches its limit leaves the origin eligible for the forward proof.

### 3.5.9. Local detours

        A contested Landing JOINT can leave a surviving arrival on the
        input Crossbar. Try searchLocalEndpoint() there first. A path that leaves
        and returns must keep that arrival and respect the Tile visit cap.

### 3.5.10. Sharing proved replacements

        Two displaced bindings with the same physical driver and identical
        retained prefix may use the same new edges from the cut. The second
        path must follow the same directed edges until it branches away.
        Store the common part once and attach the second binding at the fork.
        A completed sibling outside this cut never supplies a new origin.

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
