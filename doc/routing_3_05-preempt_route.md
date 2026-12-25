## 3.5. Route Preemption (test family 5)

    Preemption allows Takeoff or Landing functions to break already existent fabric-to-fabric connections (JUMPs) inside crossbar to help current Takeoff or Landing.
    Preemption must find another way to reconnect preempted transit route before breaking it.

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
