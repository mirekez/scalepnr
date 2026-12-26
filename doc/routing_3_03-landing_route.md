## 3.3. Landing route (test family 3)

    Landing is a situation where forward or backward search finds a route to a destination local resource from an anchor near to destination Tile.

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

        The reverse endpoint search leases the sink LOCAL, intermediate nodes
        and incoming DST before tracing the next JUMP. A recursive call sees
        those leases in the Crossbar busy masks. A LOCAL and a JOINT with
        the same number use separate bits. A proposed Takeoff cannot preempt
        any resource used by its own Landing path.
