## 3.2. Forward tracing (test family 2) - to fixed anchor or moving sink

    Forward tracing is universal engine used in all routing algorithms to execute a routing search from some source anchor to some destination anchor.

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
