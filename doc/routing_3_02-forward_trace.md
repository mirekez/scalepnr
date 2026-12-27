## 3.2. Forward tracing (test family 2) - to fixed anchor or moving sink

Forward tracing starts at a source or retained branch and searches toward
a fixed destination or a proposed sink placement.

`TraceRouteForward::run()` in `TraceRouteForward.cpp` binds the origin,
heading target, overshoot target, state budget and STEP depth in a
`ForwardPass`. The recursive calls in `FastForwardSearch.cpp` share that
pass. Each child gets a `ForwardStep` for its path, including its depth,
cutoff flag and temporary leases. The parent state ID is for diagnostics.
The monotonically increasing state count does not represent queued work.

### 3.2.1. Exit order and sink validation

`TraceRouteForward::fastForwardSearch()` defines the local callback
`searchForwardCrossbar()` once per Crossbar. The engine tests an exact root join when required, then calls
`visitSourcesByAngle()` for direct SRCs. A trace restricted to a mapped
arrival ends after the direct phase. Otherwise the engine tries eligible
LOCAL terminals and finally paths through intermediate LOCALs and JOINTs.
For this last step, `visitForwardTransit()` runs in bridged mode with the
remaining depth. Preemption runs this same trace against projected
leases. Its optional filter skips an indirect SRC if none of its JUMP
targets can continue the replacement. The trace emits typed edges for
each accepted detour so the caller can verify the retained branches.

`localForwardSearch()` calls the departure callback while its path is live.
`visitForwardJumpTargets()` calls the trace for one resolved target at
a time. Each target can enter another recursive search, try sink placement
or reject the route. On refusal the parent
continues from the next choice with its original heading and STEP.
A successful callback ends the traversal immediately.

### 3.2.2. Fixed Landing and nearby Takeoff

        When a fixed Landing search finishes without inspecting the previous
        Crossbar, trying a different internal chain to the same SRC cannot change
        that result. Keep alternate chains when Landing can return to that
        Crossbar or the search reached its limit.
        A mapped driver within five Tiles can try its Takeoff exits after a failed
        reverse probe. Choose branch points by distance to the mapped sink before
        applying attempt limits.
