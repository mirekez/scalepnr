## 3.6. Fanouts and trunks (test family 6)

    Fanouts are all sinks in a net except the one, which belongs to a trunk. The first shortest path from driver to any sink is a trunk, other are fanouts.
    Fanouts route separately after all trunks are routed in current run/chunk.

    Each non-Moving connection starts with 15 task levels. When a Fanout
    attempt shortens the retained branch, the same task can continue from
    its new end one level deeper. The first attempt counts as level one.
    A new child connection starts with all 15 levels. Its return leaves the
    enclosing count unchanged. STEP limits the path within each attempt.
    The three-visit rule counts entries into one Tile on the active path.

    When a retained DST is already on the sink Crossbar, Fanouts can check
    for a free return before preemption. It does this when immediate Landing
    needs occupied JOINTs or an available SRC can leave the Crossbar.
    It tries five Tiles of overshoot and retries
    within seven if the first pass encountered an eligible JUMP there. Both
    passes share up to 8,000 states from the existing Landing allowance.

### 3.6.1. Fanout predecessor checks

        Before spending the ordinary Fanout allowance, check free predecessors
        inside the bounds of the retained starts. For a held Fanout input in Moving
        Trunks, the Landing check limits a chain of JUMPs to seven Tiles of
        overshoot from the range of eligible starts and the sink. It applies those
        bounds even when each individual JUMP would fit. A dedicated LOCAL that can
        shift the reverse start to another Crossbar leaves the proof inconclusive.

### 3.6.2. Shared replacement budgets

        An ordinary Fanout shares 4,000 replacement states across its cut candidates,
        their owners' retained prefixes, and reverse reachability checks.
        The placed Forward checks in Basic and Moving Trunks use the same allowance.
        Before Moving destinations relocates a Fanout sink, a mapped driver Takeoff
        can use the remaining Forward allowance to try a wider JUMP it already saw.
        For a held Fanout input, use the mapped driver's reserved Forward work
        before the deep retained scan when nearby Landing needed wider bounds
        and the driver is within five Tiles of the sink.

### 3.6.3. Landing and retained Forward work

        When the nearby checks spend the initial Landing work, let the selected
        remote Landing use the remaining work before reserving it for Forward.
        Basic leaves its remaining connection time for Moving Trunks when the
        replacement proof uses up the placed search's states.
        Fanout inputs of a held Moving cell share one placed allowance across the
        replacement candidates for that input. The allowance also applies when the
        retained tree is empty and the input trace starts at the driver.

### 3.6.4. Protected inputs and nearby reconnection

        Bound replacement proofs in the placed reconnection of a protected input
        or output, or when that reconnection precedes endpoint relocation. Share
        the allowance across the occupied candidates of that placed attempt.
        When the placed Forward trace of a nearby moved input fails, or a moved
        input reaches an occupied path, check for a free backward Takeoff. Try up
        to four JUMPs in the five-Tile corridor, then retry within seven Tiles if
        the first check excluded an eligible anchor. Share the Landing allowance.
        When a nested trunk move reconnects a moved output to a nearby sink, try
        free Backward routing at that placement before Moving the sink. Check
        five Tiles first, then use the same allowance for an eligible wider JUMP.

### 3.6.5. Distant trunk departure checks

        After the short backward check, a distant placed trunk can try free first
        Takeoff arrivals within seven Tiles of the driver-to-sink corridor. A later
        JUMP may need the wider bounds even when the first arrival fits within five
        Tiles. Allow up to eight suffix JUMPs and 1,000 states from the same Landing
        allowance before tracing forward or moving the driver.
        In Moving Trunks, check free first JUMPs outside five Tiles first when a
        mapped Takeoff has such a anchor. For a nearby placed driver, check up to
        six total JUMPs under one state allowance across Landing entries. Allow
        up to twelve suffix JUMPs for remote drivers. Other arrivals can use the
        remaining states.

### 3.6.6. Remote held inputs and Fanout placement

        For a remote input held by Moving Trunks, check longer first arrivals
        after the shallow driver placement scan fails and the earlier narrow
        proof saw a free predecessor outside its five-Tile corridor. Use the
        same free state allowance for up to twenty suffix JUMPs in the seven-Tile
        proof. Check whether the physical JUMP spans can cover that distance
        before retrying.

### 3.6.7. Placed Fanout retries

        In both Moving stages, moving the driver can disconnect its other inputs.
        For a remote held input with a movable driver, try a free route between
        the placed endpoints after the shallow arrival check fails. With equal
        overshoot limits, a longer path can stay inside the same corridor.
        With distinct limits, require a wider predecessor. Fixed drivers keep
        their direct Takeoff check. Charge up to 8,000 states across Landings
        to the shared free placement allowance. Give each direction half of the
        placed proof allowance and let Forward use any unspent Backward states. Submit
        a complete route through the same placement checks as any other
        Takeoff. If it fails, continue the placement search in this call.
