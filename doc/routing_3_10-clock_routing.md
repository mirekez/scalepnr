## 3.11. Clock Routing (test family 11)

    Clock routing is the first top-level stage and is implemented by `RouteClocks`.
    It is independent from the four ordinary routing stages and from Const routing.
    Clock tree search reads the forward SRC mask. Any request to learn a mark
    goes through `TraceRouteForward` and its complete next-Tile SRC-mask condition.
    A direct destination anchor does not need an outgoing jump. Dedicated
    LOCAL-only pass-through edges have no SRC to mark.

### Tree traversal

Both a single sink and a batch of sinks use `searchClockTree()` in
`FastSearchDevice.cpp` to enter `fastForwardSearch()`. The clock tree supplies its
starting nodes and two callbacks. The first callback recognizes a reached
sink. The second checks each proposed edge for occupancy and Tile visits
and records the first parent of an admitted node.

Each recursive call handles all clock nodes at one distance from the current
tree before passing the next distance layer to `fastForwardSearch()`.
`localForwardSearch()` supplies one Crossbar edge at a time so a multi-edge
path within one Tile has the same cost as elsewhere in the tree.
`visitClockTreeEdges()` calls `visitAdjacentLocalNodes()` for local arcs first.
A dedicated LOCAL link or a physical JUMP can then enter a different
Tile. The search checks each edge as it finds it. The distance layers
exist only during this blocking call.
The single-sink search stops at the first eligible endpoint. A batch
records the first endpoint for each sink and stops once all are reached.
