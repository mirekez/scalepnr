## 3.11. Clock Routing (test family 11)

    Clock routing is the first top-level stage and is implemented by `RouteClocks`.
    It is independent from the four ordinary routing stages and from Const routing.
    Clock tree search reads the forward SRC mask. Any request to learn a mark
    goes through `TraceRouteForward` and its complete next-Tile SRC-mask condition.
    A direct destination anchor does not need an outgoing jump. Dedicated
    LOCAL-only pass-through edges have no SRC to mark.
