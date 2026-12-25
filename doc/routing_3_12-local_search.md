## 3.12. Crossbar search

`localSearch()` follows directed arcs inside a Crossbar. Forward transit
starts at a DST or output LOCAL and looks for a SRC. Reverse transit starts
at a SRC or input LOCAL and looks for a DST. LOCAL and JOINT traversal
uses connectivity and live leases. The fast search supplies the angle
order of the exits and the remaining STEP depth.

A path callback runs before the search leaves the current Crossbar.
The callback may immediately enter a neighboring Tile. A rejection
returns control to the same local search. The engine consumes each
offered transit exit before calling the continuation. A nested search
has its own masks and cannot consume the parent's remaining choices.

Compact Landing uses the same convention. For each selected DST,
`localSearch()` tries the direct path and then the available JOINT paths
to the pin. The caller checks each path against current leases. Acceptance
ends both searches and cancellation prevents further callbacks.

`fpga.angle_priority` checks nested headings, order and cancellation.
`3.2_landing_via_local_relay` checks live mask changes and backtracking.
