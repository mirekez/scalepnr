# Endpoint search

This suite exercises fixed routing endpoints and exact-node joins.
A reverse trace starts at a mapped input and a forward trace starts at a mapped output.
The route records fragments in driver-to-sink order.

Cases cover resolved JUMPs with more than one physical destination.
The expected arrival uses the destination Crossbar's numeric namespace.
A separate fixture verifies the arc names retained for export.
The owned-anchor case wires eight free entries and screens out seven disconnected arrivals.
The anchor is identified by tile, node type and node number.
Identical numbers in different node banks remain distinct.

Grounding checks busy LOCALs and both JOINTs of a compact entry.
The suite checks a busy entry whose approach is physically reachable.
It also covers occupied first jumps at a retained anchor.
Those attempts report candidates for preemption.
Each proof leaves the live leases intact.

The backward trace cases check a closed cycle and legal tile re-entry.
The re-entry control requires six entered states, a closed frontier, and a rejection of the fourth visit.
They also exercise the expansion cap and placement probe termination.
Input search cases distinguish a retained private prefix from a fresh route.
Blocked transit diagnostics identify the precise predecessor and its lease.
Synthetic aliases label the numeric topology.

## History

The suite originated as a test of the former bounded endpoint engine.
Its fixed-window cases were retired after endpoint joins moved into fast search.
The retained cases exercise connectivity, ownership and search termination.
