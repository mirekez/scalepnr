# source_order_directions

Sweep the angle selector across 225 target directions.
Run with `ctest -R '^fpga\.source_order_directions$'`.
The fixture shares a numeric entry ID between a LOCAL and a DST.
The entries have disjoint sets of legal SRCs.

## Direction control

- Give the DST one eastward and one westward exit.
- Use the actual displacement in each exit's numeric ID and resolved anchor.
- Require opposite aims to give the DST exits different priorities.
- Give the LOCAL a larger recorded set of numeric source alternatives.

## Sweep

- Run visitAllForwardJoinNodes() from each entry type for every angle bucket.
- Repeat the sweep in reverse order on the same Crossbar.
- Sort the known fixture exits by offset rank and then lane.
- Compare each sequence of actual departure callbacks with that ordering.

## Failure covered

- Colliding identity fields can return another entry's candidates.
- Colliding direction fields can reuse a previous target's priority order.
- Direction-dependent synthetic exits make the second failure observable.

## History

2026-11-26 — encoded the east and west control exits in their numeric IDs.
The test now observes the live search after removal of the per-node cache.
