# source_order_directions

Sweep the angle selector across 225 target directions.
Run with `ctest -R '^fpga\.source_order_directions$'`.
The fixture shares a numeric entry ID between a LOCAL and a DST.
The entries have disjoint sets of legal SRCs.

## Direction control

- Give the DST one eastward and one westward exit.
- Use the actual displacement in each exit's numeric ID and resolved landing.
- Require opposite aims to give the DST exits different priorities.
- Give the LOCAL a larger recorded set of numeric source alternatives.

## Sweep

- Query both entry types for every angle bucket.
- Repeat the sweep in reverse order on the same Crossbar.
- Compute expected candidates by filtering the global angle order by connectivity.
- Compare each per-entry query with that independent ordering.

## Failure covered

- Colliding identity fields can return another entry's candidates.
- Colliding direction fields can reuse a previous target's priority order.
- Direction-dependent synthetic exits make the second failure observable.

## History

2026-11-26 — encoded the east and west control exits in their numeric IDs.
