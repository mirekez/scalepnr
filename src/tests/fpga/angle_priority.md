# Angle priority

Exercise the shared Crossbar angle ordering and next-hop cursor.
The requested direction determines priority before numeric node identity.
Shorter jumps precede longer jumps with the same angle.
A typed entry can select only SRCs reachable from that entry.
An unrelated LOCAL's better-directed SRC must remain excluded.

## Cursor contract

Each call consumes one SRC from a typed connectivity and availability mask.
Exhaustion returns no SRC and never repeats an earlier choice.
Opposite-direction choices remain available after preferred choices.
The SRC's encoded offset supplies its angle rank.
A remapped physical landing leaves this rank intact.
The chosen SRC ID still reads its original resolved landing entry.
Bucket coordinates cover the symmetric range from -7 through +7.
An encoded displacement component of -8 uses numeric fallback.
Every eligible SRC remains available after all preferred buckets.

## Ordering coverage

Dense masks retain every lane and every eligible SRC exactly once.
Node-specific order must agree with the filtered complete order.
DST, LOCAL and JOINT masks filter occupied and deadend SRCs identically.
Live mask changes remove untried choices without repeating returned paths.
A westward JOINT exit precedes a direct northeast exit when aiming west.
An alternate JOINT to the same SRC remains available on the next call.
One free LOCAL can also provide an angle-ranked transit exit.
An occupied JOINT, a leased LOCAL and a reverse-only PIP cannot drive transit.

## History

History: added typed-mask controls for occupancy, deadends and angle fallback.
2026-11-26: verify encoded order with remapped and missing physical offsets.
2026-11-26: cover direct and single-bridge exits in the same angle order.
