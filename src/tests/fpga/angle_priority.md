# Angle priority

The requested direction determines priority before numeric node identity.
Shorter jumps precede longer jumps with the same angle.
A typed entry can select only SRCs reachable from that entry.

## Cursor contract

Each call consumes one SRC from a typed connectivity and availability mask.
Opposite-direction choices remain available after preferred choices.
The SRC's encoded offset supplies its angle rank.
A remapped physical anchor leaves this rank intact.
The trace rejects a JUMP if either axis exceeds the configured overshoot.
The Example 1 case checks a 24-Tile eastward JUMP and a shorter alternative.
Bucket coordinates cover the symmetric range from -7 through +7.
An encoded displacement component of -8 uses numeric fallback.

## Ordering coverage

Dense masks retain every lane and every eligible SRC exactly once.
Node-specific order must agree with the filtered complete order.
DST, LOCAL and JOINT masks filter occupied and deadend SRCs identically.
Live mask changes remove untried choices without repeating returned paths.
A westward JOINT exit precedes a direct northeast exit when aiming west.
An alternate JOINT to the same SRC remains available on the next call.
One free LOCAL can also provide an angle-ranked transit exit.
A direct SRC is tried once when a LOCAL and a JOINT also lead to it.
An occupied JOINT, a leased LOCAL and a reverse-only PIP cannot drive transit.
The reverse cursor consumes every SRC of its sole incoming offset.
Multiple reverse offsets follow angle priority and then distance.

## History

Added encoded offset checks, direct and bridged SRC ordering, and resolved overshoot checks.
The five-Tile cases use an explicit limit. The default permits fifteen Tiles and rejects sixteen.

The transit case follows a chain of two JOINTs and a LOCAL and checks that a
cycle does not repeat a node. The depth-pass case checks limits of 3, 6 and 9
hops for a square distance of two Tiles.
