# Angle priority

The requested direction determines priority before numeric node identity.
Shorter JUMPs precede longer ones with the same angle.
Every exit must be reachable from the typed entry.

## Cursor contract

Each call consumes one SRC from the available connectivity mask.
Opposite directions remain available after the preferred choices.
A remapped destination preserves the SRC's encoded angle.
The Example 1 case checks a 24-Tile eastward JUMP against the overshoot
limit and verifies the shorter alternative. Angle buckets cover -7 to +7.
An encoded displacement of -8 uses numeric fallback.

## Ordering coverage

Dense masks must yield the complete filtered order exactly once.
DST, LOCAL and JOINT masks exclude occupied and deadend SRCs.
A live mask change can remove an untried choice.
Try direct exits first, then remaining exits in angle order.
Skip each rejected SRC, DST or terminal JOINT until the next scan.
A new scan can use a different path through a JOINT or LOCAL.
An occupied JOINT, a leased LOCAL and a reverse-only arc block transit.
Test all incoming lanes for a single offset and order multiple offsets
by angle and then distance.

## History

Example 1 exposed repeated attempts through converging paths.
The search offers one callback while topology enumeration keeps all three paths.
