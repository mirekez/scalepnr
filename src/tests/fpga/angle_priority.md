# Angle priority

Order reachable exits by direction before considering their numeric identities.
Shorter JUMPs precede longer ones with the same angle.

## Blocking callbacks

One search offers each reachable SRC in turn, including opposite directions.
A remapped destination preserves the SRC's encoded angle.
The Example 1 case checks a 24-Tile eastward JUMP against the overshoot
limit and verifies the shorter alternative. Angle buckets cover -7 to +7.
An encoded displacement of -8 uses numeric fallback.

## Ordering coverage

Dense DST, LOCAL and JOINT masks must skip busy and deadend SRCs.
Recheck the available mask after rejection and offer each eligible SRC once.
Try direct exits first, then remaining exits in angle order.
Skip each rejected SRC, DST or terminal JOINT until the next scan.
A new scan can use a different path through a JOINT or LOCAL.
An occupied JOINT, a leased LOCAL and a reverse-only arc block transit.
Keep every lane at one offset. Rank different offsets by angle, then distance.
Reject the first incoming SRC after a nested search with a different heading.
The parent must resume its original heading and finish direct paths first.
Acceptance and cancellation must both prevent further callbacks.

## History

Example 1 exposed repeated attempts through converging paths.
The search offers one callback while topology enumeration keeps all three paths.
