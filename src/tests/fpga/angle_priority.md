# Angle priority

Order reachable exits by direction before considering their numeric identities.
Shorter JUMPs precede longer ones with the same angle.

One search offers each reachable SRC in turn, including opposite directions.
A remapped destination preserves the SRC's encoded angle.
The Example 1 case checks a 24-Tile eastward JUMP against the overshoot
limit and verifies the shorter alternative. Angle buckets cover -7 to +7.
An encoded displacement of -8 uses numeric fallback.

## Ordering coverage

Check all 4,096 SRC IDs and 225 DST directions for every target angle.
Both sizes must resume the next live lane after a nested opposite search.
Compare dense SRC callbacks with the expected order without a cached list.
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
Explicit loops now check live SRCs before following JOINTs and LOCALs.
