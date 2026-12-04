# fanout_shared_terminal_gap

Keep a retained shared Grounding unchanged when exact GAP Repair cannot reach it.

## Fixture

Example 1 interrupted an input binding at `(49,41)/DST3078`.
The retained tail starts at `(57,39)/DST1029`.
Two interrupted bindings share `(53,40)/DST545 → JOINT55 → LOCAL63`.
The reduced fixture translates those nodes by `(-49,-38)`.
A real foreign Grounding blocks the removed approach.
The source has a separate exit to DST244 and the same terminal JOINT.
That synthetic exit gives physical reachability to the sink.

## Checks

The independent physical audit reaches the sink and stays inside its limit.
Exact GAP Repair refuses to replace the retained input approach.
After the failed search, check the driver DST and the retained sink SRC with its outgoing jump.
Compare both normalized histories before and after a second unsuccessful search.
Keep the occupied foreign Grounding intact.
Verify the leases remain attached to their registered physical owners.
Repeat without a shared replica in the private control.
Open the original GAP boundaries in the exact positive control.
Remove the extra exit entirely in the disconnected control.

## History

The fixture started with a source replacement and later gained an imported retained-SRC bypass.
December 2026. Updated the history checks for the normalized GAP orientation.
