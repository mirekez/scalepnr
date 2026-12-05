# fanout_retained_frontier_capacity

Distinguish failure of bounded exact GAP Repair from physical disconnection.
The captured frontier still has a valid whole-route completion.
Implementation: `fanout_retained_frontier_regression(true)`.
Run: `ctest --test-dir build -R '^fpga.fanout_retained_frontier_capacity$' --output-on-failure`.

The fixture loads abstract numeric connectivity from the retained frontier capture.
It imports 105,671 recorded arcs and a thirty-nine-fragment retained binding.
The source is (82,162)/LOCAL142; the sink is (58,89)/LOCAL84.
Imported fragments reconstruct the same numeric ownership and endpoint pins.
The production repair receives a thirty-thousand-label budget.
The bounded run uses the normal production routing choice order.
The captured failure no longer requires exhausting the label budget.

Require the bounded capture to fail after normalizing its first sink boundary to SRC162.
Deadends proved before the cap may remain marked immediately.
No previously recorded deadend bit may be removed.
Independent read-only reachability must establish a physical sink witness.
It receives forty thousand states; its printed witness must use at most two hundred hops.
Its state snapshot is taken after the failed production attempt.
The diagnostic must leave that entire snapshot unchanged, including deadends.
Check that the normalization retains the outgoing jump and releases the obsolete arrival DST.
Compare every other fragment and lease against the captured state.
The separate positive control reconnects the original endpoints and releases its owned resources when unrouted.
Owner and registration audits run around every state comparison.
The sole binding may re-enter its own detached island through a different input arc.
History: the case records a known bounded-search failure with a reachable sink.
An old equality check incorrectly rejected newly proved deadends after failure.
The route-state check covers exact boundary normalization and permits added deadends.
