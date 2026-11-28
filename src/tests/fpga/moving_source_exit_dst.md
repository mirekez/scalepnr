# moving_source_exit_dst

## Purpose

Exercise destination Moving when a foreign transit binding occupies the DST at (5, 0).

## Fixture

The foreign trunk starts at (3, 0) and grounds its sink at (1, 0).
The requesting sink can move to a position reached through the released node.
The open control adds an alternate departure from (7, 0) through SRC305.
The closed control omits that departure and keeps the same occupied exit.

## Checks

- The requester reaches its moved sink through exactly one authorized cut.
- With a detour, the victim keeps its original Takeoff through SRC310.
- Its detour completes before Moving returns, with an empty pending queue.
- Without a detour, the victim releases its wires, Takeoff and Grounding.
- Its sole sink is queued once as an ordinary trunk from the original driver.
- The requester remains complete and the stage stays active in both cases.

## Failure signal

Retained victim wires or leases would obstruct later routing of that net.
The final audit checks the physical leases against registered owners.

## History

Added ordinary trunk handoff checks for a Repair that exhausts its detour.
