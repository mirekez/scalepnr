# moving_quiet_packing_replay

Replay a failed Moving destination trace with quiet production diagnostics.
Run with CTest using the exact test name above.

- Start from a retained, source-connected trunk.
- Reach a Tile that has no packing resources.
- Cross one physical jump to a Tile with both packing slots occupied.
- Give that arrival a physical exit with a foreign-owned landing DST.
- Exhaust the normal placement attempt.
- Keep that owner's route and packing leases live.
- Preserve any persistent SRC deadends learned by normal routing.
- Replay both candidate reports in their original order.
- Report the reason the root provides no placement positions.
- Record the rejected positions and the live packing owners.
- Render one image for the root and two for the rejected positions.
- List the occupied landing DST in the decisions even though it was skipped.
- Include the exact route binding that leases the occupied DST.
- Count two Tile frames across the replayed trace.
- The blocked landing must not introduce an additional frame.
- Preserve the source tree inventory for both the prefix and unfinished task.
- Keep the original sink placement and its unfinished binding.
- Leave no diagnostic scope or route lease behind.

## History

- Added quiet replay coverage with real packing and transit contention.
- Updated frame accounting for recursive physical hops.
- Preserve learned deadends while reporting both original candidates.
- Fast lossless encoding reduces the time spent writing the three diagnostic frames.
