# destination_prefix_alternate_output

Check that Moving preserves its retained prefix when a different mapped
output reaches the sink only through occupied transit.

## Fixture

- Install a partial route from the original output LOCAL.
- Give the same driver a second mapped output LOCAL.
- Provide the second output with a physical 18-jump path to the sink.
- Register two existing branches that share the occupied transit on that path.
- Leave both requester endpoints in their fixed placements.

## Checks

- Moving must fail to finish the requester through that path.
- The prefix and both transit bindings retain their original route fragments.
- Require zero route preemptions and an empty deferred repair queue.
- Check that both endpoints and Moving focus remain unchanged.
- Audit each registered owner and lease after the attempt.
- Compare with the closed, protected, and unmapped controls.

The original prefix remains available to a later legal repair.
A mapped alternate LOCAL alone gives no authority to release transit.
The owner audit includes both existing branches and their shared leases.

## History

The earlier replay required a mid-route cut and deferred both repairs.
It now checks the same physical corridor against endpoint-only preemption.
