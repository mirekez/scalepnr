# fanout_docking_forward_blocked

Verify Docking preserves a foreign route on an intermediate transit hop.
The Fanout's first jump and its final Grounding path are available.

## Fixture

- Give the requester a complete trunk with a live branch.
- Use the thirteen-jump approach from the free forwarding control.
- Leave the branch's first SRC and landing DST available.
- Occupy its fifth hop with an independent transit owner.
- Provide a valid repair bypass for the occupied owner.
- Keep all endpoint coordinates and physical connections valid.

## Checks

- Audit every installed owner before invoking Fanouts.
- Enter Docking from the live branch.
- Require routing to fail while the intermediate hop stays occupied.
- Keep the foreign route's original leases.
- Keep the first jump available to other routing work.
- Keep the final sink LOCAL free.
- Count zero successful preemptions.
- Preserve the completed trunk and the foreign endpoint positions.
- Audit all registered routes against their CB leases.

## History

The original blocked case removed a physical arc.
The connected case now checks the prohibition on intermediate transit cuts.
