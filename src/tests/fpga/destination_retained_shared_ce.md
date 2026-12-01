# destination_retained_shared_ce

Repair a moved register input by reusing a completed same-source route.

## Fixture

- Two placed register inputs map to the same LOCAL in the new Crossbar.
- One input already has a complete route from the shared physical driver.
- The other has a retained prefix aimed at its old placement.
- The retained prefix crosses a neighboring Tile and has a private detour.
- Real route bindings own the occupied resources.

## Checks

- Require ordinary tracing to leave the occupied LOCAL for the Moving Repair entry.
- Keep the source and the moved register at their current placements.
- Attach the completed same-source route at the exact mapped LOCAL.
- Mark the completed input as shared.
- Preserve the sibling's route and its leases.
- Release the obsolete private prefix.
- Finish without preemption or continuation from the obsolete prefix.
- Remove the original receiver's route. The other slot's shared pin must
  become the owner of the common Crossbar LOCAL and keep its lease.
- Audit all Crossbar leases and owner registrations.

## Control

The foreign-source case uses the same fabric and a different driver identity.

## History

Rerouted the fourth jump through a neighboring Tile, preserving the prefix and detour.
Added ownership transfer across different register slots after a 50K CE failure.
