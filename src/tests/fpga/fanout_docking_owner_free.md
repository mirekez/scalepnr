# fanout_docking_owner_free

## Purpose

Check that Fanouts can start a branch at a live trunk DST with a useful free exit.
This is the free control for a saturated branch Takeoff.

## Fixture

- Give the driver a completed trunk through (7,7)/DST3079.
- Keep SRC162 and its landing (7,1)/DST162 free.
- Provide a second departure with no useful continuation.
- Connect the useful approach to the new sink's mapped LOCAL.
- Keep the existing trunk and endpoint positions fixed.

## Checks

- Select a branch from the existing source tree.
- Complete and register the new route through the available approach.
- Preserve the trunk's lease of the shared DST.
- Audit the final route bindings and CB leases.

## Failure evidence

A failure would indicate missed connectivity from a source-connected branch.
An ownership error would appear as a missing or conflicting route lease.

## History

Retained the free control when the busy case became an exact Takeoff test.
