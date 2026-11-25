# destination_prefix_alternate_output_closed

Verify Moving cannot cut transit to replace a route through a disconnected LOCAL bridge.
Keep both the original prefix and the registered foreign owners.

## Fixture

- Map two output LOCALs to the fixed source.
- Install a retained route from the first LOCAL.
- Record the alternative route beginning at the second LOCAL.
- Use two real partial bindings for the foreign transit.
- Remove the required LOCAL bridge on the alternative.
- Hold the requesting driver and receiver fixed.

## Checks

- Try current-position routing through the production Moving entry.
- Reject the disconnected replacement.
- Keep the exact requester prefix.
- Keep all endpoint placements and protection flags.
- Verify no successful transit cuts occurred.
- Keep both foreign bindings and their leases unchanged.
- Leave no deferred repair work.
- Compare routing and ownership before and after the request.
- Audit the installed route owners.

## History

The disconnected control now requires a last-mile proof before any cut.
Run `ctest --test-dir build-release -R '^fpga.destination_prefix_alternate_output_closed$'`.
