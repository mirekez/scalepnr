# source_local_input

Verify Moving Trunks can route CE through a loaded LOCAL relay.
The disconnected control checks failure before any foreign route is cut.

## Fixture

- Place the source register and its fixed downstream sink.
- Expose a candidate with a mapped CE input.
- Use the fixture's numeric relay and terminal topology.
- Keep an independently routed owner on the transit resource.
- Provide a repair bypass for that owner.
- Remove the required LOCAL connection in the disconnected control.

## Checks

- Exercise the production Moving Trunks entry.
- Move the register in the connected case.
- Require a complete routed output and CE input.
- Verify the ownership of the input relay.
- Finish repair of a displaced route within the call.
- Stop the stage explicitly when the control is disconnected.
- Keep the foreign binding complete on failure.
- Check there are no deferred repairs.
- Audit live routes against their leases.

## History

The disconnected test checks the reported CE, the hard stage stop, and live ownership at the committed placement.
Run `ctest --test-dir build-release -R '^fpga.source_local_input$'`.
