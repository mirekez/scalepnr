# fanout_fork_role

Verify that a surviving route retains a shared physical hop when its owner is removed.

## Fixture

- Rebuild the captured 19- and 21-fragment paths using numeric nodes.
- A scaffold trunk supplies the owners for the common Takeoff and prefix.
- The owner labels the hop from (62,34)/SRC545 as a FORK.
- The borrower labels the same hop as a TRANSIT.
- The owner also has a GAP between two retained DSTs.
- An alternate jump reaches the exact retained end of the GAP.

## Checks

- Cancelled Repair preserves all leases and routes.
- Exact GAP Repair completes the owner and leaves the borrower complete.
- The shared SRC is still leased before either route is removed.
- Removing the repaired owner transfers the physical hop to the borrower.
- The borrower retains the SRC lease and the complete route.
- Audit ownership after both Repair and owner removal.

## Run

`ctest --test-dir build -R '^fpga.fanout_fork_role$' --output-on-failure`

## History

The replay now closes the exact GAP and removes the owner explicitly.
Numeric nodes keep the test independent of a particular device.
