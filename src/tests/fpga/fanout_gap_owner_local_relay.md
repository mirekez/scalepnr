# fanout_gap_owner_local_relay

Verify that exact GAP Repair can leave through a LOCAL relay among busy exits.

## Fixture

- Keep the physical driver's Takeoff and the two retained GAP boundaries.
- Provide a DST to LOCAL to SRC connection at the GAP start.
- Carry the open exit through a fifteen-Tile corridor.
- Each corridor Crossbar also has 32 occupied departures.
- Each occupied departure has a real independent route owner.

## Checks

- Repair closes the GAP at the exact retained end.
- The committed path contains the expected LOCAL relay.
- Check every physical jump and the final input LOCAL.
- No busy foreign SRC needs same-source owner verification.
- Repair never starts a separate search from the driver.
- Every foreign route and lease survives the repair.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_owner_local_relay$' --output-on-failure`

## History

The original LOCAL case expected a separate driver search.
It now checks the same geometry through the shared fast GAP search.
The fixture uses abstract nodes and physical jumps.
